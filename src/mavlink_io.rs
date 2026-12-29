//! MAVLink encoding/decoding and message builders for direct telemetry and
//! the generic MAVLink HIL simulator API used by PX4/ArduPilot.

use std::cell::Cell;
use std::io::{self, Read};
use std::rc::Rc;

use mavlink::dialects::ardupilotmega::*;
use mavlink::error::MessageReadError;
use mavlink::types::CharArray;
use mavlink::MavHeader;

use crate::fdm::{FdmKind, FdmTelemetry, VehicleState};
use crate::math::{quat_inverse_rotate, quat_to_euler, wrap_pi, GeoHome, GRAVITY};
use crate::sensor_model::SensorModel;

/// Approximate world magnetic field in NED, gauss (Switzerland-like mid
/// latitude placeholder until WMM integration lands).
pub const WORLD_MAG_GAUSS_NED: [f64; 3] = [0.200, 0.010, 0.430];

/// Encode several messages with consecutive sequence numbers.
pub fn encode_batch(sysid: u8, compid: u8, seq: &mut u8, msgs: &[MavMessage]) -> Vec<u8> {
    let mut out = Vec::new();
    encode_into(&mut out, sysid, compid, seq, msgs);
    out
}

/// Reuse one scratch buffer for sequential writes. Sequence counters belong to the link.
pub(crate) fn encode_into(
    out: &mut Vec<u8>,
    sysid: u8,
    compid: u8,
    seq: &mut u8,
    msgs: &[MavMessage],
) {
    out.clear();
    for msg in msgs {
        let header = MavHeader {
            system_id: sysid as u32,
            component_id: compid,
            sequence: *seq,
        };
        if mavlink::write_v2_msg(&mut *out, header, msg).is_ok() {
            *seq = seq.wrapping_add(1);
        }
    }
}

#[test]
fn reused_frame_preserves_sequence_and_clears_tail() {
    let msg = heartbeat_message(FdmKind::Multirotor, false, 0, MavModeFlag::empty());
    let mut buf = Vec::with_capacity(512);
    let mut seq = 255;
    for batch in [vec![msg.clone(), msg.clone()], vec![msg], vec![]] {
        let mut expected_seq = seq;
        let expected = encode_batch(1, 2, &mut expected_seq, &batch);
        encode_into(&mut buf, 1, 2, &mut seq, &batch);
        assert_eq!(expected, buf);
        assert_eq!(seq, expected_seq);
        assert_eq!(buf.capacity(), 512);
    }
    assert_eq!(seq, 2);
}

/// Decode as many complete MAVLink frames as possible from `bytes`.
///
/// Returns the decoded messages and the number of bytes consumed. Incomplete
/// trailing frames are not consumed, so callers reading from a TCP stream can
/// append new bytes to the leftover buffer. A parse error consumes nothing
/// beyond the last complete frame; callers that keep buffering incrementally
/// should drop one byte and retry to resynchronise.
pub fn decode_available(bytes: &[u8]) -> (Vec<(MavHeader, MavMessage)>, usize) {
    struct CountingReader<'a> {
        data: &'a [u8],
        pos: Rc<Cell<usize>>,
    }
    impl Read for CountingReader<'_> {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let pos = self.pos.get();
            if pos >= self.data.len() {
                return Ok(0);
            }
            let n = buf.len().min(self.data.len() - pos);
            buf[..n].copy_from_slice(&self.data[pos..pos + n]);
            self.pos.set(pos + n);
            Ok(n)
        }
    }

    let pos = Rc::new(Cell::new(0usize));
    let reader = CountingReader {
        data: bytes,
        pos: pos.clone(),
    };
    let mut mav_reader = mavlink::MavlinkReader::new(reader);
    let mut msgs = Vec::new();
    let mut last_good = 0usize;
    loop {
        match mav_reader.read_any_message::<MavMessage>() {
            Ok(msg) => {
                last_good = pos.get();
                msgs.push(msg);
            }
            Err(MessageReadError::Io(e)) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(_) => break,
        }
    }
    (msgs, last_good)
}

pub fn message_name(msg: &MavMessage) -> &'static str {
    match msg {
        MavMessage::HEARTBEAT(_) => "HEARTBEAT",
        MavMessage::HIL_ACTUATOR_CONTROLS(_) => "HIL_ACTUATOR_CONTROLS",
        MavMessage::SET_ACTUATOR_CONTROL_TARGET(_) => "SET_ACTUATOR_CONTROL_TARGET",
        MavMessage::MISSION_COUNT(_) => "MISSION_COUNT",
        MavMessage::MISSION_ITEM_INT(_) => "MISSION_ITEM_INT",
        MavMessage::MISSION_REQUEST_INT(_) => "MISSION_REQUEST_INT",
        MavMessage::MISSION_REQUEST(_) => "MISSION_REQUEST",
        MavMessage::MISSION_ACK(_) => "MISSION_ACK",
        MavMessage::MISSION_REQUEST_LIST(_) => "MISSION_REQUEST_LIST",
        MavMessage::MISSION_CLEAR_ALL(_) => "MISSION_CLEAR_ALL",
        MavMessage::MISSION_SET_CURRENT(_) => "MISSION_SET_CURRENT",
        MavMessage::COMMAND_LONG(_) => "COMMAND_LONG",
        MavMessage::COMMAND_ACK(_) => "COMMAND_ACK",
        MavMessage::SET_ATTITUDE_TARGET(_) => "SET_ATTITUDE_TARGET",
        MavMessage::SET_POSITION_TARGET_LOCAL_NED(_) => "SET_POSITION_TARGET_LOCAL_NED",
        MavMessage::SET_POSITION_TARGET_GLOBAL_INT(_) => "SET_POSITION_TARGET_GLOBAL_INT",
        MavMessage::HIL_SENSOR(_) => "HIL_SENSOR",
        MavMessage::HIL_GPS(_) => "HIL_GPS",
        MavMessage::HIL_STATE_QUATERNION(_) => "HIL_STATE_QUATERNION",
        MavMessage::ATTITUDE(_) => "ATTITUDE",
        MavMessage::GLOBAL_POSITION_INT(_) => "GLOBAL_POSITION_INT",
        MavMessage::LOCAL_POSITION_NED(_) => "LOCAL_POSITION_NED",
        MavMessage::VFR_HUD(_) => "VFR_HUD",
        MavMessage::SYS_STATUS(_) => "SYS_STATUS",
        MavMessage::GPS_RAW_INT(_) => "GPS_RAW_INT",
        MavMessage::HOME_POSITION(_) => "HOME_POSITION",
        MavMessage::MISSION_CURRENT(_) => "MISSION_CURRENT",
        MavMessage::MISSION_ITEM_REACHED(_) => "MISSION_ITEM_REACHED",
        MavMessage::STATUSTEXT(_) => "STATUSTEXT",
        _ => "OTHER",
    }
}

/// Deterministic per-tick sensor noise helper.
#[allow(dead_code)]
fn noise01(seed: u64, salt: u64) -> f64 {
    let mut z = seed.wrapping_add(salt.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    ((z >> 11) as f64) / ((1u64 << 53) as f64) * 2.0 - 1.0
}

pub fn hil_sensor_message_legacy(
    state: &VehicleState,
    telemetry: &FdmTelemetry,
    time_usec: u64,
) -> MavMessage {
    let q = state.quat;
    let sf = state.specific_force_body;
    let mag = quat_inverse_rotate(q, WORLD_MAG_GAUSS_NED);
    let p_pa = if telemetry.abs_pressure_pa.is_finite() && telemetry.abs_pressure_pa > 0.0 {
        telemetry.abs_pressure_pa
    } else {
        101_325.0
    };
    let temp_k = if telemetry.temperature_k.is_finite() && telemetry.temperature_k > 0.0 {
        telemetry.temperature_k
    } else {
        288.15
    };
    let rho = p_pa / (287.05 * temp_k);
    let diff_pressure_pa = 0.5 * rho * telemetry.airspeed_mps * telemetry.airspeed_mps;
    let pressure_alt_m = pressure_altitude_m(p_pa);
    // Sensor dither (see noise01): accel 0.02 m/s^2, gyro 0.002 rad/s,
    // mag 0.001 gauss, pressure 2 Pa (0.02 hPa), diff pressure 1 Pa.
    let n = |salt: u64| noise01(time_usec, salt);
    MavMessage::HIL_SENSOR(HIL_SENSOR_DATA {
        time_usec,
        xacc: (sf[0] + 0.02 * n(1)) as f32,
        yacc: (sf[1] + 0.02 * n(2)) as f32,
        zacc: (sf[2] + 0.02 * n(3)) as f32,
        xgyro: (state.omega_body[0] + 0.002 * n(4)) as f32,
        ygyro: (state.omega_body[1] + 0.002 * n(5)) as f32,
        zgyro: (state.omega_body[2] + 0.002 * n(6)) as f32,
        xmag: (mag[0] + 0.001 * n(7)) as f32,
        ymag: (mag[1] + 0.001 * n(8)) as f32,
        zmag: (mag[2] + 0.001 * n(9)) as f32,
        abs_pressure: ((p_pa + 2.0 * n(10)) / 100.0) as f32,
        diff_pressure: ((diff_pressure_pa + 1.0 * n(11)) / 100.0) as f32,
        pressure_alt: pressure_alt_m as f32,
        temperature: (temp_k - 273.15) as f32,
        fields_updated: HilSensorUpdatedFlags::from_bits_truncate(0x1FFF),
    })
}

// Both GPS messages use clockwise centidegrees from north. At walking
// speeds below 0.1 m/s an azimuth inferred from noise is not meaningful.
fn gps_motion([n, e, _]: [f64; 3], offset_deg: f64, valid: bool) -> (u16, u16) {
    let speed = n.hypot(e);
    if !valid || !speed.is_finite() {
        return (u16::MAX, u16::MAX);
    }
    let vel = (speed * 100.).round().min(65534.) as u16;
    let cog = if speed < 0.1 || !offset_deg.is_finite() {
        u16::MAX
    } else {
        (((e.atan2(n).to_degrees() + offset_deg).rem_euclid(360.) * 100.).round() as u16) % 36000
    };
    (vel, cog)
}

fn accuracy_cm(m: f64) -> u16 {
    if m.is_finite() && m >= 0. {
        (m * 100.).round().min(65534.) as u16
    } else {
        u16::MAX
    }
}

pub fn hil_gps_message_legacy(state: &VehicleState, time_usec: u64) -> MavMessage {
    let (vel, cog) = gps_motion(state.vel_ned, 0., true);
    MavMessage::HIL_GPS(HIL_GPS_DATA {
        time_usec,
        lat: (state.lat_deg * 1e7).round() as i32,
        lon: (state.lon_deg * 1e7).round() as i32,
        alt: (state.alt_msl_m * 1000.0).round() as i32,
        eph: 100,
        epv: 100,
        vel,
        vn: clamp_i16(state.vel_ned[0] * 100.0),
        ve: clamp_i16(state.vel_ned[1] * 100.0),
        vd: clamp_i16(state.vel_ned[2] * 100.0),
        cog,
        fix_type: 3,
        satellites_visible: 10,
    })
}

pub fn hil_state_quaternion_message_legacy(
    state: &VehicleState,
    telemetry: &FdmTelemetry,
    time_usec: u64,
) -> MavMessage {
    let sf = state.specific_force_body;
    let airspeed_cms = (telemetry.airspeed_mps.max(0.0) * 100.0)
        .round()
        .clamp(0.0, u16::MAX as f64) as u16;
    MavMessage::HIL_STATE_QUATERNION(HIL_STATE_QUATERNION_DATA {
        time_usec,
        attitude_quaternion: [
            state.quat[0] as f32,
            state.quat[1] as f32,
            state.quat[2] as f32,
            state.quat[3] as f32,
        ],
        rollspeed: state.omega_body[0] as f32,
        pitchspeed: state.omega_body[1] as f32,
        yawspeed: state.omega_body[2] as f32,
        lat: (state.lat_deg * 1e7).round() as i32,
        lon: (state.lon_deg * 1e7).round() as i32,
        alt: (state.alt_msl_m * 1000.0).round() as i32,
        vx: clamp_i16(state.vel_ned[0] * 100.0),
        vy: clamp_i16(state.vel_ned[1] * 100.0),
        vz: clamp_i16(state.vel_ned[2] * 100.0),
        ind_airspeed: airspeed_cms,
        true_airspeed: airspeed_cms,
        // HIL_STATE_QUATERNION carries legacy acceleration fields; mG is the
        // convention used by ArduPilot for these fields.
        xacc: clamp_i16(sf[0] / GRAVITY * 1000.0),
        yacc: clamp_i16(sf[1] / GRAVITY * 1000.0),
        zacc: clamp_i16(sf[2] / GRAVITY * 1000.0),
    })
}

pub fn hil_sensor_message(
    state: &VehicleState,
    telemetry: &FdmTelemetry,
    time_usec: u64,
    _t_sim: f64,
    sm: &mut SensorModel,
    dt: f64,
) -> MavMessage {
    let q = state.quat;
    let sf = state.specific_force_body;
    let mag_true = quat_inverse_rotate(q, WORLD_MAG_GAUSS_NED);
    let p_pa = if telemetry.abs_pressure_pa.is_finite() && telemetry.abs_pressure_pa > 0.0 {
        telemetry.abs_pressure_pa
    } else {
        101_325.0
    };
    let temp_k = if telemetry.temperature_k.is_finite() && telemetry.temperature_k > 0.0 {
        telemetry.temperature_k
    } else {
        288.15
    };
    let rho = p_pa / (287.05 * temp_k);
    let diff_pressure_pa = 0.5 * rho * telemetry.airspeed_mps * telemetry.airspeed_mps;
    let seed = time_usec;

    // Sensor models: accel (m/s^2), gyro (rad/s), mag (gauss), pressure (Pa),
    // diff pressure (Pa). All include bias / scale / random-walk / white noise
    // configured by the vehicle's `sensors` block.
    let acc = sm.accel_body(sf, seed, dt);
    let gyro = sm.gyro_body(state.omega_body, seed, dt);
    let mag = sm.mag_body(mag_true, seed, dt);
    let p_pa_meas = sm.pressure(p_pa, seed, dt);
    let diff_meas = sm.diff_pressure(diff_pressure_pa, seed, dt);
    let pressure_alt_m = pressure_altitude_m(p_pa_meas);

    MavMessage::HIL_SENSOR(HIL_SENSOR_DATA {
        time_usec,
        xacc: acc[0] as f32,
        yacc: acc[1] as f32,
        zacc: acc[2] as f32,
        xgyro: gyro[0] as f32,
        ygyro: gyro[1] as f32,
        zgyro: gyro[2] as f32,
        xmag: mag[0] as f32,
        ymag: mag[1] as f32,
        zmag: mag[2] as f32,
        abs_pressure: (p_pa_meas / 100.0) as f32,
        diff_pressure: (diff_meas / 100.0) as f32,
        pressure_alt: pressure_alt_m as f32,
        temperature: (temp_k - 273.15) as f32,
        fields_updated: HilSensorUpdatedFlags::from_bits_truncate(0x1FFF),
    })
}

pub fn hil_gps_message(
    state: &VehicleState,
    home: &GeoHome,
    time_usec: u64,
    t_sim: f64,
    sm: &mut SensorModel,
) -> MavMessage {
    let cog_deg_true = state.vel_ned[1].atan2(state.vel_ned[0]).to_degrees();
    let (pos_err_ned, vel_ned, eph, epv, cog_deg, sats) = sm.gps_fix(
        t_sim,
        time_usec,
        [0.0; 3], // zero truth; gps_fix only adds its error to the NED offset
        state.vel_ned,
        cog_deg_true,
    );
    // Apply the GPS error (in NED metres) on top of the true geodetic position,
    // so the reported lat/lon stays smooth and close to truth (a full
    // ned_to_geo round-trip of a low-rate fix made the HIL estimator roll diverge).
    let cos_lat = home.lat_deg.to_radians().cos().abs().max(1e-6);
    let lat = state.lat_deg + (pos_err_ned[0] / 6378137.0).to_degrees();
    let lon = state.lon_deg + (pos_err_ned[1] / (6378137.0 * cos_lat)).to_degrees();
    let alt = state.alt_msl_m - pos_err_ned[2];
    let (vel, cog) = gps_motion(vel_ned, cog_deg - cog_deg_true, sats >= 4);
    MavMessage::HIL_GPS(HIL_GPS_DATA {
        time_usec,
        lat: (lat * 1e7).round() as i32,
        lon: (lon * 1e7).round() as i32,
        alt: (alt * 1000.0).round() as i32,
        eph: accuracy_cm(eph),
        epv: accuracy_cm(epv),
        vel,
        vn: clamp_i16(vel_ned[0] * 100.0),
        ve: clamp_i16(vel_ned[1] * 100.0),
        vd: clamp_i16(vel_ned[2] * 100.0),
        cog,
        fix_type: if sats >= 4 { 3 } else { 0 },
        satellites_visible: sats,
    })
}

pub fn hil_state_quaternion_message(
    state: &VehicleState,
    telemetry: &FdmTelemetry,
    time_usec: u64,
    _t_sim: f64,
    sm: &mut SensorModel,
    dt: f64,
) -> MavMessage {
    // NOTE: this is the *truth-state* message of the HIL API. It carries
    // the exact attitude and (legacy) acceleration used as a reference;
    // the noisy sensor streams belong in HIL_SENSOR. We do not apply the sensor
    // model here - doing so made the external estimator diverge (roll fault).
    let _ = (sm, dt);
    let airspeed_cms = (telemetry.airspeed_mps.max(0.0) * 100.0)
        .round()
        .clamp(0.0, u16::MAX as f64) as u16;
    MavMessage::HIL_STATE_QUATERNION(HIL_STATE_QUATERNION_DATA {
        time_usec,
        attitude_quaternion: [
            state.quat[0] as f32,
            state.quat[1] as f32,
            state.quat[2] as f32,
            state.quat[3] as f32,
        ],
        rollspeed: state.omega_body[0] as f32,
        pitchspeed: state.omega_body[1] as f32,
        yawspeed: state.omega_body[2] as f32,
        lat: (state.lat_deg * 1e7).round() as i32,
        lon: (state.lon_deg * 1e7).round() as i32,
        alt: (state.alt_msl_m * 1000.0).round() as i32,
        vx: clamp_i16(state.vel_ned[0] * 100.0),
        vy: clamp_i16(state.vel_ned[1] * 100.0),
        vz: clamp_i16(state.vel_ned[2] * 100.0),
        ind_airspeed: airspeed_cms,
        true_airspeed: airspeed_cms,
        // HIL_STATE_QUATERNION carries legacy acceleration fields; mG is the
        // convention used by ArduPilot for these fields.
        xacc: clamp_i16(sf_accel_mg(state, 0)),
        yacc: clamp_i16(sf_accel_mg(state, 1)),
        zacc: clamp_i16(sf_accel_mg(state, 2)),
    })
}

/// Acceleration in mG (ArduPilot HIL_STATE_QUATERNION convention) from the
/// body-frame specific force, truth value (this is the state message).
fn sf_accel_mg(state: &VehicleState, axis: usize) -> f64 {
    state.specific_force_body[axis] / GRAVITY * 1000.0
}

pub fn pressure_altitude_m(pressure_pa: f64) -> f64 {
    let ratio = (pressure_pa / 101_325.0).clamp(1e-6, 20.0);
    44330.77 * (1.0 - ratio.powf(0.190_263))
}

pub fn heartbeat_message(
    kind: FdmKind,
    armed: bool,
    custom_mode: u32,
    mode_flags: MavModeFlag,
) -> MavMessage {
    let mut base_mode = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mode_flags;
    if armed {
        base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
    }
    let mavtype = match kind {
        FdmKind::Multirotor => MavType::MAV_TYPE_QUADROTOR,
        FdmKind::FixedWing => MavType::MAV_TYPE_FIXED_WING,
    };
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode,
        mavtype,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode,
        system_status: if armed {
            MavState::MAV_STATE_ACTIVE
        } else {
            MavState::MAV_STATE_STANDBY
        },
        mavlink_version: 3,
    })
}

pub fn attitude_message(state: &VehicleState, time_boot_ms: u32) -> MavMessage {
    let (roll, pitch, yaw) = quat_to_euler(state.quat);
    MavMessage::ATTITUDE(ATTITUDE_DATA {
        time_boot_ms,
        roll: roll as f32,
        pitch: pitch as f32,
        yaw: wrap_pi(yaw) as f32,
        rollspeed: state.omega_body[0] as f32,
        pitchspeed: state.omega_body[1] as f32,
        yawspeed: state.omega_body[2] as f32,
    })
}

pub fn global_position_int_message(
    state: &VehicleState,
    home: &GeoHome,
    time_boot_ms: u32,
) -> MavMessage {
    let (_, _, yaw) = quat_to_euler(state.quat);
    let hdg = yaw.to_degrees().rem_euclid(360.0) * 100.0;
    MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
        time_boot_ms,
        lat: (state.lat_deg * 1e7).round() as i32,
        lon: (state.lon_deg * 1e7).round() as i32,
        alt: (state.alt_msl_m * 1000.0).round() as i32,
        relative_alt: ((state.alt_msl_m - home.alt_msl) * 1000.0).round() as i32,
        vx: clamp_i16(state.vel_ned[0] * 100.0),
        vy: clamp_i16(state.vel_ned[1] * 100.0),
        vz: clamp_i16(state.vel_ned[2] * 100.0),
        hdg: (hdg.round().clamp(0.0, 35_999.0)) as u16,
    })
}

pub fn local_position_ned_message(state: &VehicleState, time_boot_ms: u32) -> MavMessage {
    MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
        time_boot_ms,
        x: state.pos_ned[0] as f32,
        y: state.pos_ned[1] as f32,
        z: state.pos_ned[2] as f32,
        vx: state.vel_ned[0] as f32,
        vy: state.vel_ned[1] as f32,
        vz: state.vel_ned[2] as f32,
    })
}

pub fn vfr_hud_message(state: &VehicleState, telemetry: &FdmTelemetry) -> MavMessage {
    let (_, _, yaw) = quat_to_euler(state.quat);
    let heading = yaw.to_degrees().rem_euclid(360.0).round() as i16;
    MavMessage::VFR_HUD(VFR_HUD_DATA {
        airspeed: telemetry.airspeed_mps as f32,
        groundspeed: state.ground_speed_mps() as f32,
        alt: state.alt_msl_m as f32,
        climb: (-state.vel_ned[2]) as f32,
        heading,
        throttle: (telemetry.throttle.clamp(0.0, 1.0) * 100.0).round() as u16,
    })
}

pub fn sys_status_message() -> MavMessage {
    let all = MavSysStatusSensor::from_bits_truncate(0x0FFF_FFFF);
    MavMessage::SYS_STATUS(SYS_STATUS_DATA {
        onboard_control_sensors_present: all,
        onboard_control_sensors_enabled: all,
        onboard_control_sensors_health: all,
        load: 250,
        voltage_battery: 12_600,
        current_battery: 1_000,
        drop_rate_comm: 0,
        errors_comm: 0,
        errors_count1: 0,
        errors_count2: 0,
        errors_count3: 0,
        errors_count4: 0,
        battery_remaining: 90,
    })
}

pub fn gps_raw_int_message(state: &VehicleState, time_usec: u64) -> MavMessage {
    let (vel, cog) = gps_motion(state.vel_ned, 0., true);
    MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
        time_usec,
        lat: (state.lat_deg * 1e7).round() as i32,
        lon: (state.lon_deg * 1e7).round() as i32,
        alt: (state.alt_msl_m * 1000.0).round() as i32,
        eph: 100,
        epv: 100,
        vel,
        cog,
        fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
        satellites_visible: 10,
    })
}

pub fn home_position_message(home: &GeoHome) -> MavMessage {
    MavMessage::HOME_POSITION(HOME_POSITION_DATA {
        latitude: (home.lat_deg * 1e7).round() as i32,
        longitude: (home.lon_deg * 1e7).round() as i32,
        altitude: (home.alt_msl * 1000.0).round() as i32,
        x: 0.0,
        y: 0.0,
        z: 0.0,
        q: [1.0, 0.0, 0.0, 0.0],
        approach_x: 0.0,
        approach_y: 0.0,
        approach_z: 0.0,
    })
}

pub fn mission_current_message(seq: u16) -> MavMessage {
    MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA { seq })
}

pub fn mission_item_reached_message(seq: u16) -> MavMessage {
    MavMessage::MISSION_ITEM_REACHED(MISSION_ITEM_REACHED_DATA { seq })
}

pub fn command_ack_message(command: MavCmd, result: MavResult) -> MavMessage {
    MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command, result })
}

pub fn statustext_message(severity: MavSeverity, text: &str) -> MavMessage {
    MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        severity,
        text: CharArray::<50>::from(text),
    })
}

fn clamp_i16(v: f64) -> i16 {
    v.round().clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

/// PX4 v1.18 Gazebo NavSat equivalent on the HIL link. HIL_GPS encodes
/// position uncertainty in cm, velocity in cm/s, and COG in centidegrees.
pub fn gz_gps_message(
    model: &mut crate::sensor_model::GzGps,
    sysid: u8,
    state: &VehicleState,
    time_usec: u64,
    sats: u8,
) -> Option<MavMessage> {
    let ([lat, lon, alt], [n, e, d]) = model.fix(
        sysid,
        [state.lat_deg, state.lon_deg, state.alt_msl_m],
        state.vel_ned,
    )?;
    let (vel, cog) = gps_motion([n, e, d], 0., sats >= 4);
    Some(MavMessage::HIL_GPS(HIL_GPS_DATA {
        time_usec,
        lat: (lat * 1e7).round() as i32,
        lon: (lon * 1e7).round() as i32,
        alt: (alt * 1000.).round() as i32,
        vel,
        vn: clamp_i16(n * 100.),
        ve: clamp_i16(e * 100.),
        vd: clamp_i16(d * 100.),
        cog,
        eph: if sats >= 4 { 90 } else { 10000 },
        epv: if sats >= 4 { 178 } else { 10000 },
        fix_type: if sats >= 4 { 3 } else { 0 },
        satellites_visible: sats,
    }))
}

#[test]
fn gps_ned_track_and_accuracy() {
    use crate::sensor_model::SensorModelConfig;
    let mut cfg = SensorModelConfig::default();
    cfg.gps.pos_sigma_m = 1.5;
    cfg.gps.alt_sigma_m = 3.;
    cfg.gps.vel_sigma_mps = 0.;
    cfg.gps.cog_sigma_deg = 0.;
    cfg.gps.satellites = 10;
    let state = VehicleState {
        vel_ned: [0., 5., -8.],
        ..Default::default()
    };
    let MavMessage::HIL_GPS(g) = hil_gps_message(
        &state,
        &GeoHome::default(),
        4000,
        0.004,
        &mut SensorModel::new(&cfg),
    ) else {
        panic!()
    };
    assert_eq!(
        (g.eph, g.epv, g.vel, g.cog, g.vd),
        (300, 600, 500, 9000, -800)
    );
    cfg.gps.satellites = 3;
    let MavMessage::HIL_GPS(bad) = hil_gps_message(
        &state,
        &GeoHome::default(),
        4000,
        0.004,
        &mut SensorModel::new(&cfg),
    ) else {
        panic!()
    };
    assert_eq!((bad.fix_type, bad.cog), (0, u16::MAX));
    assert_eq!(gps_motion([0., -5., 0.], 0., true), (500, 27000));
    assert_eq!(gps_motion([0.; 3], 0., true), (0, u16::MAX));
    assert_eq!(gps_motion([1., 0., 0.], -0.001, true), (100, 0));
    assert_eq!(accuracy_cm(0.905), 91);
}
