//! Kestrel-E simulator endpoint. The dynamics host passes SI values, never MAVLink bytes.
use crate::{
    config::{HilTcpConfig, SimConfig},
    hil::{next_deadline, truth_due, truth_request, Decision, Diagnostics, Gate, Timing, Window},
    link::{Link, LinkChannel::HilTcp},
    math::quat_from_euler,
    mavlink_io::{command_ack_message, decode_available},
};
use mavlink::dialects::ardupilotmega::*;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::{Duration, Instant};

const DT: f64 = 0.004;

pub struct Wing {
    link: Link,
    tick: u64,
    timing: Timing,
    interval: Option<u64>,
    armed: bool,
    // The host consumes a matching control sample on every flight tick,
    // including the final four seconds of telemetry after landing disarm.
    has_armed: bool,
    gate: Gate,
    diagnostics: Option<Diagnostics>,
    phase: Option<Instant>,
    trace: Option<BufWriter<File>>,
}

impl Wing {
    pub fn bind() -> Result<Self, String> {
        let mut cfg = SimConfig::from_json(include_str!("../config/powered.json"))?;
        let v = &mut cfg.vehicles[0];
        v.hil_tcp = Some(HilTcpConfig {
            bind: "127.0.0.1:4560".into(),
            sync_actuators: true,
            ..Default::default()
        });
        v.udp_bind = "127.0.0.1:0".into();
        v.compid = 51;
        let link = Link::bind(&cfg)?;
        let trace = match (
            std::env::var_os("KESTREL_TIMING"),
            std::env::var_os("KESTREL_WING_TRACE"),
        ) {
            (Some(_), Some(path)) => {
                let mut log =
                    BufWriter::new(File::create_new(path).map_err(|e| format!("Wing trace: {e}"))?);
                writeln!(log, "sensor_us,reply_us,send_ns,receive_ns,armed,extended")
                    .map_err(|e| e.to_string())?;
                Some(log)
            }
            _ => None,
        };
        Ok(Self {
            link,
            tick: 0,
            timing: Timing::default(),
            interval: None,
            armed: false,
            has_armed: false,
            gate: Gate::from_env(),
            diagnostics: Diagnostics::from_env(1)?,
            phase: None,
            trace,
        })
    }

    // Record the socket read of the accepted reply, before pacing or JSBSim work.
    fn receive(&mut self, t: u64, out: &mut [f64; 18]) -> Result<u64, String> {
        let mut received_ns = 0;
        for packet in self.link.poll_recv() {
            if packet.channel != HilTcp {
                continue;
            }
            for (hdr, msg) in decode_available(&packet.bytes).0 {
                if hdr.system_id != 1 || hdr.component_id != 1 {
                    continue;
                }
                match msg {
                    MavMessage::COMMAND_LONG(d)
                        if d.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL
                            && d.param1 == 115.
                            && matches!(d.target_system, 0 | 1)
                            && matches!(d.target_component, 0 | 1 | 51) =>
                    {
                        let result = match truth_request(d.param2, DT) {
                            Ok(interval) => {
                                self.interval = interval;
                                eprintln!(
                                    "Kestrel-E HIL_STATE_QUATERNION interval_us={interval:?}"
                                );
                                MavResult::MAV_RESULT_ACCEPTED
                            }
                            Err(e) => e,
                        };
                        self.link.send_batch(
                            0,
                            HilTcp,
                            &[command_ack_message(d.command, result)],
                        )?;
                    }
                    MavMessage::HIL_ACTUATOR_CONTROLS(d) => {
                        if d.flags.bits() & 1 == 0 {
                            return Err("PX4 LOCKSTEP flag missing".into());
                        }
                        if !self.timing.accept(
                            d.time_usec,
                            t,
                            d.controls.iter().all(|v| v.is_finite()),
                        ) {
                            continue;
                        }
                        self.armed = d.mode.bits() & 128 != 0;
                        self.has_armed |= self.armed;
                        received_ns = packet.received_ns;
                        out[0] = t as f64;
                        out[1] = u8::from(self.armed) as f64;
                        for (dst, src) in out[2..].iter_mut().zip(d.controls) {
                            *dst = src as f64;
                        }
                    }
                    _ => (),
                }
            }
        }
        Ok(received_ns)
    }

    /// Input: lat/lon E7, altitude MSL, NED velocity, Euler radians,
    /// specific force, body rates, noisy accel/gyro/mag, pressure hPa, airspeed.
    pub fn exchange(&mut self, x: &[f64; 26], pace: f64) -> Result<[f64; 18], String> {
        if !x.iter().all(|v| v.is_finite()) || !pace.is_finite() || !(0.001..=1000.).contains(&pace)
        {
            return Err("Invalid flight sample or pace".into());
        }
        let mut out = [0.; 18];
        if self.tick == 0 {
            let end = Instant::now() + Duration::from_secs(20);
            while !self.link.hil_tcp_connected(0) {
                if self.gate.stopping() {
                    return Err(Gate::STOPPED.into());
                }
                if Instant::now() >= end {
                    return Err("PX4 connect timeout".into());
                }
                self.link.wait_hil(
                    |_| true,
                    end.min(Instant::now() + Duration::from_millis(200)),
                )?;
                self.receive(0, &mut out)?;
            }
        }
        if self.gate.boundary(self.tick)? {
            self.phase = None;
            if let Some(d) = &mut self.diagnostics {
                d.reset_window();
            }
        }
        let t = 1_000_000 + self.tick * 4000;
        let (lat, lon, alt) = (x[0] as i32, x[1] as i32, (x[2] * 1000.).round() as i32);
        let [vn, ve, vd] = [x[3], x[4], x[5]].map(|v| (v * 100.).round() as i16);
        let [p, q, r] = [x[12], x[13], x[14]].map(|v| v as f32);
        let speed = x[25];
        let mut batch = Vec::with_capacity(3);
        if self.tick.is_multiple_of(25) {
            let ground = x[3].hypot(x[4]);
            let cog = if ground < 0.01 {
                u16::MAX
            } else {
                ((x[4].atan2(x[3]).to_degrees().rem_euclid(360.) * 100.).round() as u16) % 36000
            };
            batch.push(MavMessage::HIL_GPS(HIL_GPS_DATA {
                time_usec: t,
                lat,
                lon,
                alt,
                vn,
                ve,
                vd,
                eph: 40,
                epv: 70,
                fix_type: 3,
                satellites_visible: 16,
                cog,
                vel: (ground * 100.).round() as u16,
            }));
        }
        if truth_due(self.interval, self.tick + 1, DT, 25) {
            let [xacc, yacc, zacc] =
                [x[9], x[10], x[11]].map(|a| (a * 1000. / 9.80665).round() as i16);
            let air = (speed * 100.).round() as u16;
            batch.push(MavMessage::HIL_STATE_QUATERNION(
                HIL_STATE_QUATERNION_DATA {
                    time_usec: t,
                    lat,
                    lon,
                    alt,
                    vx: vn,
                    vy: ve,
                    vz: vd,
                    xacc,
                    yacc,
                    zacc,
                    rollspeed: p,
                    pitchspeed: q,
                    yawspeed: r,
                    true_airspeed: air,
                    ind_airspeed: air,
                    attitude_quaternion: quat_from_euler(x[6], x[7], x[8]).map(|v| v as f32),
                },
            ));
            self.timing.truth_count += 1;
        }
        batch.push(MavMessage::HIL_SENSOR(HIL_SENSOR_DATA {
            time_usec: t,
            xacc: x[15] as f32,
            yacc: x[16] as f32,
            zacc: x[17] as f32,
            xgyro: x[18] as f32,
            ygyro: x[19] as f32,
            zgyro: x[20] as f32,
            xmag: x[21] as f32,
            ymag: x[22] as f32,
            zmag: x[23] as f32,
            abs_pressure: x[24] as f32,
            diff_pressure: (0.006125 * speed * speed) as f32,
            pressure_alt: x[2] as f32,
            temperature: 15.,
            fields_updated: HilSensorUpdatedFlags::from_bits_truncate(8191),
        }));
        let sent = Instant::now();
        self.timing.sent = Some(sent);
        let send_ns = self.trace.as_ref().map(|_| crate::link::host_ns());
        if self.link.send_batch(0, HilTcp, &batch)? != 1 {
            return Err("PX4 disconnected".into());
        }
        if let Some(d) = &mut self.diagnostics {
            d.sent(t, &batch, &self.timing, self.armed, self.interval);
        }
        let period = Duration::from_secs_f64(DT / pace);
        let (phase, target) = next_deadline(self.phase.unwrap_or(sent), period, sent);
        self.phase = Some(phase);
        let mut window = Window::new(sent, Duration::from_millis(4));
        let receive_ns = loop {
            let rx = self.receive(t, &mut out)?;
            if !self.link.hil_tcp_connected(0) {
                return Err(format!("PX4 disconnected at {t}"));
            }
            let pending = self.timing.pending(self.has_armed, t, !window.extended());
            match window
                .decide(pending, pending && self.has_armed, t)
                .inspect_err(|_| {
                    if let Some(d) = &mut self.diagnostics {
                        d.sample(&self.timing, true);
                    }
                })? {
                Decision::Advance => break rx,
                Decision::Hold => {
                    self.timing.deadline_holds += 1;
                    if let Some(d) = &mut self.diagnostics {
                        d.sample(&self.timing, false);
                    }
                    window.extend();
                }
                Decision::Wait(end) => {
                    self.timing.wait_for(t);
                    self.link.wait_hil(|_| true, end)?;
                }
            }
        };
        self.timing.check(self.armed, t, sent.elapsed())?;
        if let (Some(log), Some(ns)) = (&mut self.trace, send_ns) {
            writeln!(
                log,
                "{t},{},{ns},{receive_ns},{},{}",
                out[0] as u64,
                u8::from(self.armed),
                u8::from(window.extended())
            )
            .map_err(|e| format!("Wing trace: {e}"))?;
        }
        self.tick += 1;
        self.timing.report(0, self.tick);
        std::thread::sleep(target.saturating_duration_since(Instant::now()));
        Ok(out)
    }
}
