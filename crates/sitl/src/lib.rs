//! Diagnostics for a single local PX4 1.18 SITL session. No flight commands
//! are generated here. Managed sessions observe the existing GCS traffic;
//! an external session only consumes a separately forwarded copy.
#[cfg(test)]
mod tests;
mod transport;

use mavlink::{dialects::ardupilotmega::*, MavlinkReader, Message};
use serde::{Deserialize, Serialize};
pub use transport::Probe;

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq)]
pub struct Rate {
    pub hz: f64,
    pub gap_us: Option<[u64; 2]>,
    /// Number of gaps at each extreme (equal extrema counted only once).
    pub gap_counts: [u32; 2],
}

/// One completed window, measured at the simulator's TCP transmit boundary.
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
pub struct Rates {
    pub sensor: Rate,
    pub gps: Rate,
    pub truth: Rate,
    pub rtf: f64,
    pub peak_jitter_us: u64,
}

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
pub struct Hil {
    pub sensor_us: u64,
    pub reply_us: u64,
    pub armed: bool,
    /// None = default, 0 = stopped, positive = accepted request for ID 115.
    pub truth_us: Option<u64>,
    pub accepted: u64,
    pub rejected: u64,
    pub waits: u64,
    pub holds: u64,
    pub misses: u64,
    pub max_wait_us: u64,
    pub stalled: bool,
    pub rates: Option<Rates>,
}

impl Hil {
    pub fn feedback(&self) -> bool {
        self.accepted > 0
            && self.reply_us <= self.sensor_us
            && self.sensor_us - self.reply_us < 500_000
    }
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct Arm {
    pub sent_ms: u64,
    pub confirmation: u8,
    pub force: bool,
    pub result: Option<u8>,
    pub ack_ms: Option<u64>,
    pub armed_ms: Option<u64>,
    pub disarmed_ms: Option<u64>,
}

impl Arm {
    fn relates_to(&self, at: u64) -> bool {
        at >= self.sent_ms
            && self
                .ack_ms
                .is_none_or(|ack| at <= ack.saturating_add(1_000))
    }

    /// Do not restart the ground station between an ARM request and PX4
    /// reporting the outcome. A missing final ACK is not proof of arming.
    pub fn pending(&self, now_ms: u64) -> bool {
        self.armed_ms.is_none()
            && match self.result {
                Some(0) => now_ms.saturating_sub(self.ack_ms.unwrap_or(self.sent_ms)) <= 3_000,
                None | Some(5) => now_ms.saturating_sub(self.sent_ms) <= 3_000,
                _ => false,
            }
    }

    pub fn ack(&self) -> &'static str {
        match self.result {
            Some(0) => "ACCEPTED",
            Some(1) => "TEMPORARILY_REJECTED",
            Some(2) => "DENIED",
            Some(3) => "UNSUPPORTED",
            Some(4) => "FAILED",
            Some(5) => "IN_PROGRESS",
            Some(6) => "CANCELLED",
            Some(_) => "REJECTED",
            None => "—",
        }
    }
}

/// Only the navigation mission (MAV_MISSION_TYPE_MISSION). QGC also
/// transfers fences and rally points, each with its own count and ACK.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Upload {
    pub count: u16,
    pub result: Option<u8>,
}

/// PX4 1.18 splits a uORB mavlink_log (up to 127 bytes) into 50-byte
/// STATUSTEXT chunks. Keep bytes until the final chunk, including UTF-8
/// sequences that cross the boundary. Fragments never go into the JSON.
#[derive(Clone, Debug)]
struct StatusText {
    at_ms: u64,
    id: u16,
    severity: u8,
    bytes: Vec<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Issue {
    Hil,
    Heartbeat,
    HeartbeatLost,
    Vehicle,
    GroundStation,
    Imu,
    Gps,
    Ekf,
    Origin,
    Local,
    Global,
    Actuator,
    Prearm,
    Denied,
    NoAck,
    NotArmed,
    Lockstep,
}

/// Times are milliseconds on a monotonic session clock, excluding confirmed
/// debug pauses. Positions are NED metres or degrees and altitude MSL.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Snapshot {
    pub serial: u64,
    pub monitor_only: bool,
    pub now_ms: u64,
    pub paused_tick: Option<u64>,
    pub px_ms: Option<u64>,
    pub gcs_ms: Option<u64>,
    pub vehicle_type: u8,
    pub mode: [u8; 2],
    pub armed: bool,
    pub health_ms: Option<u64>,
    pub imu: bool,
    pub prearm: bool,
    pub gps_healthy: bool,
    pub gps_ms: Option<u64>,
    pub fix: u8,
    pub satellites: u8,
    pub ekf_ms: Option<u64>,
    pub flags: u16,
    pub origin: Option<[f64; 3]>,
    pub home: Option<[f64; 3]>,
    pub local_ms: Option<u64>,
    pub local: Option<[f32; 3]>,
    pub global_ms: Option<u64>,
    pub global: Option<[f64; 3]>,
    pub mission: Option<u16>,
    pub upload: Option<Upload>,
    pub arm: Option<Arm>,
    pub status_text: Option<String>,
    #[serde(skip)]
    partial_text: Option<StatusText>,
    pub rejection: Option<String>,
    pub rejection_ms: Option<u64>,
    pub hil_ms: Option<u64>,
    pub hil: Option<Hil>,
    /// Live interlock for the launcher and Studio. Ownership and file age
    /// must also be checked by the consumer before acting on a snapshot.
    #[serde(default)]
    pub qgc_restart_allowed: bool,
    pub issue: Option<Issue>,
}

impl Snapshot {
    pub fn fresh(&self, time: Option<u64>) -> bool {
        time.is_some_and(|t| self.now_ms.saturating_sub(t) <= 3_000)
    }

    pub fn gps_fix(&self) -> bool {
        self.fresh(self.gps_ms) && matches!(self.fix, 3..=6)
    }

    pub fn gps_ready(&self) -> bool {
        self.fresh(self.health_ms) && self.gps_healthy && self.gps_fix()
    }

    pub fn ekf_fresh(&self) -> bool {
        self.ekf_ms
            .is_some_and(|t| self.now_ms.saturating_sub(t) <= 5_000)
    }

    pub fn ekf_ready(&self) -> bool {
        // PX4 1.18 also asserts CONST_POS_MODE at rest. In that case require
        // active horizontal AND absolute aiding. Never accept glitches, bad
        // acceleration or missing attitude/velocity/position validity bits.
        self.ekf_fresh()
            && self.flags & 0x3f == 0x3f
            && self.flags & 0xc00 == 0
            && (self.flags & 0x80 == 0 || self.flags & 0x300 == 0x300)
    }

    pub fn hil_ready(&self) -> bool {
        self.fresh(self.hil_ms) && self.hil.is_some_and(|h| !h.stalled)
    }

    fn can_restart_qgc(&self) -> bool {
        !self.monitor_only
            && self.fresh(self.px_ms)
            && !self.armed
            && !self.arm.is_some_and(|a| a.pending(self.now_ms))
            && self.hil_ready()
            && self.hil.is_some_and(|h| h.feedback() && !h.armed)
    }

    pub fn arm_issue(&self) -> Option<Issue> {
        let arm = self.arm?;
        if arm.disarmed_ms.is_some() || arm.pending(self.now_ms) {
            return None;
        }
        match arm.result {
            Some(0) if arm.armed_ms.is_none() => Some(Issue::NotArmed),
            Some(0) => None,
            None | Some(5) if self.now_ms.saturating_sub(arm.sent_ms) > 3_000 => Some(Issue::NoAck),
            None | Some(5) => None,
            Some(_) if self.armed => None,
            Some(_) => Some(Issue::Denied),
        }
    }

    /// Avoid attributing a transient boot warning to a later preflight
    /// check, or an unrelated denial to a particular arm command.
    pub fn current_rejection(&self) -> Option<&str> {
        let at = self.rejection_ms?;
        match self.issue? {
            Issue::Prearm if self.fresh(Some(at)) => self.rejection.as_deref(),
            Issue::Denied if self.arm.is_some_and(|a| a.relates_to(at)) => {
                self.rejection.as_deref()
            }
            _ => None,
        }
    }

    fn first_issue(&self, vehicle_type: u8) -> Option<Issue> {
        use Issue::*;
        if self.hil.is_some_and(|h| h.stalled) {
            return Some(Lockstep);
        }
        if self.px_ms.is_some() && !self.fresh(self.px_ms) {
            return Some(HeartbeatLost);
        }
        if !self.monitor_only && !self.hil_ready() {
            return Some(Hil);
        }
        if self.px_ms.is_none() {
            return Some(Heartbeat);
        }
        if self.vehicle_type != vehicle_type {
            return Some(Vehicle);
        }
        if !self.monitor_only && !self.fresh(self.gcs_ms) {
            return Some(GroundStation);
        }
        if let Some(issue) = self.arm_issue() {
            return Some(issue);
        }
        if !self.fresh(self.health_ms) || !self.imu {
            return Some(Imu);
        }
        // PX4 1.18 reports GPS presence in SYS_STATUS only once EKF2
        // fuses GNSS position. Show the actual receiver fix separately.
        if !self.gps_fix() {
            return Some(Gps);
        }
        if !self.ekf_ready() {
            return Some(Ekf);
        }
        if !self.gps_healthy {
            return Some(Gps);
        }
        if self.origin.is_none() {
            return Some(Origin);
        }
        if !self.fresh(self.local_ms) {
            return Some(Local);
        }
        if !self.fresh(self.global_ms) {
            return Some(Global);
        }
        if !self.monitor_only && !self.hil.is_some_and(|h| h.feedback()) {
            return Some(Actuator);
        }
        if !self.prearm && !self.armed {
            return Some(Prearm);
        }
        None
    }

    fn status_chunk(&mut self, payload: &[u8], mut event: impl FnMut(String)) {
        // MAVLink 2 zero-trims the payload, including the id high byte and
        // chunk_seq. The generated dialect omits both extension fields.
        let byte = |i| payload.get(i).copied().unwrap_or(0);
        let severity = byte(0);
        let id = u16::from_le_bytes([byte(51), byte(52)]);
        let seq = byte(53);
        if seq == 0 {
            self.finish_text(&mut event);
            self.partial_text = Some(StatusText {
                at_ms: self.now_ms,
                id,
                severity,
                bytes: Vec::new(),
            });
        }
        let Some(part) = &mut self.partial_text else {
            return;
        };
        if part.id != id
            || part.severity != severity
            || self.now_ms.saturating_sub(part.at_ms) > 500
            || part.bytes.len() != usize::from(seq) * 50
        {
            return;
        }
        let chunk = payload.get(1..).unwrap_or_default();
        let n = chunk.iter().take(50).take_while(|b| **b != 0).count();
        part.bytes.extend_from_slice(&chunk[..n]);
        if n < 50 || seq == 2 {
            self.finish_text(event);
        }
    }

    fn finish_text(&mut self, mut event: impl FnMut(String)) {
        let Some(part) = self.partial_text.take() else {
            return;
        };
        let text = String::from_utf8_lossy(&part.bytes)
            .trim()
            .replace(['\r', '\n'], " ");
        if text.is_empty() {
            return;
        }
        event(format!("PX4 STATUSTEXT {}: {text}", part.severity));
        let lower = text.to_ascii_lowercase();
        let authorization = lower.starts_with("arm auth:")
            && (lower.contains("no response")
                || lower.contains("rejected")
                || lower.contains("denied"));
        let rejection = authorization
            || lower.contains("arming denied")
            || lower.contains("preflight fail")
            || lower.contains("arming failed")
            || lower.contains("arming rejected");
        // Commander follows a specific failure with a generic "resolve
        // system health failures first". Preserve the cause for this ARM;
        // still show the last complete STATUSTEXT and log both messages.
        let preserve = self.arm.is_some_and(|a| {
            a.armed_ms.is_none()
                && self.rejection_ms.is_some_and(|t| a.relates_to(t))
                && (lower.contains("resolve system health failures") || !a.relates_to(part.at_ms))
        });
        if rejection && !preserve {
            self.rejection = Some(text.clone());
            self.rejection_ms = Some(part.at_ms);
        }
        self.status_text = Some(text);
    }

    fn ingest(&mut self, bytes: &[u8], side: Side, mut event: impl FnMut(String)) {
        let mut reader = MavlinkReader::new(bytes);
        while let Ok(raw) = reader.read_any_raw_message::<MavMessage>() {
            let source = (raw.system_id(), raw.component_id());
            let px = source == (1, 1) && side != Side::Ground;
            let qgc = source == (255, 190) && side != Side::Px4;
            if !(px || qgc) {
                continue;
            }
            let Ok(msg) = MavMessage::parse(raw.version(), raw.message_id(), raw.payload()) else {
                continue;
            };
            let now = self.now_ms;
            match msg {
                MavMessage::HEARTBEAT(d) if qgc && d.mavtype == MavType::MAV_TYPE_GCS => {
                    self.gcs_ms = Some(now);
                }
                MavMessage::HEARTBEAT(d)
                    if px && d.autopilot == MavAutopilot::MAV_AUTOPILOT_PX4 =>
                {
                    let armed = d
                        .base_mode
                        .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                    let mode = [(d.custom_mode >> 16) as u8, (d.custom_mode >> 24) as u8];
                    if self.px_ms.is_none() || self.armed != armed || self.mode != mode {
                        event(format!(
                            "PX4 HEARTBEAT mode={}/{} armed={armed}",
                            mode[0], mode[1]
                        ));
                    }
                    if let Some(a) = &mut self.arm {
                        if armed && a.disarmed_ms.is_none() {
                            a.armed_ms.get_or_insert(now);
                        } else if self.armed && !armed {
                            a.disarmed_ms.get_or_insert(now);
                        }
                    }
                    self.px_ms = Some(now);
                    self.vehicle_type = d.mavtype as u8;
                    self.mode = mode;
                    self.armed = armed;
                }
                MavMessage::SYS_STATUS(d) if px => {
                    self.health_ms = Some(now);
                    let present = d.onboard_control_sensors_present.bits()
                        & d.onboard_control_sensors_enabled.bits();
                    let healthy = d.onboard_control_sensors_health.bits();
                    // PX4 represents a combined IMU with the gyro presence
                    // bit; gyro and accelerometer have separate health bits.
                    self.imu = present & 1 != 0 && healthy & 3 == 3;
                    self.gps_healthy = present & healthy & 32 != 0;
                    self.prearm = d
                        .onboard_control_sensors_health
                        .contains(MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK);
                }
                MavMessage::GPS_RAW_INT(d) if px => {
                    self.gps_ms = Some(now);
                    self.fix = d.fix_type as u8;
                    self.satellites = d.satellites_visible;
                }
                MavMessage::ESTIMATOR_STATUS(d) if px => {
                    self.ekf_ms = Some(now);
                    self.flags = d.flags.bits();
                }
                MavMessage::GPS_GLOBAL_ORIGIN(d) if px => {
                    self.origin = geo(d.latitude, d.longitude, d.altitude)
                }
                MavMessage::HOME_POSITION(d) if px => {
                    self.home = geo(d.latitude, d.longitude, d.altitude)
                }
                MavMessage::LOCAL_POSITION_NED(d) if px => {
                    let pos = [d.x, d.y, d.z];
                    self.local = pos.iter().all(|x| x.is_finite()).then_some(pos);
                    self.local_ms = self.local.map(|_| now);
                }
                MavMessage::GLOBAL_POSITION_INT(d) if px => {
                    self.global = geo(d.lat, d.lon, d.alt);
                    self.global_ms = self.global.map(|_| now);
                }
                MavMessage::MISSION_CURRENT(d) if px && self.mission != Some(d.seq) => {
                    self.mission = Some(d.seq);
                    event(format!("PX4 MISSION_CURRENT {}", d.seq));
                }
                // The common dialect in this workspace omits MAVLink 2
                // extensions. Trailing zeroes may be truncated on the wire.
                MavMessage::MISSION_COUNT(d)
                    if qgc
                        && d.target_system == 1
                        && matches!(d.target_component, 0 | 1 | 190)
                        && raw.payload().get(4).copied().unwrap_or(0) == 0 =>
                {
                    self.upload = Some(Upload {
                        count: d.count,
                        result: None,
                    });
                    event(format!("QGC 255/190 MISSION_COUNT {}", d.count));
                }
                MavMessage::MISSION_CLEAR_ALL(d)
                    if qgc
                        && d.target_system == 1
                        && matches!(d.target_component, 0 | 1 | 190)
                        && matches!(raw.payload().get(2).copied().unwrap_or(0), 0 | 255) =>
                {
                    self.upload = None;
                    event("QGC 255/190 MISSION_CLEAR_ALL".into());
                }
                MavMessage::MISSION_ACK(d)
                    if px
                        && d.target_system == 255
                        && matches!(d.target_component, 0 | 190)
                        && raw.payload().get(3).copied().unwrap_or(0) == 0 =>
                {
                    if let Some(upload) = self.upload.as_mut().filter(|u| u.result.is_none()) {
                        upload.result = Some(d.mavtype as u8);
                    }
                    event(format!(
                        "PX4 MISSION_ACK {:?} → 255/{}",
                        d.mavtype, d.target_component
                    ));
                }
                MavMessage::COMMAND_LONG(d)
                    if qgc
                        && d.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
                        && d.target_system == 1
                        && matches!(d.target_component, 0 | 1) =>
                {
                    if d.param1 == 1. {
                        self.rejection = None;
                        self.rejection_ms = None;
                        self.arm = Some(Arm {
                            sent_ms: now,
                            confirmation: d.confirmation,
                            force: d.param2 == 21196.,
                            result: None,
                            ack_ms: None,
                            armed_ms: None,
                            disarmed_ms: None,
                        });
                        event(format!(
                            "QGC 255/190 ARM 400 confirmation={} param2={}",
                            d.confirmation, d.param2
                        ));
                    } else if d.param1 == 0. {
                        // DISARM uses the same command number. Its ACK cannot
                        // confirm an earlier ARM request.
                        self.arm = None;
                        event("QGC 255/190 DISARM 400".into());
                    }
                }
                MavMessage::COMMAND_ACK(d)
                    if px && d.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM =>
                {
                    // The workspace's dialect omits MAVLink 2 extension fields.
                    // Read the target from the CRC-checked payload when present.
                    let target = (
                        raw.payload().get(8).copied().unwrap_or(0),
                        raw.payload().get(9).copied().unwrap_or(0),
                    );
                    if !matches!(target, (255, 190 | 0) | (0, 0)) {
                        continue;
                    }
                    event(format!(
                        "PX4 COMMAND_ACK 400 {:?} → {}/{}",
                        d.result, target.0, target.1
                    ));
                    if let Some(a) = self
                        .arm
                        .as_mut()
                        .filter(|a| matches!(a.result, None | Some(5)))
                    {
                        a.ack_ms = Some(now);
                        a.result = Some(d.result as u8);
                    }
                }
                MavMessage::STATUSTEXT(_) if px => self.status_chunk(raw.payload(), &mut event),
                _ => (),
            }
        }
    }
}

fn geo(lat: i32, lon: i32, alt: i32) -> Option<[f64; 3]> {
    (lat.unsigned_abs() <= 900_000_000 && lon.unsigned_abs() <= 1_800_000_000).then_some([
        lat as f64 / 1e7,
        lon as f64 / 1e7,
        alt as f64 / 1e3,
    ])
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    Px4,
    Ground,
    Mirror,
}
