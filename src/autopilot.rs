//! Built-in lightweight autopilot for Direct mode (no flight-controller
//! firmware required).
//!
//! One [`DirectAutopilot`] instance belongs to each Direct-mode vehicle. It
//! accepts MAVLink missions, `COMMAND_LONG` (arm, takeoff, RTL, land, mode
//! changes, ...), `SET_ATTITUDE_TARGET` and `SET_POSITION_TARGET_*` messages,
//! and produces normalized actuator commands for the vehicle's FDM kind.
//!
//! The controller is intentionally simple and deterministic: a cascaded
//! position/velocity/attitude/rate controller for multirotors and a
//! bank-to-turn / pitch-for-altitude controller for fixed-wing aircraft. It is
//! suitable for simulation and scripted tests, not as a flight-certified
//! autopilot replacement for external autopilots (PX4/ArduPilot-style HIL).

use mavlink::dialects::ardupilotmega::*;
use mavlink::MavHeader;

use crate::config::AutopilotConfig;
use crate::fdm::{ActuatorCommand, FdmKind, FdmTelemetry, VehicleState};
use crate::math::{
    clamp, quat_error_body, quat_from_thrust_and_yaw, quat_normalize, quat_to_euler, v_add, v_norm,
    wrap_pi, GeoHome, Quat, Vec3, GRAVITY,
};
use crate::mavlink_io::{
    command_ack_message, mission_current_message, mission_item_reached_message, statustext_message,
};

// ArduPilot-compatible custom mode codes used in HEARTBEAT.custom_mode and
// MAV_CMD_DO_SET_MODE.param1.
pub const MODE_AUTO: u32 = 3;
pub const MODE_GUIDED: u32 = 4;
pub const MODE_LOITER: u32 = 5;
pub const MODE_RTL: u32 = 6;
pub const MODE_LAND: u32 = 9;
pub const MODE_TAKEOFF: u32 = 13;

/// Saturate the roll/pitch/yaw rate-loop outputs added to the motor base.
const MR_MIX_LIMIT: f64 = 0.35;
/// Maximum number of zero-duration mission items to skip per tick.
const MAX_IMMEDIATE_SKIPS: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightMode {
    Auto,
    Guided,
    Loiter,
    Rtl,
    Land,
    Takeoff,
}

impl FlightMode {
    pub fn custom_mode(self) -> u32 {
        match self {
            FlightMode::Auto => MODE_AUTO,
            FlightMode::Guided => MODE_GUIDED,
            FlightMode::Loiter => MODE_LOITER,
            FlightMode::Rtl => MODE_RTL,
            FlightMode::Land => MODE_LAND,
            FlightMode::Takeoff => MODE_TAKEOFF,
        }
    }

    pub fn from_custom_mode(code: u32) -> Option<Self> {
        match code {
            MODE_AUTO => Some(FlightMode::Auto),
            MODE_GUIDED => Some(FlightMode::Guided),
            MODE_LOITER => Some(FlightMode::Loiter),
            MODE_RTL => Some(FlightMode::Rtl),
            MODE_LAND => Some(FlightMode::Land),
            MODE_TAKEOFF => Some(FlightMode::Takeoff),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            FlightMode::Auto => "AUTO",
            FlightMode::Guided => "GUIDED",
            FlightMode::Loiter => "LOITER",
            FlightMode::Rtl => "RTL",
            FlightMode::Land => "LAND",
            FlightMode::Takeoff => "TAKEOFF",
        }
    }
}

/// Target used by `SET_POSITION_TARGET_LOCAL_NED` / `_GLOBAL_INT` and by the
/// internal guidance modes. Positions are local NED meters.
#[derive(Clone, Debug)]
struct PosTarget {
    pos: Vec3,
    vel: Vec3,
    acc: Vec3,
    use_pos: [bool; 3],
    use_vel: [bool; 3],
    use_acc: [bool; 3],
    /// Absolute yaw target, `None` = ignore (hold current / use `yaw_rate`).
    yaw: Option<f64>,
    /// Yaw rate target used when `yaw` is ignored.
    yaw_rate: Option<f64>,
}

impl PosTarget {
    fn hold(pos: Vec3, yaw: f64) -> Self {
        Self {
            pos,
            vel: [0.0; 3],
            acc: [0.0; 3],
            use_pos: [true; 3],
            use_vel: [false; 3],
            use_acc: [false; 3],
            yaw: Some(yaw),
            yaw_rate: None,
        }
    }
}

/// Decode the MAVLink position-target type mask.
///
/// Bit layout (bit set = ignore field):
/// 0..2 position xyz, 3..5 velocity xyz, 6..8 acceleration xyz,
/// 9 force, 10 yaw, 11 yaw rate.
fn decode_pos_mask(mask: u32, yaw: f32, yaw_rate: f32) -> PosMask {
    let mut m = PosMask {
        use_pos: [true; 3],
        use_vel: [true; 3],
        use_acc: [true; 3],
        yaw: None,
        yaw_rate: None,
    };
    for i in 0..3 {
        m.use_pos[i] = (mask & (1 << i)) == 0;
        m.use_vel[i] = (mask & (1 << (3 + i))) == 0;
        m.use_acc[i] = (mask & (1 << (6 + i))) == 0;
    }
    let yaw_ignore = (mask & (1 << 10)) != 0;
    let yaw_rate_ignore = (mask & (1 << 11)) != 0;
    if !yaw_ignore && yaw.is_finite() {
        m.yaw = Some(yaw as f64);
    } else if yaw_ignore && !yaw_rate_ignore && yaw_rate.is_finite() {
        m.yaw_rate = Some(yaw_rate as f64);
    }
    m
}

struct PosMask {
    use_pos: [bool; 3],
    use_vel: [bool; 3],
    use_acc: [bool; 3],
    yaw: Option<f64>,
    yaw_rate: Option<f64>,
}

#[derive(Clone, Debug)]
struct AttTarget {
    quat: Quat,
    rates: Vec3,
    thrust: f64,
    ignore_attitude: bool,
    ignore_rates: [bool; 3],
    ignore_thrust: bool,
}

#[derive(Clone, Debug)]
enum GuidedTarget {
    None,
    Position(PosTarget),
    Attitude(AttTarget),
}

/// A mission item with its raw MAVLink representation (for download) and the
/// converted local NED target (for position commands).
#[derive(Clone, Debug)]
struct MissionItem {
    command: MavCmd,
    frame: MavFrame,
    x: i32,
    y: i32,
    z: f32,
    param1: f32,
    param2: f32,
    param3: f32,
    param4: f32,
    current: u8,
    autocontinue: u8,
    target_ned: Vec3,
    has_target: bool,
}

struct UploadState {
    expected: u16,
    items: Vec<Option<MissionItem>>,
    peer_sysid: u8,
    peer_compid: u8,
}

pub struct DirectAutopilot {
    kind: FdmKind,
    cfg: AutopilotConfig,
    sysid: u8,
    compid: u8,
    home: GeoHome,
    pub armed: bool,
    pub mode: FlightMode,
    time: f64,
    hold_pos: Vec3,
    hold_yaw: f64,
    takeoff_alt_rel: f64,
    rtl_alt_rel: f64,
    land_timer: f64,
    guided: GuidedTarget,
    mission: Vec<MissionItem>,
    mission_seq: usize,
    mission_item_time: f64,
    upload: Option<UploadState>,
    vz_integral: f64,
    fw_alt_int: f64,
    speed_override: Option<f64>,
    throttle_override: Option<f64>,
    outbox: Vec<MavMessage>,
}

impl DirectAutopilot {
    pub fn new(kind: FdmKind, sysid: u8, compid: u8, cfg: AutopilotConfig, home: GeoHome) -> Self {
        Self {
            kind,
            cfg,
            sysid,
            compid,
            home,
            armed: false,
            mode: FlightMode::Loiter,
            time: 0.0,
            hold_pos: [0.0; 3],
            hold_yaw: 0.0,
            takeoff_alt_rel: 15.0,
            rtl_alt_rel: 20.0,
            land_timer: 0.0,
            guided: GuidedTarget::None,
            mission: Vec::new(),
            mission_seq: 0,
            mission_item_time: 0.0,
            upload: None,
            vz_integral: 0.0,
            fw_alt_int: 0.0,
            speed_override: None,
            throttle_override: None,
            outbox: Vec::new(),
        }
    }

    pub fn kind(&self) -> FdmKind {
        self.kind
    }

    pub fn custom_mode(&self) -> u32 {
        self.mode.custom_mode()
    }

    /// Extra base-mode flags for HEARTBEAT (CUSTOM_MODE_ENABLED is added by
    /// the heartbeat builder).
    pub fn mode_flags(&self) -> MavModeFlag {
        match self.mode {
            FlightMode::Auto => MavModeFlag::MAV_MODE_FLAG_AUTO_ENABLED,
            FlightMode::Guided => MavModeFlag::MAV_MODE_FLAG_GUIDED_ENABLED,
            _ => MavModeFlag::empty(),
        }
    }

    pub fn mission_len(&self) -> usize {
        self.mission.len()
    }

    pub fn mission_seq(&self) -> usize {
        self.mission_seq
    }

    pub fn take_outbox(&mut self) -> Vec<MavMessage> {
        std::mem::take(&mut self.outbox)
    }

    fn ack(&mut self, command: MavCmd, result: MavResult) {
        self.outbox.push(command_ack_message(command, result));
    }

    fn status_text(&mut self, severity: MavSeverity, text: &str) {
        self.outbox.push(statustext_message(severity, text));
    }

    fn is_for_me(&self, target_system: u8, target_component: u8) -> bool {
        (target_system == self.sysid || target_system == 0)
            && (target_component == self.compid || target_component == 0 || target_component == 1)
    }

    fn mission_ack(&mut self, sysid: u8, compid: u8, result: MavMissionResult) {
        self.outbox.push(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
            target_system: sysid,
            target_component: compid,
            mavtype: result,
        }));
    }

    fn request_mission_item(&mut self, sysid: u8, compid: u8, seq: u16) {
        self.outbox
            .push(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                seq,
                target_system: sysid,
                target_component: compid,
            }));
    }

    /// Convert a raw `MISSION_ITEM_INT` to a local NED target.
    fn convert_target(&self, frame: MavFrame, x: i32, y: i32, z: f32) -> Option<Vec3> {
        let zf = z as f64;
        if !zf.is_finite() {
            return None;
        }
        match frame {
            MavFrame::MAV_FRAME_GLOBAL | MavFrame::MAV_FRAME_GLOBAL_INT => {
                let lat = x as f64 / 1e7;
                let lon = y as f64 / 1e7;
                if lat.abs() > 90.0 || lon.abs() > 180.0 {
                    return None;
                }
                Some(self.home.geo_to_ned(lat, lon, zf))
            }
            MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT
            | MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT
            | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT_INT => {
                let lat = x as f64 / 1e7;
                let lon = y as f64 / 1e7;
                if lat.abs() > 90.0 || lon.abs() > 180.0 {
                    return None;
                }
                Some(self.home.geo_to_ned(lat, lon, self.home.alt_msl + zf))
            }
            MavFrame::MAV_FRAME_LOCAL_NED => Some([x as f64 / 1e4, y as f64 / 1e4, zf]),
            _ => None,
        }
    }

    fn convert_mission_item(
        &self,
        d: &MISSION_ITEM_INT_DATA,
    ) -> Result<MissionItem, MavMissionResult> {
        let needs_target = matches!(
            d.command,
            MavCmd::MAV_CMD_NAV_WAYPOINT
                | MavCmd::MAV_CMD_NAV_LOITER_UNLIM
                | MavCmd::MAV_CMD_NAV_LOITER_TURNS
                | MavCmd::MAV_CMD_NAV_LOITER_TIME
                | MavCmd::MAV_CMD_NAV_LOITER_TO_ALT
                | MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH
                | MavCmd::MAV_CMD_NAV_LAND
                | MavCmd::MAV_CMD_NAV_TAKEOFF
        );
        let (target_ned, has_target) = if needs_target {
            match self.convert_target(d.frame, d.x, d.y, d.z) {
                Some(p) => (p, true),
                None => return Err(MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME),
            }
        } else {
            ([0.0; 3], false)
        };
        Ok(MissionItem {
            command: d.command,
            frame: d.frame,
            x: d.x,
            y: d.y,
            z: d.z,
            param1: d.param1,
            param2: d.param2,
            param3: d.param3,
            param4: d.param4,
            current: d.current,
            autocontinue: d.autocontinue,
            target_ned,
            has_target,
        })
    }

    fn mission_item_message(
        &self,
        item: &MissionItem,
        seq: u16,
        sysid: u8,
        compid: u8,
    ) -> MavMessage {
        MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
            param1: item.param1,
            param2: item.param2,
            param3: item.param3,
            param4: item.param4,
            x: item.x,
            y: item.y,
            z: item.z,
            seq,
            command: item.command,
            target_system: sysid,
            target_component: compid,
            frame: item.frame,
            current: item.current,
            autocontinue: item.autocontinue,
        })
    }

    // -----------------------------------------------------------------------
    // Incoming MAVLink
    // -----------------------------------------------------------------------

    /// Process one incoming MAVLink message from a GCS or companion computer.
    pub fn handle_message(&mut self, header: &MavHeader, msg: &MavMessage, state: &VehicleState) {
        let peer = (header.system_id as u8, header.component_id);
        match msg {
            MavMessage::COMMAND_LONG(d) => {
                if self.is_for_me(d.target_system, d.target_component) {
                    self.handle_command_long(d, state);
                }
            }
            MavMessage::SET_ATTITUDE_TARGET(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                if !self.armed {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Attitude target ignored: not armed",
                    );
                    return;
                }
                let bits = d.type_mask.bits() as u32;
                let q =
                    quat_normalize([d.q[0] as f64, d.q[1] as f64, d.q[2] as f64, d.q[3] as f64]);
                let thrust = if d.thrust.is_finite() {
                    clamp(d.thrust as f64, 0.0, 1.0)
                } else {
                    0.0
                };
                self.enter_guided(state);
                self.guided = GuidedTarget::Attitude(AttTarget {
                    quat: q,
                    rates: [
                        d.body_roll_rate as f64,
                        d.body_pitch_rate as f64,
                        d.body_yaw_rate as f64,
                    ],
                    thrust,
                    ignore_attitude: (bits & 128) != 0,
                    ignore_rates: [(bits & 1) != 0, (bits & 2) != 0, (bits & 4) != 0],
                    ignore_thrust: (bits & 8) != 0,
                });
            }
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                if !self.armed {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Position target ignored: not armed",
                    );
                    return;
                }
                let pos = [d.x as f64, d.y as f64, d.z as f64];
                let target = match d.coordinate_frame {
                    MavFrame::MAV_FRAME_LOCAL_NED => build_pos_target(
                        pos,
                        [d.vx as f64, d.vy as f64, d.vz as f64],
                        [d.afx as f64, d.afy as f64, d.afz as f64],
                        d.yaw,
                        d.yaw_rate,
                        d.type_mask.bits() as u32,
                        None,
                    ),
                    MavFrame::MAV_FRAME_LOCAL_OFFSET_NED => build_pos_target(
                        pos,
                        [d.vx as f64, d.vy as f64, d.vz as f64],
                        [d.afx as f64, d.afy as f64, d.afz as f64],
                        d.yaw,
                        d.yaw_rate,
                        d.type_mask.bits() as u32,
                        Some(state.pos_ned),
                    ),
                    _ => {
                        self.status_text(
                            MavSeverity::MAV_SEVERITY_WARNING,
                            "Unsupported position target frame",
                        );
                        return;
                    }
                };
                self.enter_guided(state);
                self.guided = GuidedTarget::Position(target);
            }
            MavMessage::SET_POSITION_TARGET_GLOBAL_INT(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                if !self.armed {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Position target ignored: not armed",
                    );
                    return;
                }
                let alt_msl = match d.coordinate_frame {
                    MavFrame::MAV_FRAME_GLOBAL_INT => d.alt as f64,
                    MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                    | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT_INT => {
                        self.home.alt_msl + d.alt as f64
                    }
                    _ => {
                        self.status_text(
                            MavSeverity::MAV_SEVERITY_WARNING,
                            "Unsupported position target frame",
                        );
                        return;
                    }
                };
                if !alt_msl.is_finite() || alt_msl.abs() > 1.0e6 {
                    self.status_text(MavSeverity::MAV_SEVERITY_WARNING, "Invalid target altitude");
                    return;
                }
                let lat = d.lat_int as f64 / 1.0e7;
                let lon = d.lon_int as f64 / 1.0e7;
                if lat.abs() > 90.0 || lon.abs() > 180.0 {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Invalid target latitude/longitude",
                    );
                    return;
                }
                let pos = self.home.geo_to_ned(lat, lon, alt_msl);
                let target = build_pos_target(
                    pos,
                    [d.vx as f64, d.vy as f64, d.vz as f64],
                    [d.afx as f64, d.afy as f64, d.afz as f64],
                    d.yaw,
                    d.yaw_rate,
                    d.type_mask.bits() as u32,
                    None,
                );
                self.enter_guided(state);
                self.guided = GuidedTarget::Position(target);
            }
            MavMessage::MISSION_COUNT(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                if d.count == 0 {
                    self.mission.clear();
                    self.mission_seq = 0;
                    self.upload = None;
                    self.mission_ack(peer.0, peer.1, MavMissionResult::MAV_MISSION_ACCEPTED);
                    self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mission cleared");
                    return;
                }
                if d.count > 500 {
                    self.mission_ack(peer.0, peer.1, MavMissionResult::MAV_MISSION_NO_SPACE);
                    return;
                }
                self.upload = Some(UploadState {
                    expected: d.count,
                    items: vec![None; d.count as usize],
                    peer_sysid: peer.0,
                    peer_compid: peer.1,
                });
                self.request_mission_item(peer.0, peer.1, 0);
            }
            MavMessage::MISSION_ITEM_INT(d) => {
                let Some(upload) = self.upload.as_ref() else {
                    return;
                };
                let upload_peer = (upload.peer_sysid, upload.peer_compid);
                if d.seq >= upload.expected {
                    self.upload = None;
                    self.mission_ack(
                        upload_peer.0,
                        upload_peer.1,
                        MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
                    );
                    return;
                }
                let item = match self.convert_mission_item(d) {
                    Ok(item) => item,
                    Err(result) => {
                        self.upload = None;
                        self.mission_ack(upload_peer.0, upload_peer.1, result);
                        return;
                    }
                };
                let (next, done) = {
                    let upload = self.upload.as_mut().unwrap();
                    upload.items[d.seq as usize] = Some(item);
                    let next = upload.items.iter().position(|x| x.is_none());
                    let done = if next.is_none() {
                        Some(
                            upload
                                .items
                                .drain(..)
                                .map(|x| x.expect("all mission items present"))
                                .collect::<Vec<_>>(),
                        )
                    } else {
                        None
                    };
                    (next, done)
                };
                match done {
                    Some(items) => {
                        self.upload = None;
                        self.mission = items;
                        self.mission_seq = 0;
                        self.mission_item_time = self.time;
                        self.mission_ack(
                            upload_peer.0,
                            upload_peer.1,
                            MavMissionResult::MAV_MISSION_ACCEPTED,
                        );
                        self.outbox.push(mission_current_message(0));
                        self.status_text(
                            MavSeverity::MAV_SEVERITY_INFO,
                            &format!("Mission received ({} items)", self.mission.len()),
                        );
                    }
                    None => {
                        self.request_mission_item(
                            upload_peer.0,
                            upload_peer.1,
                            next.unwrap_or(0) as u16,
                        );
                    }
                }
            }
            MavMessage::MISSION_REQUEST_INT(d) => {
                if self.is_for_me(d.target_system, d.target_component) {
                    self.serve_mission_item(peer, d.seq);
                }
            }
            MavMessage::MISSION_REQUEST(d) => {
                if self.is_for_me(d.target_system, d.target_component) {
                    self.serve_mission_item(peer, d.seq);
                }
            }
            MavMessage::MISSION_REQUEST_LIST(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                self.outbox
                    .push(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                        count: self.mission.len() as u16,
                        target_system: peer.0,
                        target_component: peer.1,
                    }));
            }
            MavMessage::MISSION_CLEAR_ALL(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                self.mission.clear();
                self.mission_seq = 0;
                self.upload = None;
                self.mission_ack(peer.0, peer.1, MavMissionResult::MAV_MISSION_ACCEPTED);
                self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mission cleared");
            }
            MavMessage::MISSION_SET_CURRENT(d) => {
                if !self.is_for_me(d.target_system, d.target_component) {
                    return;
                }
                if (d.seq as usize) < self.mission.len() {
                    self.mission_seq = d.seq as usize;
                    self.mission_item_time = self.time;
                    self.outbox.push(mission_current_message(d.seq));
                }
            }
            _ => {}
        }
    }

    fn serve_mission_item(&mut self, peer: (u8, u8), seq: u16) {
        if seq as usize >= self.mission.len() {
            self.mission_ack(
                peer.0,
                peer.1,
                MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
            );
            return;
        }
        let item = self.mission[seq as usize].clone();
        let msg = self.mission_item_message(&item, seq, peer.0, peer.1);
        self.outbox.push(msg);
    }

    fn handle_command_long(&mut self, d: &COMMAND_LONG_DATA, state: &VehicleState) {
        let p1 = d.param1 as f64;
        let p2 = d.param2 as f64;
        let p4 = d.param4 as f64;
        let p5 = d.param5 as f64;
        let p6 = d.param6 as f64;
        let p7 = d.param7 as f64;
        let result = match d.command {
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
                let arm = p1 >= 0.5;
                if arm {
                    if !self.armed {
                        self.armed = true;
                        self.hold_pos = state.pos_ned;
                        self.hold_yaw = state.heading_rad();
                        self.vz_integral = 0.0;
                        self.fw_alt_int = 0.0;
                        self.land_timer = 0.0;
                        if self.mode == FlightMode::Land {
                            self.mode = FlightMode::Loiter;
                        }
                        self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Armed");
                    }
                } else {
                    self.disarm();
                }
                MavResult::MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_NAV_TAKEOFF => {
                if !self.armed {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Takeoff denied: not armed",
                    );
                    MavResult::MAV_RESULT_DENIED
                } else {
                    let alt = if p7.is_finite() && p7 > 0.0 {
                        clamp(p7, 1.0, 500.0)
                    } else {
                        15.0
                    };
                    self.start_takeoff(state, alt);
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            MavCmd::MAV_CMD_NAV_LAND => {
                if !self.armed {
                    self.status_text(MavSeverity::MAV_SEVERITY_WARNING, "Land denied: not armed");
                    MavResult::MAV_RESULT_DENIED
                } else {
                    self.start_land(state, None);
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                if !self.armed {
                    self.status_text(MavSeverity::MAV_SEVERITY_WARNING, "RTL denied: not armed");
                    MavResult::MAV_RESULT_DENIED
                } else {
                    self.start_rtl(state);
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            MavCmd::MAV_CMD_DO_SET_MODE => {
                if !p1.is_finite() || p1 < 0.0 {
                    MavResult::MAV_RESULT_DENIED
                } else {
                    let code = p1.round() as u32;
                    match FlightMode::from_custom_mode(code) {
                        Some(mode) => self.request_mode(mode, state),
                        None => {
                            self.status_text(
                                MavSeverity::MAV_SEVERITY_WARNING,
                                &format!("Unsupported mode {code}"),
                            );
                            MavResult::MAV_RESULT_UNSUPPORTED
                        }
                    }
                }
            }
            MavCmd::MAV_CMD_DO_CHANGE_SPEED => {
                self.apply_change_speed(p1, p2);
                MavResult::MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_MISSION_START => {
                if self.mission.is_empty() {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Mission start denied: no mission",
                    );
                    MavResult::MAV_RESULT_DENIED
                } else {
                    let first = if p1.is_finite() && p1 >= 0.0 {
                        (p1.round() as usize).min(self.mission.len() - 1)
                    } else {
                        0
                    };
                    self.armed = true;
                    self.mode = FlightMode::Auto;
                    self.mission_seq = first;
                    self.mission_item_time = self.time;
                    self.guided = GuidedTarget::None;
                    self.vz_integral = 0.0;
                    self.fw_alt_int = 0.0;
                    self.land_timer = 0.0;
                    self.outbox.push(mission_current_message(first as u16));
                    self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mission started");
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            MavCmd::MAV_CMD_DO_REPOSITION => {
                if !self.armed {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Reposition denied: not armed",
                    );
                    MavResult::MAV_RESULT_DENIED
                } else if !p5.is_finite()
                    || !p6.is_finite()
                    || !p7.is_finite()
                    || p5.abs() > 90.0
                    || p6.abs() > 180.0
                {
                    MavResult::MAV_RESULT_DENIED
                } else {
                    // COMMAND_LONG carries degrees; altitude is relative to home.
                    let pos = self.home.geo_to_ned(p5, p6, self.home.alt_msl + p7);
                    self.enter_guided(state);
                    let mut target = PosTarget::hold(pos, self.hold_yaw);
                    target.pos = pos;
                    if p4.is_finite() {
                        target.yaw = Some(p4.to_radians());
                    }
                    self.guided = GuidedTarget::Position(target.clone());
                    if let Some(yaw) = target.yaw {
                        self.hold_yaw = wrap_pi(yaw);
                    }
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => MavResult::MAV_RESULT_ACCEPTED,
            _ => MavResult::MAV_RESULT_UNSUPPORTED,
        };
        self.ack(d.command, result);
    }

    // -----------------------------------------------------------------------
    // Mode / state transition helpers
    // -----------------------------------------------------------------------

    fn disarm(&mut self) {
        if self.armed {
            self.armed = false;
            self.guided = GuidedTarget::None;
            self.mode = FlightMode::Loiter;
            self.land_timer = 0.0;
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Disarmed");
        }
    }

    fn enter_guided(&mut self, state: &VehicleState) {
        if self.mode != FlightMode::Guided {
            self.mode = FlightMode::Guided;
            self.hold_pos = state.pos_ned;
            self.hold_yaw = state.heading_rad();
            self.guided = GuidedTarget::None;
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mode GUIDED");
        }
    }

    fn start_takeoff(&mut self, state: &VehicleState, alt_rel: f64) {
        self.mode = FlightMode::Takeoff;
        self.takeoff_alt_rel = alt_rel;
        self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt_rel];
        self.hold_yaw = state.heading_rad();
        self.guided = GuidedTarget::None;
        self.land_timer = 0.0;
        self.vz_integral = 0.0;
        self.fw_alt_int = 0.0;
        self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mode TAKEOFF");
    }

    fn start_land(&mut self, state: &VehicleState, xy: Option<[f64; 2]>) {
        self.mode = FlightMode::Land;
        let (x, y) = match xy {
            Some(p) => (p[0], p[1]),
            None => (state.pos_ned[0], state.pos_ned[1]),
        };
        self.hold_pos = [x, y, state.pos_ned[2]];
        self.hold_yaw = state.heading_rad();
        self.guided = GuidedTarget::None;
        self.land_timer = 0.0;
        self.vz_integral = 0.0;
        self.fw_alt_int = 0.0;
        self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mode LAND");
    }

    fn start_rtl(&mut self, state: &VehicleState) {
        self.mode = FlightMode::Rtl;
        let min_alt = if self.kind.is_multirotor() {
            15.0
        } else {
            20.0
        };
        self.rtl_alt_rel = state.altitude_rel_m().max(min_alt);
        self.guided = GuidedTarget::None;
        self.vz_integral = 0.0;
        self.fw_alt_int = 0.0;
        self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mode RTL");
    }

    fn start_loiter(&mut self, state: &VehicleState) {
        self.mode = FlightMode::Loiter;
        self.hold_pos = state.pos_ned;
        self.hold_yaw = state.heading_rad();
        self.guided = GuidedTarget::None;
        self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mode LOITER");
    }

    fn request_mode(&mut self, mode: FlightMode, state: &VehicleState) -> MavResult {
        match mode {
            FlightMode::Auto => {
                if self.mission.is_empty() {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Mode AUTO denied: no mission",
                    );
                    return MavResult::MAV_RESULT_DENIED;
                }
                self.mode = FlightMode::Auto;
                if self.mission_seq >= self.mission.len() {
                    self.mission_seq = 0;
                }
                self.mission_item_time = self.time;
                self.guided = GuidedTarget::None;
                self.outbox
                    .push(mission_current_message(self.mission_seq as u16));
                self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mode AUTO");
                MavResult::MAV_RESULT_ACCEPTED
            }
            FlightMode::Guided => {
                let was_guided = self.mode == FlightMode::Guided;
                self.enter_guided(state);
                if was_guided {
                    self.guided = GuidedTarget::None;
                }
                MavResult::MAV_RESULT_ACCEPTED
            }
            FlightMode::Loiter => {
                self.start_loiter(state);
                MavResult::MAV_RESULT_ACCEPTED
            }
            FlightMode::Land => {
                self.start_land(state, None);
                MavResult::MAV_RESULT_ACCEPTED
            }
            FlightMode::Rtl => {
                self.start_rtl(state);
                MavResult::MAV_RESULT_ACCEPTED
            }
            FlightMode::Takeoff => {
                if !self.armed {
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        "Takeoff denied: not armed",
                    );
                    return MavResult::MAV_RESULT_DENIED;
                }
                self.start_takeoff(state, 15.0);
                MavResult::MAV_RESULT_ACCEPTED
            }
        }
    }

    fn apply_change_speed(&mut self, speed: f64, throttle_pct: f64) {
        if speed.is_finite() && speed > 0.0 {
            let v = if self.kind.is_multirotor() {
                clamp(speed, 0.5, self.cfg.mr_max_horiz_speed)
            } else {
                clamp(speed, self.cfg.fw_min_airspeed, 80.0)
            };
            self.speed_override = Some(v);
        } else if speed.is_finite() && speed < 0.0 {
            self.speed_override = None;
        }
        if throttle_pct.is_finite() && throttle_pct >= 0.0 {
            self.throttle_override = Some(clamp(throttle_pct / 100.0, 0.0, 1.0));
        } else if throttle_pct.is_finite() && throttle_pct < 0.0 {
            self.throttle_override = None;
        }
    }
}

fn build_pos_target(
    pos: Vec3,
    vel: Vec3,
    acc: Vec3,
    yaw: f32,
    yaw_rate: f32,
    mask: u32,
    offset_base: Option<Vec3>,
) -> PosTarget {
    let m = decode_pos_mask(mask, yaw, yaw_rate);
    let pos = match offset_base {
        Some(base) => v_add(base, pos),
        None => pos,
    };
    PosTarget {
        pos,
        vel,
        acc,
        use_pos: m.use_pos,
        use_vel: m.use_vel,
        use_acc: m.use_acc,
        yaw: m.yaw,
        yaw_rate: m.yaw_rate,
    }
}

// ---------------------------------------------------------------------------
// Update loop + multirotor controller
// ---------------------------------------------------------------------------

impl DirectAutopilot {
    /// Advance the autopilot by one simulation tick and return actuator
    /// commands for the vehicle's FDM.
    pub fn update(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        self.time += dt;
        if !self.armed {
            // Keep the hold setpoint glued to the parked vehicle so the next
            // arm/takeoff starts from the real position and heading.
            self.hold_pos = state.pos_ned;
            self.hold_yaw = state.heading_rad();
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            self.land_timer = 0.0;
            return ActuatorCommand::zero(self.kind.actuator_channels());
        }
        match self.kind {
            FdmKind::Multirotor => self.update_mr(state, telemetry, dt),
            FdmKind::FixedWing => self.update_fw(state, telemetry, dt),
        }
    }

    fn update_mr(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let _ = telemetry;
        match self.mode {
            FlightMode::Guided => match self.guided.clone() {
                GuidedTarget::Attitude(t) => self.mr_attitude_control(state, &t),
                GuidedTarget::Position(t) => {
                    if let Some(yaw) = t.yaw {
                        self.hold_yaw = wrap_pi(yaw);
                    } else if let Some(rate) = t.yaw_rate {
                        self.hold_yaw = wrap_pi(self.hold_yaw + rate * dt);
                    }
                    self.mr_pos_control(state, &t, dt)
                }
                GuidedTarget::None => {
                    let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
                    self.mr_pos_control(state, &t, dt)
                }
            },
            FlightMode::Loiter => {
                let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
                self.mr_pos_control(state, &t, dt)
            }
            FlightMode::Takeoff => self.mr_takeoff_control(state, dt),
            FlightMode::Land => self.mr_land_control(state, dt),
            FlightMode::Rtl => self.mr_rtl_control(state, dt),
            FlightMode::Auto => self.mr_auto_control(state, dt),
        }
    }

    fn mr_takeoff_control(&mut self, state: &VehicleState, dt: f64) -> ActuatorCommand {
        let alt = self.takeoff_alt_rel;
        if !state.on_ground && state.altitude_rel_m() >= alt - 0.35 {
            self.mode = FlightMode::Loiter;
            self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Takeoff complete");
            let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
            return self.mr_pos_control(state, &t, dt);
        }
        let t = PosTarget {
            pos: [self.hold_pos[0], self.hold_pos[1], -alt],
            ..PosTarget::hold(self.hold_pos, self.hold_yaw)
        };
        self.mr_pos_control(state, &t, dt)
    }

    fn mr_land_control(&mut self, state: &VehicleState, dt: f64) -> ActuatorCommand {
        if state.on_ground || state.altitude_rel_m() <= 0.10 {
            self.land_timer += dt;
            if self.land_timer >= 0.35 {
                self.armed = false;
                self.mode = FlightMode::Loiter;
                self.land_timer = 0.0;
                self.vz_integral = 0.0;
                self.fw_alt_int = 0.0;
                self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Landed, disarmed");
            }
            return ActuatorCommand::zero(self.kind.actuator_channels());
        }
        self.land_timer = 0.0;
        // Hold horizontal position while descending at 0.8 m/s (NED +z).
        let cmd = PosTarget {
            pos: [self.hold_pos[0], self.hold_pos[1], state.pos_ned[2]],
            vel: [0.0, 0.0, 0.8],
            acc: [0.0; 3],
            use_pos: [true, true, false],
            use_vel: [false, false, true],
            use_acc: [false; 3],
            yaw: Some(self.hold_yaw),
            yaw_rate: None,
        };
        self.mr_pos_control(state, &cmd, dt)
    }

    fn mr_rtl_control(&mut self, state: &VehicleState, dt: f64) -> ActuatorCommand {
        let dist_h =
            (state.pos_ned[0] * state.pos_ned[0] + state.pos_ned[1] * state.pos_ned[1]).sqrt();
        let capture = clamp(self.cfg.mr_wp_accept_radius, 1.0, 3.0);
        if dist_h <= capture {
            self.mode = FlightMode::Land;
            self.hold_pos = [0.0, 0.0, state.pos_ned[2]];
            self.land_timer = 0.0;
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            return self.mr_land_control(state, dt);
        }
        let t = PosTarget {
            pos: [0.0, 0.0, -self.rtl_alt_rel],
            ..PosTarget::hold(self.hold_pos, self.hold_yaw)
        };
        self.mr_pos_control(state, &t, dt)
    }

    /// Advance to the next mission item, publishing `MISSION_ITEM_REACHED`
    /// and `MISSION_CURRENT`. Completes the mission into LOITER at the end.
    fn advance_mission(&mut self, state: &VehicleState) {
        if self.mission_seq < self.mission.len() {
            self.outbox
                .push(mission_item_reached_message(self.mission_seq as u16));
        }
        self.mission_seq += 1;
        self.mission_item_time = self.time;
        if self.mission_seq >= self.mission.len() {
            self.mode = FlightMode::Loiter;
            self.hold_pos = state.pos_ned;
            self.hold_yaw = state.heading_rad();
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mission complete");
        } else {
            self.outbox
                .push(mission_current_message(self.mission_seq as u16));
        }
    }

    fn loiter_duration(item: &MissionItem, turns_seconds_per_turn: f64) -> f64 {
        match item.command {
            MavCmd::MAV_CMD_NAV_LOITER_TIME => (item.param1 as f64).max(0.0),
            MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                (item.param1 as f64).abs().max(1.0) * turns_seconds_per_turn
            }
            _ => 0.0,
        }
    }

    fn mr_auto_control(&mut self, state: &VehicleState, dt: f64) -> ActuatorCommand {
        for _ in 0..MAX_IMMEDIATE_SKIPS {
            if self.mission_seq >= self.mission.len() {
                self.mode = FlightMode::Loiter;
                self.hold_pos = state.pos_ned;
                self.vz_integral = 0.0;
                self.fw_alt_int = 0.0;
                let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
                return self.mr_pos_control(state, &t, dt);
            }
            let item = self.mission[self.mission_seq].clone();
            match item.command {
                MavCmd::MAV_CMD_NAV_TAKEOFF => {
                    let alt = if item.has_target {
                        (-item.target_ned[2]).max(1.0)
                    } else {
                        15.0
                    };
                    if !state.on_ground && state.altitude_rel_m() >= alt - 0.35 {
                        self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
                        self.advance_mission(state);
                        continue;
                    }
                    let t = PosTarget {
                        pos: [self.hold_pos[0], self.hold_pos[1], -alt],
                        ..PosTarget::hold(self.hold_pos, self.hold_yaw)
                    };
                    return self.mr_pos_control(state, &t, dt);
                }
                MavCmd::MAV_CMD_NAV_WAYPOINT => {
                    if !item.has_target {
                        self.advance_mission(state);
                        continue;
                    }
                    let radius = if item.param2.is_finite() && item.param2 > 0.1 {
                        item.param2 as f64
                    } else {
                        self.cfg.mr_wp_accept_radius
                    };
                    let t = PosTarget::hold(item.target_ned, self.hold_yaw);
                    let dh = ((state.pos_ned[0] - t.pos[0]).powi(2)
                        + (state.pos_ned[1] - t.pos[1]).powi(2))
                    .sqrt();
                    let dz = (state.pos_ned[2] - t.pos[2]).abs();
                    if dh <= radius && dz <= radius.max(2.0) {
                        self.advance_mission(state);
                        continue;
                    }
                    return self.mr_pos_control(state, &t, dt);
                }
                MavCmd::MAV_CMD_NAV_LOITER_UNLIM => {
                    let t = if item.has_target {
                        PosTarget::hold(item.target_ned, self.hold_yaw)
                    } else {
                        PosTarget::hold(self.hold_pos, self.hold_yaw)
                    };
                    return self.mr_pos_control(state, &t, dt);
                }
                MavCmd::MAV_CMD_NAV_LOITER_TIME | MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                    let duration = Self::loiter_duration(&item, 18.0);
                    if self.time - self.mission_item_time >= duration {
                        self.advance_mission(state);
                        continue;
                    }
                    let t = if item.has_target {
                        PosTarget::hold(item.target_ned, self.hold_yaw)
                    } else {
                        PosTarget::hold(self.hold_pos, self.hold_yaw)
                    };
                    return self.mr_pos_control(state, &t, dt);
                }
                MavCmd::MAV_CMD_NAV_LOITER_TO_ALT => {
                    if item.has_target {
                        let alt = -item.target_ned[2];
                        if (state.altitude_rel_m() - alt).abs() < 1.0 {
                            self.advance_mission(state);
                            continue;
                        }
                        let t = PosTarget::hold(item.target_ned, self.hold_yaw);
                        return self.mr_pos_control(state, &t, dt);
                    }
                    self.advance_mission(state);
                    continue;
                }
                MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                    self.start_rtl(state);
                    return self.mr_rtl_control(state, dt);
                }
                MavCmd::MAV_CMD_NAV_LAND => {
                    let xy = if item.has_target
                        && item.target_ned[0].hypot(item.target_ned[1]) < 1.0e5
                    {
                        Some([item.target_ned[0], item.target_ned[1]])
                    } else {
                        None
                    };
                    self.start_land(state, xy);
                    return self.mr_land_control(state, dt);
                }
                MavCmd::MAV_CMD_DO_CHANGE_SPEED => {
                    self.apply_change_speed(item.param1 as f64, item.param2 as f64);
                    self.advance_mission(state);
                    continue;
                }
                _ => {
                    let seq = self.mission_seq;
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        &format!("Skipping unsupported mission item at seq {seq}"),
                    );
                    self.advance_mission(state);
                    continue;
                }
            }
        }
        let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
        self.mr_pos_control(state, &t, dt)
    }

    /// Cascaded position -> velocity -> acceleration -> attitude -> rate
    /// controller for the multirotor.
    fn mr_pos_control(
        &mut self,
        state: &VehicleState,
        target: &PosTarget,
        dt: f64,
    ) -> ActuatorCommand {
        let c = &self.cfg;
        let pos = state.pos_ned;
        let vel = state.vel_ned;
        let max_h = self.speed_override.unwrap_or(c.mr_max_horiz_speed);

        // Horizontal velocity setpoint.
        let mut vel_des = [0.0, 0.0];
        for i in 0..2 {
            let pe = if target.use_pos[i] {
                target.pos[i] - pos[i]
            } else {
                0.0
            };
            let ff = if target.use_vel[i] {
                target.vel[i]
            } else {
                0.0
            };
            vel_des[i] = ff + c.mr_kp_pos_h * pe;
        }
        let speed_h = (vel_des[0] * vel_des[0] + vel_des[1] * vel_des[1]).sqrt();
        if speed_h > max_h && speed_h > 1e-9 {
            let s = max_h / speed_h;
            vel_des[0] *= s;
            vel_des[1] *= s;
        }

        // Horizontal inertial acceleration.
        let mut acc_h = [0.0, 0.0];
        for i in 0..2 {
            let ff = if target.use_acc[i] {
                target.acc[i]
            } else {
                0.0
            };
            acc_h[i] = ff + c.mr_kp_vel_h * (vel_des[i] - vel[i]);
        }
        let an = (acc_h[0] * acc_h[0] + acc_h[1] * acc_h[1]).sqrt();
        let max_ha = c.mr_max_horiz_accel.max(0.1);
        if an > max_ha && an > 1e-9 {
            let s = max_ha / an;
            acc_h[0] *= s;
            acc_h[1] *= s;
        }

        // Vertical axis (NED, positive down).
        let z_err = if target.use_pos[2] {
            target.pos[2] - pos[2]
        } else {
            0.0
        };
        let vz_ff = if target.use_vel[2] {
            target.vel[2]
        } else {
            0.0
        };
        let vz_des = clamp(
            vz_ff + c.mr_kp_pos_z * z_err,
            -c.mr_max_vert_speed,
            c.mr_max_vert_speed,
        );
        let az_ff = if target.use_acc[2] {
            target.acc[2]
        } else {
            0.0
        };
        let vz_err = vz_des - vel[2];
        self.vz_integral = clamp(self.vz_integral + c.mr_ki_vz * vz_err * dt, -3.0, 3.0);
        let az = clamp(
            az_ff + c.mr_kp_vz * vz_err + self.vz_integral,
            -c.mr_max_vert_accel_up,
            c.mr_max_vert_accel_down,
        );

        // Desired thrust force per unit mass (NED) -> attitude + collective.
        let thrust_force = [acc_h[0], acc_h[1], az - GRAVITY];
        let u = v_norm(thrust_force) / GRAVITY;
        let base = clamp(
            c.mr_hover_throttle + (u - 1.0) * c.mr_throttle_per_tw,
            0.0,
            1.0,
        );
        let q_des = quat_from_thrust_and_yaw(thrust_force, self.hold_yaw);
        let err = quat_error_body(state.quat, q_des);
        let p_des = c.mr_k_att * err[0];
        let q_des_rate = c.mr_k_att * err[1];
        let mut r_des = c.mr_k_att_yaw * err[2];
        if target.yaw.is_none() {
            if let Some(yr) = target.yaw_rate {
                r_des += yr;
            }
        }
        self.mr_mix(state, base, p_des, q_des_rate, r_des)
    }

    /// Rate loop + quad-X motor mixer. Output order matches the JSBSim F450
    /// convention `[FR, AL, FL, AR]`.
    fn mr_mix(
        &self,
        state: &VehicleState,
        base: f64,
        p_rate_des: f64,
        q_rate_des: f64,
        r_rate_des: f64,
    ) -> ActuatorCommand {
        let c = &self.cfg;
        let p = state.omega_body[0];
        let q = state.omega_body[1];
        let r = state.omega_body[2];
        let roll = clamp(c.mr_k_rate * (p_rate_des - p), -MR_MIX_LIMIT, MR_MIX_LIMIT);
        let pitch = clamp(c.mr_k_rate * (q_rate_des - q), -MR_MIX_LIMIT, MR_MIX_LIMIT);
        let yaw = clamp(
            c.mr_k_rate_yaw * (r_rate_des - r),
            -MR_MIX_LIMIT,
            MR_MIX_LIMIT,
        );
        let u_fr = (base - roll + pitch + yaw).clamp(0.0, 1.0);
        let u_al = (base + roll - pitch + yaw).clamp(0.0, 1.0);
        let u_fl = (base + roll + pitch - yaw).clamp(0.0, 1.0);
        let u_ar = (base - roll - pitch - yaw).clamp(0.0, 1.0);
        ActuatorCommand::from_channels([u_fr, u_al, u_fl, u_ar])
    }

    fn mr_attitude_control(&self, state: &VehicleState, target: &AttTarget) -> ActuatorCommand {
        let c = &self.cfg;
        let base = if target.ignore_thrust {
            c.mr_hover_throttle
        } else {
            clamp(target.thrust, 0.0, 1.0)
        };
        let (p_des, q_des, r_des) = if target.ignore_attitude {
            // Rate-only control: drive body rates directly.
            (
                if target.ignore_rates[0] {
                    0.0
                } else {
                    target.rates[0]
                },
                if target.ignore_rates[1] {
                    0.0
                } else {
                    target.rates[1]
                },
                if target.ignore_rates[2] {
                    0.0
                } else {
                    target.rates[2]
                },
            )
        } else {
            let q_target = quat_normalize(target.quat);
            let err = quat_error_body(state.quat, q_target);
            (
                c.mr_k_att * err[0]
                    + if target.ignore_rates[0] {
                        0.0
                    } else {
                        target.rates[0]
                    },
                c.mr_k_att * err[1]
                    + if target.ignore_rates[1] {
                        0.0
                    } else {
                        target.rates[1]
                    },
                c.mr_k_att_yaw * err[2]
                    + if target.ignore_rates[2] {
                        0.0
                    } else {
                        target.rates[2]
                    },
            )
        };
        self.mr_mix(state, base, p_des, q_des, r_des)
    }
}

// ---------------------------------------------------------------------------
// Fixed-wing guidance + controller
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
enum FwNav {
    FlyTo {
        target_h: [f64; 2],
        alt_rel: f64,
        yaw_override: Option<f64>,
    },
    Orbit {
        center_h: [f64; 2],
        radius: f64,
        right: bool,
        alt_rel: f64,
    },
    HeadingAlt {
        heading: f64,
        alt_rel: f64,
        speed: f64,
    },
}

impl DirectAutopilot {
    fn fw_cruise_speed(&self) -> f64 {
        self.speed_override
            .unwrap_or(self.cfg.fw_cruise_airspeed_mps)
    }

    fn update_fw(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        match self.mode {
            FlightMode::Guided => match self.guided.clone() {
                GuidedTarget::Attitude(t) => self.fw_attitude_control(state, telemetry, &t),
                GuidedTarget::Position(t) => {
                    if let Some(yaw) = t.yaw {
                        self.hold_yaw = wrap_pi(yaw);
                    } else if let Some(rate) = t.yaw_rate {
                        self.hold_yaw = wrap_pi(self.hold_yaw + rate * dt);
                    }
                    self.fw_pos_target(state, telemetry, &t, dt)
                }
                GuidedTarget::None => self.fw_orbit(
                    state,
                    telemetry,
                    [self.hold_pos[0], self.hold_pos[1]],
                    self.cfg.fw_loiter_radius_m,
                    self.cfg.fw_loiter_right,
                    -self.hold_pos[2],
                    dt,
                ),
            },
            FlightMode::Loiter => self.fw_orbit(
                state,
                telemetry,
                [self.hold_pos[0], self.hold_pos[1]],
                self.cfg.fw_loiter_radius_m,
                self.cfg.fw_loiter_right,
                -self.hold_pos[2],
                dt,
            ),
            FlightMode::Takeoff => self.fw_takeoff_control(state, telemetry, dt),
            FlightMode::Land => self.fw_land_control(state, telemetry, dt),
            FlightMode::Rtl => self.fw_rtl_control(state, telemetry, dt),
            FlightMode::Auto => self.fw_auto_control(state, telemetry, dt),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn fw_orbit(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        center_h: [f64; 2],
        radius: f64,
        right: bool,
        alt_rel: f64,
        dt: f64,
    ) -> ActuatorCommand {
        let nav = FwNav::Orbit {
            center_h,
            radius,
            right,
            alt_rel,
        };
        self.fw_nav(state, telemetry, &nav, dt)
    }

    /// Altitude error -> desired climb rate -> pitch command.
    ///
    /// Uses a flight-path-angle feed-forward (`gamma = climb / airspeed`)
    /// plus a small bank compensation so a level turn does not need a
    /// permanent altitude error to hold its pitch attitude, then adds
    /// climb-rate error feedback.
    #[allow(clippy::too_many_arguments)]
    fn fw_alt_to_pitch(
        &mut self,
        alt_target: f64,
        alt_rel: f64,
        climb: f64,
        airspeed: f64,
        bank: f64,
        dt: f64,
        use_integral: bool,
    ) -> (f64, f64) {
        let c = self.cfg.clone();
        let alt_err = alt_target - alt_rel;
        let climb_des = clamp(
            c.fw_k_alt * alt_err,
            -c.fw_max_climb_rate_mps,
            c.fw_max_climb_rate_mps,
        );
        if use_integral {
            // Slow integral on altitude error removes steady-state altitude
            // offsets caused by airframe trim / inner-loop droop. Bounded so
            // it cannot wind up into an unrecoverable pitch demand.
            self.fw_alt_int = clamp(
                self.fw_alt_int + c.fw_k_alt_i * alt_err * dt,
                -c.fw_max_pitch_rad,
                c.fw_max_pitch_rad,
            );
        }
        let int_term = if use_integral { self.fw_alt_int } else { 0.0 };
        let v = airspeed.max(c.fw_min_airspeed);
        let gamma = (climb_des / v).clamp(-0.35, 0.35).asin();
        let bank_comp = ((1.0 / bank.cos().max(0.5)) - 1.0) * 0.25;
        let pitch_ff = c.fw_pitch_trim_rad + gamma + bank_comp + int_term;
        let pitch_des = clamp(
            pitch_ff + c.fw_k_vz * (climb_des - climb),
            -c.fw_max_pitch_rad,
            c.fw_max_pitch_rad,
        );
        (pitch_des, climb_des)
    }

    /// Airspeed error plus climb/bank feed-forward -> throttle command.
    fn fw_speed_to_throttle(
        &self,
        speed_cmd: f64,
        airspeed: f64,
        climb_des: f64,
        bank: f64,
    ) -> f64 {
        let c = &self.cfg;
        if let Some(th) = self.throttle_override {
            return th;
        }
        let turn_drag = 0.5 * ((1.0 / bank.cos().max(0.5)) - 1.0);
        clamp(
            c.fw_cruise_throttle
                + c.fw_k_airspeed * (speed_cmd - airspeed)
                + c.fw_k_climb_throttle * (climb_des.max(0.0) + 6.0 * turn_drag),
            0.0,
            1.0,
        )
    }

    /// Inner-loop attitude controller. `r_des_override` replaces the
    /// coordinated-turn yaw-rate feed-forward when `Some`.
    fn fw_actuate(
        &self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        bank_des: f64,
        pitch_des: f64,
        throttle: f64,
        r_des_override: Option<f64>,
    ) -> ActuatorCommand {
        let c = &self.cfg;
        let (roll, pitch, _yaw) = quat_to_euler(state.quat);
        let (p, q, r) = (
            state.omega_body[0],
            state.omega_body[1],
            state.omega_body[2],
        );
        // Aileron: bank angle -> roll-rate command -> aileron.
        let p_des = c.fw_k_roll_att * (bank_des - roll);
        let aileron = clamp(c.fw_k_roll_rate * (p_des - p), -1.0, 1.0);
        // Elevator: pitch angle -> pitch-rate command -> elevator
        // (JSBSim: positive elevator = nose down).
        let q_des = c.fw_k_pitch_att * (pitch_des - pitch);
        let elevator = clamp(c.fw_k_pitch_rate * (q - q_des), -1.0, 1.0);
        // Rudder: coordinate turns (r_des = g*tan(bank)/V).
        // (JSBSim: positive rudder = nose left, positive r = yaw right.)
        let r_des = match r_des_override {
            Some(v) => v,
            None => {
                let v = telemetry.airspeed_mps.max(c.fw_min_airspeed);
                GRAVITY * bank_des.tan() / v
            }
        };
        let rudder = clamp(-c.fw_k_yaw_rate * (r_des - r), -1.0, 1.0);
        ActuatorCommand::from_channels([clamp(throttle, 0.0, 1.0), aileron, elevator, rudder])
    }

    /// Guidance layer: lateral heading/bank, altitude/pitch, airspeed/throttle
    /// and stall protection, then the inner-loop controller.
    fn fw_nav(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        nav: &FwNav,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        // Non-takeoff guidance must never roll along the ground: if the
        // aircraft is on the ground (e.g. after a touch-down in RTL/LAND),
        // cut power and hold the wings level instead of taxiing.
        if state.on_ground {
            self.fw_alt_int = 0.0;
            return self.fw_actuate(state, telemetry, 0.0, 0.0, 0.0, None);
        }
        let (_, _, yaw) = quat_to_euler(state.quat);
        let pos = state.pos_ned;
        let alt_rel = state.altitude_rel_m();
        let climb = state.climb_rate_mps();
        let (bank_des, alt_target, nav_speed) = match nav {
            FwNav::FlyTo {
                target_h,
                alt_rel: alt,
                yaw_override,
            } => {
                let dx = target_h[0] - pos[0];
                let dy = target_h[1] - pos[1];
                let dist = dx.hypot(dy);
                let hdg_des = match yaw_override {
                    Some(y) if dist < 25.0 => *y,
                    _ => dy.atan2(dx),
                };
                let bank = clamp(
                    c.fw_k_heading * wrap_pi(hdg_des - yaw),
                    -c.fw_max_bank_rad,
                    c.fw_max_bank_rad,
                );
                (bank, *alt, self.fw_cruise_speed())
            }
            FwNav::Orbit {
                center_h,
                radius,
                right,
                alt_rel: alt,
            } => {
                let dx = pos[0] - center_h[0];
                let dy = pos[1] - center_h[1];
                let dist = dx.hypot(dy).max(1e-3);
                let (ex, ey) = (dx / dist, dy / dist);
                let r = radius.max(1.0);
                let k = 0.5 / r.max(10.0);
                let sign = if *right { 1.0 } else { -1.0 };
                let radial = -k * (dist - r);
                let mut tx = -sign * ey + radial * ex;
                let mut ty = sign * ex + radial * ey;
                let tn = tx.hypot(ty);
                if tn < 1e-6 {
                    tx = 1.0;
                    ty = 0.0;
                } else {
                    tx /= tn;
                    ty /= tn;
                }
                let hdg_des = ty.atan2(tx);
                let bank = clamp(
                    c.fw_k_heading * wrap_pi(hdg_des - yaw),
                    -c.fw_max_bank_rad,
                    c.fw_max_bank_rad,
                );
                (bank, *alt, self.fw_cruise_speed())
            }
            FwNav::HeadingAlt {
                heading,
                alt_rel: alt,
                speed,
            } => {
                let bank = clamp(
                    c.fw_k_heading * wrap_pi(*heading - yaw),
                    -c.fw_max_bank_rad,
                    c.fw_max_bank_rad,
                );
                (bank, *alt, *speed)
            }
        };
        let speed_cmd = self.speed_override.unwrap_or(nav_speed);
        // Reduce the bank limit when slow so turns do not eat the stall margin.
        let slow = (telemetry.airspeed_mps - c.fw_min_airspeed * 1.15)
            / (c.fw_cruise_airspeed_mps - c.fw_min_airspeed * 1.15).max(1.0);
        let bank_limit = c.fw_max_bank_rad * slow.clamp(0.35, 1.0);
        let mut bank = clamp(bank_des, -bank_limit, bank_limit);
        let (mut pitch_des, climb_des) = self.fw_alt_to_pitch(
            alt_target,
            alt_rel,
            climb,
            telemetry.airspeed_mps,
            bank,
            dt,
            true,
        );
        let mut throttle =
            self.fw_speed_to_throttle(speed_cmd, telemetry.airspeed_mps.max(0.0), climb_des, bank);
        if telemetry.airspeed_mps < c.fw_min_airspeed {
            // Stall protection: full power, nose down, wings level.
            throttle = 1.0;
            pitch_des = pitch_des.min(-0.12);
            bank = clamp(bank, -0.35, 0.35);
        }
        self.fw_actuate(state, telemetry, bank, pitch_des, throttle, None)
    }

    fn fw_attitude_control(
        &self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        target: &AttTarget,
    ) -> ActuatorCommand {
        let c = &self.cfg;
        let throttle = if target.ignore_thrust {
            self.throttle_override.unwrap_or(c.fw_cruise_throttle)
        } else {
            clamp(target.thrust, 0.0, 1.0)
        };
        if target.ignore_attitude {
            // Direct body-rate mode.
            let p_des = if target.ignore_rates[0] {
                0.0
            } else {
                target.rates[0]
            };
            let q_des = if target.ignore_rates[1] {
                0.0
            } else {
                target.rates[1]
            };
            let r_des = if target.ignore_rates[2] {
                0.0
            } else {
                target.rates[2]
            };
            let aileron = clamp(c.fw_k_roll_rate * (p_des - state.omega_body[0]), -1.0, 1.0);
            let elevator = clamp(c.fw_k_pitch_rate * (q_des - state.omega_body[1]), -1.0, 1.0);
            let rudder = clamp(-c.fw_k_yaw_rate * (r_des - state.omega_body[2]), -1.0, 1.0);
            return ActuatorCommand::from_channels([throttle, aileron, elevator, rudder]);
        }
        let (roll_des, pitch_des, yaw_des) = quat_to_euler(quat_normalize(target.quat));
        let (_, _, yaw) = quat_to_euler(state.quat);
        let bank_cmd = clamp(roll_des, -c.fw_max_bank_rad, c.fw_max_bank_rad);
        let pitch_cmd = clamp(pitch_des, -c.fw_max_pitch_rad, c.fw_max_pitch_rad);
        let r_des = clamp(c.fw_k_heading * wrap_pi(yaw_des - yaw), -0.7, 0.7);
        self.fw_actuate(state, telemetry, bank_cmd, pitch_cmd, throttle, Some(r_des))
    }

    fn fw_pos_target(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        t: &PosTarget,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        let pos = state.pos_ned;
        let alt_now = -pos[2];
        let alt_target = if t.use_pos[2] {
            -t.pos[2]
        } else if t.use_vel[2] {
            alt_now + clamp(t.vel[2] * 10.0, -50.0, 50.0)
        } else {
            alt_now
        };
        let has_h_pos = t.use_pos[0] && t.use_pos[1];
        let has_h_vel = t.use_vel[0] && t.use_vel[1];
        let speed = self.fw_cruise_speed();
        let nav = if has_h_pos {
            let dist = (t.pos[0] - pos[0]).hypot(t.pos[1] - pos[1]);
            if let Some(yaw) = t.yaw {
                FwNav::FlyTo {
                    target_h: [t.pos[0], t.pos[1]],
                    alt_rel: alt_target,
                    yaw_override: Some(yaw),
                }
            } else if dist > c.fw_loiter_radius_m {
                FwNav::FlyTo {
                    target_h: [t.pos[0], t.pos[1]],
                    alt_rel: alt_target,
                    yaw_override: None,
                }
            } else {
                FwNav::Orbit {
                    center_h: [t.pos[0], t.pos[1]],
                    radius: c.fw_loiter_radius_m,
                    right: c.fw_loiter_right,
                    alt_rel: alt_target,
                }
            }
        } else if has_h_vel && t.vel[0].hypot(t.vel[1]) > 0.5 {
            FwNav::HeadingAlt {
                heading: t.vel[1].atan2(t.vel[0]),
                alt_rel: alt_target,
                speed: clamp(t.vel[0].hypot(t.vel[1]), c.fw_min_airspeed, 80.0),
            }
        } else if let Some(yaw) = t.yaw {
            FwNav::HeadingAlt {
                heading: yaw,
                alt_rel: alt_target,
                speed,
            }
        } else {
            FwNav::Orbit {
                center_h: [pos[0], pos[1]],
                radius: c.fw_loiter_radius_m,
                right: c.fw_loiter_right,
                alt_rel: alt_target,
            }
        };
        self.fw_nav(state, telemetry, &nav, dt)
    }

    /// Fixed-wing takeoff: full throttle ground roll, rotate above 1.1x
    /// minimum airspeed, then climb to `alt_target` while holding heading.
    fn fw_takeoff_actuate(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        alt_target: f64,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        let (_, _, yaw) = quat_to_euler(state.quat);
        let bank_cmd = clamp(c.fw_k_heading * wrap_pi(self.hold_yaw - yaw), -0.3, 0.3);
        let pitch_cmd = if state.on_ground {
            if telemetry.airspeed_mps > c.fw_min_airspeed * 1.1 {
                0.12
            } else {
                0.0
            }
        } else {
            self.fw_alt_to_pitch(
                alt_target,
                state.altitude_rel_m(),
                state.climb_rate_mps(),
                telemetry.airspeed_mps,
                bank_cmd,
                dt,
                false,
            )
            .0
        };
        // Keep full power until the takeoff target altitude is captured. The
        // autopilot hands off to loiter within 1 m of the target, where the
        // cruise controller bleeds off any excess speed.
        let throttle = 1.0;
        self.fw_actuate(state, telemetry, bank_cmd, pitch_cmd, throttle, None)
    }

    fn fw_takeoff_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let cfg = self.cfg.clone();
        let c = &cfg;
        let alt = self.takeoff_alt_rel;
        if !state.on_ground && state.altitude_rel_m() >= alt - 1.0 {
            self.mode = FlightMode::Loiter;
            self.fw_alt_int = 0.0;
            self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Takeoff complete");
            return self.fw_orbit(
                state,
                telemetry,
                [state.pos_ned[0], state.pos_ned[1]],
                c.fw_loiter_radius_m,
                c.fw_loiter_right,
                alt,
                dt,
            );
        }
        self.fw_takeoff_actuate(state, telemetry, alt, dt)
    }

    fn fw_land_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let cfg = self.cfg.clone();
        let c = &cfg;
        if state.on_ground {
            self.land_timer += dt;
            if self.land_timer >= 1.0 && telemetry.airspeed_mps < 3.0 {
                self.armed = false;
                self.mode = FlightMode::Loiter;
                self.land_timer = 0.0;
                self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Landed, disarmed");
            }
            // Idle, wings level on the ground.
            return self.fw_actuate(state, telemetry, 0.0, 0.0, 0.0, None);
        }
        self.land_timer = 0.0;
        let (_, _, yaw) = quat_to_euler(state.quat);
        let bank_cmd = clamp(
            c.fw_k_heading * wrap_pi(self.hold_yaw - yaw),
            -c.fw_max_bank_rad * 0.5,
            c.fw_max_bank_rad * 0.5,
        );
        let airspeed = telemetry.airspeed_mps;
        let (pitch_cmd, throttle) = if airspeed < c.fw_min_airspeed * 1.05 {
            (-0.15, 0.35)
        } else {
            (-0.04, 0.0)
        };
        self.fw_actuate(state, telemetry, bank_cmd, pitch_cmd, throttle, None)
    }

    fn fw_rtl_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        let dist = state.pos_ned[0].hypot(state.pos_ned[1]);
        let alt = self.rtl_alt_rel;
        if dist > c.fw_loiter_radius_m {
            let nav = FwNav::FlyTo {
                target_h: [0.0, 0.0],
                alt_rel: alt,
                yaw_override: None,
            };
            self.fw_nav(state, telemetry, &nav, dt)
        } else {
            self.fw_orbit(
                state,
                telemetry,
                [0.0, 0.0],
                c.fw_loiter_radius_m,
                c.fw_loiter_right,
                alt,
                dt,
            )
        }
    }

    fn orbit_center_from_item(item: &MissionItem, state: &VehicleState) -> [f64; 2] {
        if item.has_target && item.target_ned[0].hypot(item.target_ned[1]) < 1.0e5 {
            [item.target_ned[0], item.target_ned[1]]
        } else {
            [state.pos_ned[0], state.pos_ned[1]]
        }
    }

    fn item_alt_rel(item: &MissionItem, state: &VehicleState) -> f64 {
        if item.has_target {
            let alt = -item.target_ned[2];
            if alt.is_finite() && alt > 2.0 {
                return alt;
            }
        }
        state.altitude_rel_m().max(10.0)
    }

    fn fw_auto_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let cfg = self.cfg.clone();
        let c = &cfg;
        for _ in 0..MAX_IMMEDIATE_SKIPS {
            if self.mission_seq >= self.mission.len() {
                self.mode = FlightMode::Loiter;
                self.hold_pos = state.pos_ned;
                let alt = state.altitude_rel_m().max(10.0);
                return self.fw_orbit(
                    state,
                    telemetry,
                    [state.pos_ned[0], state.pos_ned[1]],
                    c.fw_loiter_radius_m,
                    c.fw_loiter_right,
                    alt,
                    dt,
                );
            }
            let item = self.mission[self.mission_seq].clone();
            match item.command {
                MavCmd::MAV_CMD_NAV_TAKEOFF => {
                    let alt = if item.has_target {
                        (-item.target_ned[2]).max(1.0)
                    } else {
                        15.0
                    };
                    if !state.on_ground && state.altitude_rel_m() >= alt - 1.0 {
                        self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
                        self.advance_mission(state);
                        continue;
                    }
                    return self.fw_takeoff_actuate(state, telemetry, alt, dt);
                }
                MavCmd::MAV_CMD_NAV_WAYPOINT => {
                    if !item.has_target {
                        self.advance_mission(state);
                        continue;
                    }
                    let radius = if item.param2.is_finite() && item.param2 > 0.5 {
                        item.param2 as f64
                    } else {
                        c.fw_wp_accept_radius
                    };
                    let dist = (state.pos_ned[0] - item.target_ned[0])
                        .hypot(state.pos_ned[1] - item.target_ned[1]);
                    if dist <= radius {
                        self.advance_mission(state);
                        continue;
                    }
                    let nav = FwNav::FlyTo {
                        target_h: [item.target_ned[0], item.target_ned[1]],
                        alt_rel: Self::item_alt_rel(&item, state),
                        yaw_override: None,
                    };
                    return self.fw_nav(state, telemetry, &nav, dt);
                }
                MavCmd::MAV_CMD_NAV_LOITER_UNLIM => {
                    let center = Self::orbit_center_from_item(&item, state);
                    let radius = if item.param3.is_finite() && item.param3 > 0.0 {
                        item.param3 as f64
                    } else {
                        c.fw_loiter_radius_m
                    };
                    return self.fw_orbit(
                        state,
                        telemetry,
                        center,
                        radius,
                        c.fw_loiter_right,
                        Self::item_alt_rel(&item, state),
                        dt,
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_TIME | MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                    let center = Self::orbit_center_from_item(&item, state);
                    let radius = if item.param3.is_finite() && item.param3 > 0.0 {
                        item.param3 as f64
                    } else {
                        c.fw_loiter_radius_m
                    };
                    let speed = self.fw_cruise_speed().max(c.fw_min_airspeed);
                    let seconds_per_turn = std::f64::consts::TAU * radius.max(1.0) / speed;
                    let duration = Self::loiter_duration(&item, seconds_per_turn);
                    if self.time - self.mission_item_time >= duration {
                        self.advance_mission(state);
                        continue;
                    }
                    return self.fw_orbit(
                        state,
                        telemetry,
                        center,
                        radius,
                        c.fw_loiter_right,
                        Self::item_alt_rel(&item, state),
                        dt,
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_TO_ALT => {
                    let center = Self::orbit_center_from_item(&item, state);
                    let radius = if item.param3.is_finite() && item.param3 > 0.0 {
                        item.param3 as f64
                    } else {
                        c.fw_loiter_radius_m
                    };
                    let alt = Self::item_alt_rel(&item, state);
                    if (state.altitude_rel_m() - alt).abs() < 1.0 {
                        self.advance_mission(state);
                        continue;
                    }
                    return self.fw_orbit(
                        state,
                        telemetry,
                        center,
                        radius,
                        c.fw_loiter_right,
                        alt,
                        dt,
                    );
                }
                MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                    self.start_rtl(state);
                    return self.fw_rtl_control(state, telemetry, dt);
                }
                MavCmd::MAV_CMD_NAV_LAND => {
                    let xy = if item.has_target
                        && item.target_ned[0].hypot(item.target_ned[1]) < 1.0e5
                    {
                        Some([item.target_ned[0], item.target_ned[1]])
                    } else {
                        None
                    };
                    self.start_land(state, xy);
                    return self.fw_land_control(state, telemetry, dt);
                }
                MavCmd::MAV_CMD_DO_CHANGE_SPEED => {
                    self.apply_change_speed(item.param1 as f64, item.param2 as f64);
                    self.advance_mission(state);
                    continue;
                }
                _ => {
                    let seq = self.mission_seq;
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        &format!("Skipping unsupported mission item at seq {seq}"),
                    );
                    self.advance_mission(state);
                    continue;
                }
            }
        }
        let alt = state.altitude_rel_m().max(10.0);
        self.fw_orbit(
            state,
            telemetry,
            [state.pos_ned[0], state.pos_ned[1]],
            c.fw_loiter_radius_m,
            c.fw_loiter_right,
            alt,
            dt,
        )
    }
}
