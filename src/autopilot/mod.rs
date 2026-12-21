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
use crate::math::{clamp, quat_normalize, v_add, wrap_pi, GeoHome, Quat, Vec3};
use crate::mavlink_io::{command_ack_message, mission_current_message, statustext_message};

// Split into submodules for maintainability: this file keeps the type
// definitions, the MAVLink message/mission-protocol handling and the
// `update()` dispatcher; the per-airframe control laws live in
// `multirotor` and `fixed_wing`. Both are plain child modules (not a
// separate crate), so their `impl DirectAutopilot { .. }` blocks see this
// struct's private fields the same way code in this file does.
mod demo_mission;
mod fixed_wing;
mod multirotor;
#[allow(dead_code)] // a few PX4 helpers are ported for completeness
mod px4_mc;

// ArduPilot-compatible custom mode codes used in HEARTBEAT.custom_mode and
// MAV_CMD_DO_SET_MODE.param1.
pub const MODE_AUTO: u32 = 3;
pub const MODE_GUIDED: u32 = 4;
pub const MODE_LOITER: u32 = 5;
pub const MODE_RTL: u32 = 6;
pub const MODE_LAND: u32 = 9;
pub const MODE_TAKEOFF: u32 = 13;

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
    /// Optional per-tick scripted speed/throttle override, see
    /// `crate::scripting`. `None` unless `load_script` was called.
    script: Option<crate::scripting::ScriptHook>,
    /// PX4-style multirotor control stack (position/attitude/rate/allocation).
    mc: px4_mc::MulticopterController,
}

impl DirectAutopilot {
    pub fn new(kind: FdmKind, sysid: u8, compid: u8, cfg: AutopilotConfig, home: GeoHome) -> Self {
        let mc = px4_mc::MulticopterController::new(px4_mc::Px4MultirotorParams::from_config(&cfg));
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
            script: None,
            mc,
        }
    }

    /// Compile and attach a Rhai script (see `crate::scripting`) that will
    /// receive a per-tick callback from [`DirectAutopilot::update`] and may
    /// request a speed/throttle override through the same mechanism
    /// `MAV_CMD_DO_CHANGE_SPEED` uses. Replaces any previously loaded script.
    pub fn load_script(&mut self, path: &str) -> Result<(), String> {
        self.script = Some(crate::scripting::ScriptHook::load(path)?);
        Ok(())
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
                clamp(speed, 0.5, self.cfg.mpc_xy_vel_max)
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
            self.mc.on_disarmed(state);
            return ActuatorCommand::zero(self.kind.actuator_channels());
        }
        // Scripted overrides go through the same speed/throttle override
        // mechanism MAV_CMD_DO_CHANGE_SPEED uses, so update_mr/update_fw
        // don't need to know scripting exists.
        if let Some(script) = self.script.as_mut() {
            let ov = script.tick(self.time, state.pos_ned, telemetry.airspeed_mps, self.armed);
            // `apply_change_speed`'s 0.0 sentinel means "leave this field
            // untouched" (negative explicitly clears a prior override, see
            // its MAV_CMD_DO_CHANGE_SPEED use above) - using 0.0 here for an
            // unset override field, not -1.0, so a script that only sets one
            // of the two fields doesn't silently clear the other.
            if ov.speed_mps.is_some() || ov.throttle_pct.is_some() {
                self.apply_change_speed(ov.speed_mps.unwrap_or(0.0), ov.throttle_pct.unwrap_or(0.0));
            }
        }
        match self.kind {
            FdmKind::Multirotor => self.update_mr(state, telemetry, dt),
            FdmKind::FixedWing => self.update_fw(state, telemetry, dt),
        }
    }
}
