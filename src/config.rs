//! JSON configuration for the simulator (home location, wind, vehicles, JSBSim FDMs).

use std::collections::{BTreeMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::fdm::{ActuatorCommand, FdmKind};
use crate::math::{GeoHome, Vec3};
use crate::sensor_model::SensorModelConfig;

fn default_dt() -> f64 {
    0.004
}

fn default_compid() -> u8 {
    1
}

fn default_hil_failsafe_timeout_s() -> f64 {
    2.0
}

fn default_hil_tcp_bind() -> String {
    "127.0.0.1:4560".to_string()
}

/// Optional HIL MAVLink TCP server endpoint for a vehicle.
///
/// External flight controllers / HIL bridges connect as a TCP client to this
/// address (default port 4560). The simulator sends `HIL_SENSOR`, `HIL_GPS`
/// and `HIL_STATE_QUATERNION` on this link and receives
/// `HIL_ACTUATOR_CONTROLS` (or `SET_ACTUATOR_CONTROL_TARGET`) back. A ground
/// control station should connect to the autopilot's own GCS link instead.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct HilTcpConfig {
    pub bind: String,
}

impl Default for HilTcpConfig {
    fn default() -> Self {
        Self {
            bind: default_hil_tcp_bind(),
        }
    }
}

/// Top-level simulator configuration (`config/kestrel_sim.json`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SimConfig {
    /// Fixed simulation timestep in seconds. 0.004 s = 250 Hz.
    #[serde(default = "default_dt")]
    pub dt: f64,
    /// Home position: local NED origin and geodetic anchor.
    #[serde(default)]
    pub home: GeoHome,
    /// Constant wind vector in NED (m/s). Zero = calm air.
    #[serde(default)]
    pub wind_ned_mps: Vec3,
    /// Optional CSV log path (absolute or relative to the crate manifest dir).
    #[serde(default)]
    pub log_csv: Option<String>,
    /// Optional UDP target for JSON state snapshots (e.g. "127.0.0.1:14600"),
    /// consumed by external visual frontends.
    #[serde(default)]
    pub snapshot_udp: Option<String>,
    /// 1..=16 vehicles. Each gets its own UDP endpoint and MAVLink sysid.
    pub vehicles: Vec<VehicleConfig>,
}

/// Where a vehicle's actuator commands come from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InputMode {
    /// Hardware-in-the-loop: raw `HIL_ACTUATOR_CONTROLS` (or
    /// `SET_ACTUATOR_CONTROL_TARGET`) from an external flight controller.
    #[default]
    Hil,
    /// Built-in autopilot accepts missions, attitude targets and
    /// position/velocity targets over MAVLink.
    Direct,
}

/// Scaling convention applied to `HIL_ACTUATOR_CONTROLS.controls[]` /
/// `SET_ACTUATOR_CONTROL_TARGET.controls[]` before they reach the FDM.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HilEncoding {
    /// All channels 0..1. For fixed wing control surfaces 0.5 is neutral.
    Unit,
    /// Throttle/motor channels 0..1, fixed-wing control surfaces -1..1.
    Signed,
    /// Everything -1..1; throttle/motors are centered: throttle = (c + 1) / 2.
    Centered,
}

impl HilEncoding {
    pub fn decode(
        self,
        kind: FdmKind,
        raw: &[f32],
        channel_map: Option<&[usize]>,
    ) -> ActuatorCommand {
        let mut channels = vec![0.0; kind.actuator_channels()];
        for (fdm_idx, out) in channels.iter_mut().enumerate() {
            let raw_idx = channel_map
                .and_then(|m| m.get(fdm_idx).copied())
                .unwrap_or(fdm_idx);
            let c = raw.get(raw_idx).copied().unwrap_or(0.0) as f64;
            let c = if c.is_finite() { c } else { 0.0 };
            *out = match (kind, self, fdm_idx) {
                // Multirotor: every channel is a motor throttle 0..1.
                (FdmKind::Multirotor, HilEncoding::Unit, _) => c.clamp(0.0, 1.0),
                (FdmKind::Multirotor, HilEncoding::Signed, _) => c.clamp(0.0, 1.0),
                (FdmKind::Multirotor, HilEncoding::Centered, _) => {
                    ((c.clamp(-1.0, 1.0) + 1.0) * 0.5).clamp(0.0, 1.0)
                }
                // Fixed wing: channel 0 is throttle 0..1; 1..3 are surfaces -1..1.
                (FdmKind::FixedWing, HilEncoding::Unit, 0) => c.clamp(0.0, 1.0),
                (FdmKind::FixedWing, HilEncoding::Unit, _) => {
                    ((c.clamp(0.0, 1.0) - 0.5) * 2.0).clamp(-1.0, 1.0)
                }
                (FdmKind::FixedWing, HilEncoding::Signed, 0) => c.clamp(0.0, 1.0),
                (FdmKind::FixedWing, HilEncoding::Signed, _) => c.clamp(-1.0, 1.0),
                (FdmKind::FixedWing, HilEncoding::Centered, 0) => {
                    ((c.clamp(-1.0, 1.0) + 1.0) * 0.5).clamp(0.0, 1.0)
                }
                (FdmKind::FixedWing, HilEncoding::Centered, _) => c.clamp(-1.0, 1.0),
            };
        }
        ActuatorCommand { channels }
    }
}

/// Initial condition for a vehicle (local NED relative to `home`).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct InitialState {
    /// Initial position [north, east, down] in meters relative to home ground.
    pub pos_ned: Vec3,
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub yaw_deg: f64,
    /// If `vel_ned` is not set, initial velocity is `airspeed_mps` along the
    /// body x axis, rotated into NED by the initial attitude.
    pub airspeed_mps: f64,
    pub vel_ned: Option<Vec3>,
}

impl Default for InitialState {
    fn default() -> Self {
        Self {
            pos_ned: [0.0, 0.0, 0.0],
            roll_deg: 0.0,
            pitch_deg: 0.0,
            yaw_deg: 0.0,
            airspeed_mps: 0.0,
            vel_ned: None,
        }
    }
}

/// FDM selection, tagged by `"type"` in JSON.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum FdmConfig {
    Jsbsim(JsbsimConfig),
}

impl FdmConfig {
    pub fn kind(&self) -> FdmKind {
        match self {
            FdmConfig::Jsbsim(c) => c.kind(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JsbsimControl {
    QuadX,
    FixedWing,
}

/// JSBSim model configuration. Each vehicle gets its own `FGFDMExec` instance
/// inside the persistent Python bridge.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct JsbsimConfig {
    /// JSBSim aircraft directory name, e.g. `F450`, `c172p`, `f16`, `pa28`.
    pub model: String,
    /// Actuator/JSBSim mapping kind.
    pub control: JsbsimControl,
    /// Optional JSBSim root directory.
    pub root_dir: Option<String>,
    pub aircraft_path: Option<String>,
    pub engine_path: Option<String>,
    pub systems_path: Option<String>,
    /// Start piston/jet engines after initialisation (fixed wing models).
    pub start_engines: bool,
    /// Extra JSBSim properties set after initialisation, e.g.
    /// `{"fcs/throttle-cmd-norm": 0.0}`.
    pub init_properties: BTreeMap<String, f64>,
    /// Minimum height above the local ground for the initial state, meters.
    /// Defaults to 0.2 m for quad X and 1.5 m for fixed wing.
    pub ground_clearance_m: Option<f64>,
}

impl Default for JsbsimConfig {
    fn default() -> Self {
        Self {
            model: "F450".into(),
            control: JsbsimControl::QuadX,
            root_dir: None,
            aircraft_path: None,
            engine_path: None,
            systems_path: None,
            start_engines: true,
            init_properties: BTreeMap::new(),
            ground_clearance_m: None,
        }
    }
}

impl JsbsimConfig {
    pub fn kind(&self) -> FdmKind {
        match self.control {
            JsbsimControl::QuadX => FdmKind::Multirotor,
            JsbsimControl::FixedWing => FdmKind::FixedWing,
        }
    }

    pub fn resolved_ground_clearance_m(&self) -> f64 {
        self.ground_clearance_m.unwrap_or(match self.control {
            JsbsimControl::QuadX => 0.2,
            JsbsimControl::FixedWing => 1.5,
        })
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VehicleConfig {
    pub name: String,
    /// MAVLink system id of the simulated vehicle (autopilot component = `compid`).
    pub sysid: u8,
    #[serde(default = "default_compid")]
    pub compid: u8,
    /// UDP endpoint the simulator binds for this vehicle, e.g. "0.0.0.0:14560".
    pub udp_bind: String,
    #[serde(default)]
    pub input_mode: InputMode,
    /// HIL actuator encoding. Defaults to `unit` for multirotors and `signed`
    /// for fixed wing.
    #[serde(default)]
    pub hil_encoding: Option<HilEncoding>,
    /// Optional mapping from FDM channel index -> index in the incoming
    /// actuator controls array, e.g. [4, 5, 6, 7].
    #[serde(default)]
    pub hil_channels: Option<Vec<usize>>,
    /// In HIL mode, zero the actuators if no actuator command was received for
    /// this many seconds. Zero disables the timeout check.
    #[serde(default = "default_hil_failsafe_timeout_s")]
    pub hil_failsafe_timeout_s: f64,
    /// Optional HIL MAVLink TCP server endpoint for this vehicle.
    /// When set, HIL sensor messages are sent only on this TCP connection and
    /// incoming `HIL_ACTUATOR_CONTROLS` drive the FDM. Only valid with
    /// `input_mode = "hil"`.
    #[serde(default)]
    pub hil_tcp: Option<HilTcpConfig>,
    #[serde(default)]
    pub initial: InitialState,
    /// Optional per-vehicle autopilot tuning overrides (direct mode).
    #[serde(default)]
    pub autopilot: AutopilotConfig,
    /// Optional high-fidelity sensor model (IMU/baro/mag/GPS errors). When
    /// absent, the legacy white-noise HIL stream is used.
    #[serde(default)]
    pub sensors: SensorModelConfig,
    pub fdm: FdmConfig,
}

impl VehicleConfig {
    pub fn resolved_hil_encoding(&self) -> HilEncoding {
        self.hil_encoding.unwrap_or(match self.fdm.kind() {
            FdmKind::Multirotor => HilEncoding::Unit,
            FdmKind::FixedWing => HilEncoding::Signed,
        })
    }

    pub fn jsbsim(&self) -> &JsbsimConfig {
        match &self.fdm {
            FdmConfig::Jsbsim(c) => c,
        }
    }
}

/// Built-in autopilot tuning (direct mode). Defaults are tuned for the stock
/// JSBSim F450 and c172p models; override per vehicle as needed.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct AutopilotConfig {
    // ---- multirotor cascade ----
    pub mr_kp_pos_h: f64,
    pub mr_kp_pos_z: f64,
    pub mr_kp_vel_h: f64,
    pub mr_kp_vz: f64,
    pub mr_ki_vz: f64,
    pub mr_max_horiz_speed: f64,
    pub mr_max_vert_speed: f64,
    pub mr_max_horiz_accel: f64,
    pub mr_max_vert_accel_up: f64,
    pub mr_max_vert_accel_down: f64,
    pub mr_k_att: f64,
    pub mr_k_att_yaw: f64,
    pub mr_k_rate: f64,
    pub mr_k_rate_yaw: f64,
    /// Motor throttle command at T/W = 1 for the stock F450.
    pub mr_hover_throttle: f64,
    /// Increment of motor throttle per unit of T/W.
    pub mr_throttle_per_tw: f64,
    /// Waypoint acceptance radius used when a mission item gives 0, meters.
    pub mr_wp_accept_radius: f64,

    // ---- fixed wing guidance / control ----
    pub fw_cruise_airspeed_mps: f64,
    pub fw_cruise_throttle: f64,
    pub fw_k_airspeed: f64,
    pub fw_k_heading: f64,
    pub fw_max_bank_rad: f64,
    pub fw_k_alt: f64,
    pub fw_k_alt_i: f64,
    pub fw_k_vz: f64,
    pub fw_k_climb_throttle: f64,
    pub fw_max_climb_rate_mps: f64,
    pub fw_pitch_trim_rad: f64,
    pub fw_max_pitch_rad: f64,
    pub fw_k_roll_att: f64,
    pub fw_k_roll_rate: f64,
    pub fw_k_pitch_att: f64,
    pub fw_k_pitch_rate: f64,
    /// Rudder/yaw-rate gain used for coordinated turns and direct attitude.
    pub fw_k_yaw_rate: f64,
    pub fw_loiter_radius_m: f64,
    pub fw_loiter_right: bool,
    pub fw_wp_accept_radius: f64,
    pub fw_min_airspeed: f64,
}

impl Default for AutopilotConfig {
    fn default() -> Self {
        Self {
            mr_kp_pos_h: 1.2,
            mr_kp_pos_z: 1.6,
            mr_kp_vel_h: 2.5,
            mr_kp_vz: 3.0,
            mr_ki_vz: 0.4,
            mr_max_horiz_speed: 6.0,
            mr_max_vert_speed: 3.0,
            mr_max_horiz_accel: 6.0,
            mr_max_vert_accel_up: 5.0,
            mr_max_vert_accel_down: 4.0,
            mr_k_att: 6.5,
            mr_k_att_yaw: 3.0,
            mr_k_rate: 20.0,
            mr_k_rate_yaw: 10.0,
            mr_hover_throttle: 0.413,
            mr_throttle_per_tw: 1.0 / 3.8,
            mr_wp_accept_radius: 2.5,

            fw_cruise_airspeed_mps: 30.0,
            fw_cruise_throttle: 0.55,
            fw_k_airspeed: 0.05,
            fw_k_heading: 1.2,
            fw_max_bank_rad: 28.0_f64.to_radians(),
            fw_k_alt: 0.2,
            fw_k_alt_i: 0.008,
            fw_k_vz: 0.12,
            fw_k_climb_throttle: 0.08,
            fw_max_climb_rate_mps: 3.5,
            fw_pitch_trim_rad: 0.05,
            fw_max_pitch_rad: 16.0_f64.to_radians(),
            fw_k_roll_att: 3.0,
            fw_k_roll_rate: 1.5,
            fw_k_pitch_att: 3.0,
            fw_k_pitch_rate: 1.5,
            fw_k_yaw_rate: 2.5,
            fw_loiter_radius_m: 200.0,
            fw_loiter_right: true,
            fw_wp_accept_radius: 45.0,
            fw_min_airspeed: 16.0,
        }
    }
}

impl SimConfig {
    pub fn from_file(path: &std::path::Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("failed to read config {}: {e}", path.display()))?;
        Self::from_json(&text)
    }

    pub fn from_json(text: &str) -> Result<Self, String> {
        // Tolerate a UTF-8 BOM (Windows PowerShell 5 `Set-Content -Encoding UTF8`).
        let text = text.strip_prefix('\u{feff}').unwrap_or(text);
        let cfg: SimConfig =
            serde_json::from_str(text).map_err(|e| format!("invalid config JSON: {e}"))?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(0.0005..=0.05).contains(&self.dt) || !self.dt.is_finite() {
            return Err(format!("dt={} is out of range (0.0005..0.05 s)", self.dt));
        }
        if self.vehicles.is_empty() || self.vehicles.len() > 16 {
            return Err(format!(
                "vehicles count {} is out of range (1..=16)",
                self.vehicles.len()
            ));
        }
        if !self.home.lat_deg.is_finite()
            || self.home.lat_deg.abs() > 90.0
            || !self.home.lon_deg.is_finite()
            || self.home.lon_deg.abs() > 180.0
            || !self.home.alt_msl.is_finite()
        {
            return Err("home latitude/longitude/altitude out of range".into());
        }
        if self.wind_ned_mps.iter().any(|v| !v.is_finite()) {
            return Err("wind_ned_mps must be finite".into());
        }
        if let Some(addr) = &self.snapshot_udp {
            if addr.parse::<std::net::SocketAddr>().is_err() {
                return Err(format!(
                    "snapshot_udp '{addr}' must be an IP:port literal (e.g. 127.0.0.1:14600)"
                ));
            }
        }
        let mut names = HashSet::new();
        let mut sysids = HashSet::new();
        let mut binds = HashSet::new();
        let mut hil_binds = HashSet::new();
        for v in &self.vehicles {
            if v.name.trim().is_empty() {
                return Err("vehicle name must not be empty".into());
            }
            if !names.insert(v.name.clone()) {
                return Err(format!("duplicate vehicle name '{}'", v.name));
            }
            if v.sysid == 0 || v.sysid == 255 {
                return Err(format!(
                    "vehicle '{}': sysid must be in 1..=254 (got {})",
                    v.name, v.sysid
                ));
            }
            if v.compid == 0 {
                return Err(format!("vehicle '{}': compid must be non-zero", v.name));
            }
            if !sysids.insert(v.sysid) {
                return Err(format!("duplicate sysid {} on '{}'", v.sysid, v.name));
            }
            let addr: std::net::SocketAddr = v.udp_bind.parse().map_err(|_| {
                format!(
                    "vehicle '{}': udp_bind '{}' must be an IP:port literal",
                    v.name, v.udp_bind
                )
            })?;
            // Port 0 means "any free port" and is allowed (useful for tests).
            if addr.port() != 0 && !binds.insert(addr) {
                return Err(format!("duplicate udp_bind {} on '{}'", addr, v.name));
            }
            if !v.hil_failsafe_timeout_s.is_finite() || v.hil_failsafe_timeout_s < 0.0 {
                return Err(format!(
                    "vehicle '{}': hil_failsafe_timeout_s must be >= 0",
                    v.name
                ));
            }
            if let Some(hil) = &v.hil_tcp {
                if v.input_mode != InputMode::Hil {
                    return Err(format!(
                        "vehicle '{}': hil_tcp requires input_mode = \"hil\"",
                        v.name
                    ));
                }
                let addr: std::net::SocketAddr = hil.bind.parse().map_err(|_| {
                    format!(
                        "vehicle '{}': hil_tcp.bind '{}' must be an IP:port literal",
                        v.name, hil.bind
                    )
                })?;
                if addr.port() != 0 && !hil_binds.insert(addr) {
                    return Err(format!("duplicate HIL TCP bind {} on '{}'", addr, v.name));
                }
            }
            if v.initial.pos_ned.iter().any(|x| !x.is_finite())
                || !v.initial.roll_deg.is_finite()
                || !v.initial.pitch_deg.is_finite()
                || !v.initial.yaw_deg.is_finite()
                || !v.initial.airspeed_mps.is_finite()
                || v.initial
                    .vel_ned
                    .map(|vel| vel.iter().any(|x| !x.is_finite()))
                    .unwrap_or(false)
            {
                return Err(format!("vehicle '{}': invalid initial state", v.name));
            }
            let needed = v.fdm.kind().actuator_channels();
            if let Some(ch) = &v.hil_channels {
                if ch.len() < needed {
                    return Err(format!(
                        "vehicle '{}': hil_channels needs at least {} entries",
                        v.name, needed
                    ));
                }
                if ch.iter().any(|&i| i >= 16) {
                    return Err(format!(
                        "vehicle '{}': hil_channels indices must be < 16",
                        v.name
                    ));
                }
            }
            match &v.fdm {
                FdmConfig::Jsbsim(j) => {
                    if j.model.trim().is_empty() {
                        return Err(format!(
                            "vehicle '{}': jsbsim model must not be empty",
                            v.name
                        ));
                    }
                    if let Some(gc) = j.ground_clearance_m {
                        if !gc.is_finite() || gc <= 0.0 {
                            return Err(format!(
                                "vehicle '{}': ground_clearance_m must be > 0",
                                v.name
                            ));
                        }
                    }
                    if j.init_properties.values().any(|x| !x.is_finite()) {
                        return Err(format!(
                            "vehicle '{}': init_properties values must be finite",
                            v.name
                        ));
                    }
                }
            }
            for (name, val) in [
                ("mr_kp_pos_h", v.autopilot.mr_kp_pos_h),
                ("mr_kp_pos_z", v.autopilot.mr_kp_pos_z),
                ("mr_kp_vel_h", v.autopilot.mr_kp_vel_h),
                ("mr_kp_vz", v.autopilot.mr_kp_vz),
                ("mr_ki_vz", v.autopilot.mr_ki_vz),
                ("mr_max_horiz_speed", v.autopilot.mr_max_horiz_speed),
                ("mr_max_vert_speed", v.autopilot.mr_max_vert_speed),
                ("mr_max_horiz_accel", v.autopilot.mr_max_horiz_accel),
                ("mr_k_att", v.autopilot.mr_k_att),
                ("mr_k_rate", v.autopilot.mr_k_rate),
                ("fw_cruise_airspeed_mps", v.autopilot.fw_cruise_airspeed_mps),
                ("fw_cruise_throttle", v.autopilot.fw_cruise_throttle),
                ("fw_k_airspeed", v.autopilot.fw_k_airspeed),
                ("fw_k_heading", v.autopilot.fw_k_heading),
                ("fw_k_alt", v.autopilot.fw_k_alt),
                ("fw_k_alt_i", v.autopilot.fw_k_alt_i),
                ("fw_k_vz", v.autopilot.fw_k_vz),
                ("fw_k_climb_throttle", v.autopilot.fw_k_climb_throttle),
                ("fw_pitch_trim_rad", v.autopilot.fw_pitch_trim_rad),
                ("fw_max_pitch_rad", v.autopilot.fw_max_pitch_rad),
                ("fw_max_bank_rad", v.autopilot.fw_max_bank_rad),
                ("fw_max_climb_rate_mps", v.autopilot.fw_max_climb_rate_mps),
                ("fw_loiter_radius_m", v.autopilot.fw_loiter_radius_m),
                ("fw_min_airspeed", v.autopilot.fw_min_airspeed),
            ] {
                if !val.is_finite() {
                    return Err(format!(
                        "vehicle '{}': autopilot.{name} must be finite",
                        v.name
                    ));
                }
            }
            if v.autopilot.fw_cruise_airspeed_mps <= v.autopilot.fw_min_airspeed
                || v.autopilot.fw_min_airspeed <= 0.0
            {
                return Err(format!(
                    "vehicle '{}': fw_cruise_airspeed_mps must exceed fw_min_airspeed > 0",
                    v.name
                ));
            }
            if v.autopilot.fw_loiter_radius_m <= 0.0 {
                return Err(format!(
                    "vehicle '{}': fw_loiter_radius_m must be > 0",
                    v.name
                ));
            }
            if v.autopilot.mr_max_horiz_speed <= 0.0
                || v.autopilot.mr_max_vert_speed <= 0.0
                || v.autopilot.mr_max_horiz_accel <= 0.0
                || v.autopilot.mr_k_att <= 0.0
                || v.autopilot.mr_k_rate <= 0.0
            {
                return Err(format!(
                    "vehicle '{}': multirotor autopilot limits/gains must be > 0",
                    v.name
                ));
            }
            if v.autopilot.fw_max_bank_rad <= 0.0
                || v.autopilot.fw_max_bank_rad >= std::f64::consts::FRAC_PI_2
                || v.autopilot.fw_max_pitch_rad <= 0.0
                || v.autopilot.fw_max_pitch_rad >= std::f64::consts::FRAC_PI_2
                || v.autopilot.fw_loiter_radius_m <= 0.0
            {
                return Err(format!(
                    "vehicle '{}': fixed-wing autopilot limits are invalid",
                    v.name
                ));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_minimal_jsbsim_config() {
        let json = r#"{
            "vehicles": [{
                "name": "q1", "sysid": 1, "udp_bind": "127.0.0.1:0",
                "input_mode": "direct",
                "fdm": {"type": "jsbsim", "model": "F450", "control": "quad_x"}
            }]
        }"#;
        let cfg = SimConfig::from_json(json).unwrap();
        assert_eq!(cfg.dt, 0.004);
        assert_eq!(cfg.vehicles.len(), 1);
        assert_eq!(cfg.vehicles[0].fdm.kind(), FdmKind::Multirotor);
        assert_eq!(cfg.vehicles[0].resolved_hil_encoding(), HilEncoding::Unit);
        assert!(cfg.vehicles[0].autopilot.fw_cruise_airspeed_mps > 0.0);
    }

    #[test]
    fn rejects_duplicate_sysid_and_bad_dt() {
        let json = r#"{
            "dt": 0.5,
            "vehicles": [{
                "name": "q1", "sysid": 1, "udp_bind": "127.0.0.1:0",
                "fdm": {"type": "jsbsim", "model": "F450", "control": "quad_x"}
            }]
        }"#;
        assert!(SimConfig::from_json(json).unwrap_err().contains("dt="));

        let json = r#"{
            "vehicles": [
                {"name": "a", "sysid": 2, "udp_bind": "127.0.0.1:0",
                 "fdm": {"type": "jsbsim", "model": "F450", "control": "quad_x"}},
                {"name": "b", "sysid": 2, "udp_bind": "127.0.0.1:0",
                 "fdm": {"type": "jsbsim", "model": "F450", "control": "quad_x"}}
            ]
        }"#;
        assert!(SimConfig::from_json(json)
            .unwrap_err()
            .contains("duplicate sysid"));
    }

    #[test]
    fn hil_encoding_decode() {
        let raw = [0.5_f32, 0.25, 1.0, 0.0, 0.1, 0.2, 0.3, 0.4];
        let assert_close = |a: &[f64], b: &[f64]| {
            assert_eq!(a.len(), b.len());
            for (x, y) in a.iter().zip(b) {
                assert!((x - y).abs() < 1e-6, "{a:?} vs {b:?}");
            }
        };
        let q = HilEncoding::Unit.decode(FdmKind::Multirotor, &raw, None);
        assert_close(&q.channels, &[0.5, 0.25, 1.0, 0.0]);

        let q = HilEncoding::Centered.decode(FdmKind::Multirotor, &[-1.0, 0.0, 1.0, 0.2], None);
        assert_eq!(q.channels.len(), 4);
        assert!((q.channels[0] - 0.0).abs() < 1e-12);
        assert!((q.channels[1] - 0.5).abs() < 1e-12);
        assert!((q.channels[2] - 1.0).abs() < 1e-12);
        assert!((q.channels[3] - 0.6).abs() < 1e-6);

        let fw = HilEncoding::Signed.decode(FdmKind::FixedWing, &raw, None);
        assert_eq!(fw.channels, vec![0.5, 0.25, 1.0, 0.0]);

        let fw = HilEncoding::Unit.decode(FdmKind::FixedWing, &[0.5, 0.5, 0.0, 1.0], None);
        assert_eq!(fw.channels, vec![0.5, 0.0, -1.0, 1.0]);

        let mapped = HilEncoding::Unit.decode(FdmKind::Multirotor, &raw, Some(&[4, 5, 6, 7]));
        assert_close(&mapped.channels, &[0.1, 0.2, 0.3, 0.4]);
    }

    #[test]
    fn config_validation_ranges() {
        let base = r#"{
            "vehicles": [{
                "name": "q1", "sysid": 1, "udp_bind": "127.0.0.1:0",
                "fdm": {"type": "jsbsim", "model": "F450", "control": "quad_x"}
            }]
        }"#;
        assert!(SimConfig::from_json(base).is_ok());

        let bad = base.replace("127.0.0.1:0", "not-an-addr");
        assert!(SimConfig::from_json(&bad).is_err());

        let bad = base.replace("\"F450\"", "\"\"");
        assert!(SimConfig::from_json(&bad).is_err());

        let bad = base.replace("\"fdm\"", "\"hil_channels\": [0, 1], \"fdm\"");
        assert!(SimConfig::from_json(&bad).is_err());
    }
}
