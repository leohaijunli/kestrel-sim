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
    /// Use the PX4 v1.18.0 Gazebo NavSat noise model at 30 Hz.
    pub gz_navsat: bool,
    /// Gate magnetometer and barometer updates to X500 sensor rates.
    pub gz_x500_rates: bool,
    /// Minimum armed motor angular speed divided by the configured maximum.
    pub esc_idle_fraction: f64,
    /// Bound the wait for PX4's actuator reply to each armed sensor frame.
    pub sync_actuators: bool,
    pub bind: String,
}

impl Default for HilTcpConfig {
    fn default() -> Self {
        Self {
            bind: default_hil_tcp_bind(),
            sync_actuators: false,
            gz_navsat: false,
            gz_x500_rates: false,
            esc_idle_fraction: 0.,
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
    #[serde(default)]
    pub camera: CameraConfig,
    #[serde(default)]
    pub director: Director,
    #[serde(default)]
    pub weather: Weather,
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
    pub physics: Option<crate::physics::Physics>,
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
            physics: None,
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
            JsbsimControl::QuadX if self.model == "X500" => 0.24,
            JsbsimControl::QuadX => 0.2,
            JsbsimControl::FixedWing => 1.5,
        })
    }
}

/// Rendering only. JSBSim continues to use the independently selected FDM.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VisualModel {
    #[default]
    Iris,
    Tarot650,
    Ironman650,
    X500,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VehicleConfig {
    #[serde(default)]
    pub visual_model: VisualModel,
    #[serde(default)]
    pub cad_stl: String,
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
    /// Optional Rhai script (`.rhai` file) giving this vehicle's Direct-mode
    /// autopilot per-tick speed/throttle overrides. See `src/scripting.rs`.
    /// Only meaningful when `input_mode = "direct"`; ignored in HIL mode.
    #[serde(default)]
    pub script_path: Option<String>,
    /// Optional built-in demo mission for Direct-mode vehicles.
    /// "sweep" surveys the field. "orchard" and "orchard100" follow the
    /// northern edge at 12 m and 100 m above home respectively.
    /// "box60" circles then flies a rectangular circuit at 60 m.
    /// All arm automatically and return home. Ignored unless
    /// `input_mode = "direct"`.
    #[serde(default)]
    pub demo_mission: Option<String>,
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
    // ---- multirotor (PX4 v1.18.0 parameter names/defaults, lower-case) ----
    // Position control gains (MPC_XY_P, MPC_Z_P, MPC_*_VEL_*_ACC)
    pub mpc_xy_p: f64,
    pub mpc_z_p: f64,
    pub mpc_xy_vel_p_acc: f64,
    pub mpc_z_vel_p_acc: f64,
    pub mpc_xy_vel_i_acc: f64,
    pub mpc_z_vel_i_acc: f64,
    pub mpc_xy_vel_d_acc: f64,
    pub mpc_z_vel_d_acc: f64,
    // Position control limits
    pub mpc_xy_vel_max: f64,
    pub mpc_z_vel_max_up: f64,
    pub mpc_z_vel_max_dn: f64,
    pub mpc_tiltmax_air_deg: f64,
    pub mpc_tiltmax_lnd_deg: f64,
    pub mpc_thr_min: f64,
    pub mpc_thr_max: f64,
    pub mpc_thr_xy_marg: f64,
    pub mpc_acc_decouple: bool,
    /// Hover collective thrust; 0.413 for the stock F450 (PX4 default 0.5).
    pub mpc_thr_hover: f64,
    // Trajectory / takeoff / landing (MPC_XY_CRUISE, MPC_JERK_AUTO, ...)
    pub mpc_xy_cruise: f64,
    pub mpc_z_v_auto_up: f64,
    pub mpc_z_v_auto_dn: f64,
    pub mpc_acc_hor: f64,
    pub mpc_acc_up_max: f64,
    pub mpc_acc_down_max: f64,
    pub mpc_jerk_auto: f64,
    pub mpc_xy_traj_p: f64,
    pub mpc_xy_err_max: f64,
    pub mpc_z_err_max: f64,
    pub mpc_tko_ramp_t: f64,
    pub mpc_tko_speed: f64,
    pub mpc_land_alt1: f64,
    pub mpc_land_alt2: f64,
    pub mpc_land_speed: f64,
    pub com_spoolup_time: f64,
    pub nav_mc_alt_rad: f64,
    /// Waypoint acceptance radius when a mission item gives 0 (NAV_ACC_RAD).
    pub nav_acc_rad: f64,
    // Attitude control (MC_ROLL_P, MC_YAW_WEIGHT, MC_*RATE_MAX, MC_REF_*)
    pub mc_roll_p: f64,
    pub mc_pitch_p: f64,
    pub mc_yaw_p: f64,
    pub mc_yaw_weight: f64,
    pub mc_rollrate_max_deg: f64,
    pub mc_pitchrate_max_deg: f64,
    pub mc_yawrate_max_deg: f64,
    pub mc_ref_w_n: f64,
    pub mc_ref_ff: f64,
    pub mc_ref_ff_max_deg: f64,
    // Rate control (MC_*RATE_P/I/D/K, integrator limits, MC_YAW_TQ_CUTOFF)
    pub mc_rollrate_p: f64,
    pub mc_rollrate_i: f64,
    pub mc_rollrate_d: f64,
    pub mc_rollrate_k: f64,
    pub mc_pitchrate_p: f64,
    pub mc_pitchrate_i: f64,
    pub mc_pitchrate_d: f64,
    pub mc_pitchrate_k: f64,
    pub mc_yawrate_p: f64,
    pub mc_yawrate_i: f64,
    pub mc_yawrate_d: f64,
    pub mc_yawrate_k: f64,
    pub mc_rr_int_lim: f64,
    pub mc_pr_int_lim: f64,
    pub mc_yr_int_lim: f64,
    pub mc_yaw_tq_cutoff: f64,
    // Control allocation (MC_AIRMODE, CA_R*_SLEW as full-range seconds)
    pub mc_airmode: u8,
    pub mc_slew_rate_s: f64,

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
            // PX4 v1.18.0 defaults (MPC_THR_HOVER 0.5 -> 0.413 for F450).
            mpc_xy_p: 0.95,
            mpc_z_p: 1.0,
            mpc_xy_vel_p_acc: 1.8,
            mpc_z_vel_p_acc: 4.0,
            mpc_xy_vel_i_acc: 0.4,
            mpc_z_vel_i_acc: 2.0,
            mpc_xy_vel_d_acc: 0.2,
            mpc_z_vel_d_acc: 0.0,
            mpc_xy_vel_max: 12.0,
            mpc_z_vel_max_up: 3.0,
            mpc_z_vel_max_dn: 1.5,
            mpc_tiltmax_air_deg: 45.0,
            mpc_tiltmax_lnd_deg: 12.0,
            mpc_thr_min: 0.12,
            mpc_thr_max: 1.0,
            mpc_thr_xy_marg: 0.3,
            mpc_acc_decouple: true,
            mpc_thr_hover: 0.413,
            mpc_xy_cruise: 5.0,
            mpc_z_v_auto_up: 3.0,
            mpc_z_v_auto_dn: 1.5,
            mpc_acc_hor: 3.0,
            mpc_acc_up_max: 4.0,
            mpc_acc_down_max: 3.0,
            mpc_jerk_auto: 4.0,
            mpc_xy_traj_p: 0.5,
            mpc_xy_err_max: 2.0,
            mpc_z_err_max: 1.0,
            mpc_tko_ramp_t: 3.0,
            mpc_tko_speed: 1.5,
            mpc_land_alt1: 10.0,
            mpc_land_alt2: 5.0,
            mpc_land_speed: 0.7,
            com_spoolup_time: 1.0,
            nav_mc_alt_rad: 0.8,
            nav_acc_rad: 10.0,
            mc_roll_p: 4.0,
            mc_pitch_p: 4.0,
            mc_yaw_p: 2.8,
            mc_yaw_weight: 0.4,
            mc_rollrate_max_deg: 220.0,
            mc_pitchrate_max_deg: 220.0,
            mc_yawrate_max_deg: 200.0,
            mc_ref_w_n: 50.0,
            mc_ref_ff: 0.0,
            mc_ref_ff_max_deg: 100.0,
            mc_rollrate_p: 0.15,
            mc_rollrate_i: 0.2,
            mc_rollrate_d: 0.003,
            mc_rollrate_k: 1.0,
            mc_pitchrate_p: 0.15,
            mc_pitchrate_i: 0.2,
            mc_pitchrate_d: 0.003,
            mc_pitchrate_k: 1.0,
            mc_yawrate_p: 0.2,
            mc_yawrate_i: 0.1,
            mc_yawrate_d: 0.0,
            mc_yawrate_k: 1.0,
            mc_rr_int_lim: 0.3,
            mc_pr_int_lim: 0.3,
            mc_yr_int_lim: 0.3,
            mc_yaw_tq_cutoff: 2.0,
            mc_airmode: 0,
            mc_slew_rate_s: 0.0,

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
        self.camera.validate()?;
        self.director.validate()?;
        self.weather.validate()?;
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
                if !(0.0..1.0).contains(&hil.esc_idle_fraction)
                    || (hil.esc_idle_fraction > 0.
                        && (!hil.sync_actuators
                            || !matches!(v.jsbsim().control, JsbsimControl::QuadX)))
                {
                    return Err("ESC 怠速比例必须在 [0,1) 内，且只用于同步四旋翼 HIL".into());
                }
                if hil.gz_x500_rates && (self.dt - 0.004).abs() > 1e-10 {
                    return Err("X500 传感器调度需要 4 ms 仿真步长".into());
                }
                if hil.gz_navsat && self.dt > 1. / 30. {
                    return Err("Gazebo GPS 需要至少 30 Hz 仿真频率".into());
                }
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
                    if let Some(p) = &j.physics {
                        if p.model != j.model
                            || crate::physics::Physics::preset(&j.model).is_none()
                            || !matches!(j.control, JsbsimControl::QuadX)
                            || [
                                &j.root_dir,
                                &j.aircraft_path,
                                &j.engine_path,
                                &j.systems_path,
                            ]
                            .iter()
                            .any(|s| s.is_some())
                        {
                            return Err("物理工作台需要匹配的内置 X 型机架和默认模型目录".into());
                        }
                        p.assemble()?;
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
                ("mpc_xy_p", v.autopilot.mpc_xy_p),
                ("mpc_z_p", v.autopilot.mpc_z_p),
                ("mpc_xy_vel_p_acc", v.autopilot.mpc_xy_vel_p_acc),
                ("mpc_z_vel_p_acc", v.autopilot.mpc_z_vel_p_acc),
                ("mpc_xy_vel_max", v.autopilot.mpc_xy_vel_max),
                ("mpc_z_vel_max_up", v.autopilot.mpc_z_vel_max_up),
                ("mpc_z_vel_max_dn", v.autopilot.mpc_z_vel_max_dn),
                ("mpc_tiltmax_air_deg", v.autopilot.mpc_tiltmax_air_deg),
                ("mpc_tiltmax_lnd_deg", v.autopilot.mpc_tiltmax_lnd_deg),
                ("mpc_thr_min", v.autopilot.mpc_thr_min),
                ("mpc_thr_max", v.autopilot.mpc_thr_max),
                ("mpc_thr_hover", v.autopilot.mpc_thr_hover),
                ("mpc_xy_cruise", v.autopilot.mpc_xy_cruise),
                ("mpc_acc_hor", v.autopilot.mpc_acc_hor),
                ("mpc_jerk_auto", v.autopilot.mpc_jerk_auto),
                ("nav_acc_rad", v.autopilot.nav_acc_rad),
                ("mc_roll_p", v.autopilot.mc_roll_p),
                ("mc_pitch_p", v.autopilot.mc_pitch_p),
                ("mc_yaw_p", v.autopilot.mc_yaw_p),
                ("mc_rollrate_p", v.autopilot.mc_rollrate_p),
                ("mc_pitchrate_p", v.autopilot.mc_pitchrate_p),
                ("mc_yawrate_p", v.autopilot.mc_yawrate_p),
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
            if v.input_mode == InputMode::Direct
                && matches!(v.jsbsim().control, JsbsimControl::QuadX)
            {
                let a = &v.autopilot;
                if !(0. <= a.mpc_thr_min
                    && a.mpc_thr_min < a.mpc_thr_hover
                    && a.mpc_thr_hover < a.mpc_thr_max
                    && a.mpc_thr_max <= 1.)
                {
                    return Err(format!(
                        "{} · 需要 0 ≤ MPC_THR_MIN < MPC_THR_HOVER < MPC_THR_MAX ≤ 1",
                        v.name
                    ));
                }
                if !(a.mpc_land_alt1 > a.mpc_land_alt2 && a.mpc_land_alt2 >= 0.) {
                    return Err(format!(
                        "{} · 需要 MPC_LAND_ALT1 > MPC_LAND_ALT2 ≥ 0",
                        v.name
                    ));
                }
                if a.mc_airmode > 2 || !(0. ..=1.).contains(&a.mc_yaw_weight) {
                    return Err(format!(
                        "{} · MC_AIRMODE 限 0–2，MC_YAW_WEIGHT 限 0–1",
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
            if v.autopilot.mpc_xy_vel_max <= 0.0
                || v.autopilot.mpc_z_vel_max_up <= 0.0
                || v.autopilot.mpc_z_vel_max_dn <= 0.0
                || v.autopilot.mpc_xy_cruise <= 0.0
                || v.autopilot.mpc_acc_hor <= 0.0
                || v.autopilot.mpc_jerk_auto <= 0.0
                || v.autopilot.mpc_tiltmax_air_deg <= 0.0
                || v.autopilot.mpc_tiltmax_air_deg >= 90.0
                || v.autopilot.mpc_tiltmax_lnd_deg <= 0.0
                || v.autopilot.mpc_tiltmax_lnd_deg >= 90.0
                || v.autopilot.mpc_thr_hover <= 0.0
                || v.autopilot.mpc_thr_hover >= 1.0
                || v.autopilot.mc_roll_p <= 0.0
                || v.autopilot.mc_pitch_p <= 0.0
                || v.autopilot.mc_rollrate_p <= 0.0
                || v.autopilot.mc_pitchrate_p <= 0.0
                || v.autopilot.nav_acc_rad <= 0.0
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

pub const SHOTS: [&str; 11] = [
    "chase", "front", "side", "high", "top", "orbit", "auto", "follow", "fixed", "locked", "crane",
];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct CameraConfig {
    pub mode: String,
    pub distance_m: f32,
    pub azimuth_deg: f32,
    pub elevation_deg: f32,
    pub north_m: f32,
    pub east_m: f32,
    pub height_m: f32,
    pub heading_deg: f32,
    pub pitch_deg: f32,
    pub fov_deg: f32,
    pub orbit_period_s: f32,
    pub auto_frame: bool,
}
impl Default for CameraConfig {
    fn default() -> Self {
        Self {
            mode: "chase".into(),
            distance_m: 5.,
            azimuth_deg: 30.,
            elevation_deg: 15.,
            north_m: -8.,
            east_m: 0.,
            height_m: 2.,
            heading_deg: 0.,
            pitch_deg: 10.,
            fov_deg: 34.,
            orbit_period_s: 32.,
            auto_frame: false,
        }
    }
}
impl CameraConfig {
    pub fn validate(&self) -> Result<(), String> {
        if !SHOTS.contains(&self.mode.as_str()) {
            return Err("未知摄像机模式".into());
        }
        for (key, v, min, max) in [
            ("距离", self.distance_m, 1.3, 6000.),
            ("方位", self.azimuth_deg, -180., 180.),
            ("俯角", self.elevation_deg, 0., 89.),
            ("北", self.north_m, -6000., 6000.),
            ("东", self.east_m, -6000., 6000.),
            ("高度", self.height_m, 0., 6000.),
            ("朝向", self.heading_deg, 0., 360.),
            ("镜头俯角", self.pitch_deg, -89., 89.),
            ("视场角", self.fov_deg, 5., 120.),
            ("环绕周期", self.orbit_period_s, 2., 600.),
        ] {
            if !(min..=max).contains(&v) {
                return Err(format!("摄像机{key}范围 {min} – {max}"));
            }
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Weather {
    pub temperature_c: f32,
    pub pressure_hpa: f32,
    pub humidity_pct: f32,
    pub gust_mps: f32,
    pub turbulence_mps: f32,
    pub seed: u32,
    pub sun_azimuth_deg: f32,
    pub sun_elevation_deg: f32,
    pub cloud_pct: f32,
    pub visibility_km: f32,
    pub rain_mm_h: f32,
}
impl Default for Weather {
    fn default() -> Self {
        Self {
            temperature_c: 15.,
            pressure_hpa: 1013.25,
            humidity_pct: 0.,
            sun_azimuth_deg: 235.,
            sun_elevation_deg: 32.,
            gust_mps: 0.,
            turbulence_mps: 0.,
            seed: 42,
            cloud_pct: 10.,
            visibility_km: 30.,
            rain_mm_h: 0.,
        }
    }
}
impl Weather {
    pub fn validate(&self) -> Result<(), String> {
        for (name, v, a, b) in [
            ("太阳方位", self.sun_azimuth_deg, 0., 360.),
            ("太阳高度", self.sun_elevation_deg, 1., 90.),
            ("温度", self.temperature_c, -60., 55.),
            ("气压", self.pressure_hpa, 850., 1100.),
            ("湿度", self.humidity_pct, 0., 100.),
            ("阵风", self.gust_mps, 0., 50.),
            ("湍流", self.turbulence_mps, 0., 20.),
            ("云量", self.cloud_pct, 0., 100.),
            ("能见度", self.visibility_km, 0.05, 100.),
            ("降雨", self.rain_mm_h, 0., 150.),
        ] {
            if !(a..=b).contains(&v) {
                return Err(format!("{name}范围 {a} – {b}"));
            }
        }
        Ok(())
    }
}
#[test]
fn flight_settings_ranges() {
    for mode in SHOTS {
        assert!(CameraConfig {
            mode: mode.into(),
            ..Default::default()
        }
        .validate()
        .is_ok());
    }
    assert!(CameraConfig {
        fov_deg: 0.,
        ..Default::default()
    }
    .validate()
    .is_err());
    assert!(Weather {
        visibility_km: f32::NAN,
        ..Default::default()
    }
    .validate()
    .is_err());
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Cut {
    pub time_s: f64,
    pub slot: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Director {
    pub enabled: bool,
    pub names: [String; 4],
    pub cameras: [CameraConfig; 4],
    pub cuts: Vec<Cut>,
}
impl Default for Director {
    fn default() -> Self {
        Self {
            enabled: false,
            names: ["Chase", "Side", "Ground", "Aerial"].map(String::from),
            cameras: ["chase", "side", "fixed", "high"].map(|mode| CameraConfig {
                mode: mode.into(),
                auto_frame: mode == "fixed",
                ..Default::default()
            }),
            cuts: vec![Cut {
                time_s: 0.,
                slot: 0,
            }],
        }
    }
}
impl Director {
    pub fn validate(&self) -> Result<(), String> {
        for (i, cam) in self.cameras.iter().enumerate() {
            if self.names[i].trim().is_empty() || self.names[i].chars().count() > 32 {
                return Err(format!("机位 {} 名称长度应为 1 至 32 字", i + 1));
            }
            cam.validate().map_err(|e| format!("机位 {}  {e}", i + 1))?;
        }
        if self.cuts.len() > 256 || self.cuts.first().is_none_or(|c| c.time_s != 0.) {
            return Err("时间轴须从 0 秒开始，最多 256 个镜头".into());
        }
        let mut last = -1.;
        for cut in &self.cuts {
            if !cut.time_s.is_finite() || cut.time_s <= last || cut.slot >= 4 {
                return Err("切镜时间须严格递增，机位索引为 0 至 3".into());
            }
            last = cut.time_s;
        }
        Ok(())
    }
    pub fn active(&self, t: f64) -> usize {
        self.cuts[self
            .cuts
            .partition_point(|cut| cut.time_s <= t)
            .saturating_sub(1)]
        .slot
    }
}
#[test]
fn director_cuts_are_absolute_and_seekable() {
    let mut d = Director::default();
    d.cuts.push(Cut {
        time_s: 2.5,
        slot: 2,
    });
    assert!(d.validate().is_ok());
    assert_eq!(d.active(99.), 2);
    assert_eq!(d.active(2.499), 0);
    assert_eq!(d.active(2.5), 2);
    d.cuts.push(Cut {
        time_s: 2.5,
        slot: 4,
    });
    assert!(d.validate().is_err());
}

/// Exact initial state shared by native flight and Studio model checks.
pub fn jsbsim_request(config: &SimConfig) -> serde_json::Value {
    use crate::math::{quat_from_euler, quat_rotate};
    use serde_json::json;
    let mut vehicles = Vec::with_capacity(config.vehicles.len());
    for v in &config.vehicles {
        let FdmConfig::Jsbsim(j) = &v.fdm;
        let init = &v.initial;
        let roll_rad = init.roll_deg.to_radians();
        let pitch_rad = init.pitch_deg.to_radians();
        let yaw_rad = init.yaw_deg.to_radians();
        let (lat, lon, alt) = config.home.ned_to_geo(init.pos_ned);
        let q = quat_from_euler(roll_rad, pitch_rad, yaw_rad);
        let vel = init
            .vel_ned
            .unwrap_or_else(|| quat_rotate(q, [init.airspeed_mps, 0.0, 0.0]));
        let control = match j.control {
            JsbsimControl::QuadX => "quad_x",
            JsbsimControl::FixedWing => "fixed_wing",
        };
        vehicles.push(json!({
            "model": j.model,
            "control": control,
            "root_dir": j.root_dir,
            "aircraft_path": j.aircraft_path,
            "engine_path": j.engine_path,
            "systems_path": j.systems_path,
            "start_engines": j.start_engines,
            "init_properties": j.init_properties,
            "physics": j.physics.as_ref().and_then(|p|p.assemble().ok().map(|a|json!({"body":a,"motors":p.resolved_motors().ok(),"power":p.power}))),
            "weather": config.weather,
            "lat_deg": lat,
            "lon_deg": lon,
            "alt_msl_m": alt,
            "terrain_elev_m": config.home.alt_msl,
            "clearance_m": j.resolved_ground_clearance_m(),
            "roll_rad": roll_rad,
            "pitch_rad": pitch_rad,
            "yaw_rad": yaw_rad,
            "vn": vel[0],
            "ve": vel[1],
            "vd": vel[2],
        }));
    }
    json!({
        "dt": config.dt,
        "vehicles": vehicles,
    })
}

/// Resolve a quad snapshot for offline ULog analysis without running the simulator.
/// Reuse exactly the same assembled mass, inertia, motor kit and battery as flight.
pub fn quad_replay_model(config: &SimConfig, index: usize) -> Result<serde_json::Value, String> {
    let v = config.vehicles.get(index).ok_or("未找到指定飞行器")?;
    let j = v.jsbsim();
    if !matches!(j.control, JsbsimControl::QuadX)
        || crate::physics::Physics::preset(&j.model).is_none()
        || [&j.root_dir, &j.aircraft_path, &j.engine_path, &j.systems_path]
            .iter()
            .any(|v| v.is_some())
    {
        return Err("开环回放支持内置四旋翼，请选择 X500 预设或切换机架".into());
    }
    if j.model == "F450" && j.physics.is_none() {
        return Err("F450 请先在物理参数工作台启用项目物理参数，或使用 X500 预设".into());
    }
    if !j.init_properties.is_empty() {
        return Err("回放需要标准 JSBSim 大气和外力，请清空该机型的初始化属性覆盖".into());
    }
    let mut request = jsbsim_request(config);
    let physics = request["vehicles"][index]["physics"].take();
    if j.physics.is_some() && physics.is_null() {
        return Err("未能装配回放物理参数".into());
    }
    Ok(serde_json::json!({
        "model": j.model, "physics": physics, "dt": config.dt,
        "weather": config.weather, "wind_ned_mps": config.wind_ned_mps,
        "esc_idle_fraction": v.hil_tcp.as_ref().map_or(0., |h| h.esc_idle_fraction),
        "project_home": config.home,
    }))
}

#[test]
fn offline_quad_uses_flight_assembly() {
    let cfg = SimConfig::from_json(include_str!("../../../config/ironman650_payload.json")).unwrap();
    let model = quad_replay_model(&cfg, 0).unwrap();
    assert_eq!(model["physics"], jsbsim_request(&cfg)["vehicles"][0]["physics"]);
    assert_eq!(model["physics"]["body"]["mass"], 3.1);
    assert!(quad_replay_model(&cfg, 1).is_err());
    let wing = SimConfig::from_json(include_str!("../../../config/powered.json")).unwrap();
    assert!(quad_replay_model(&wing, 0).is_err());
}

#[test]
fn x500_px4_118_scenario_validates() {
    let config = SimConfig::from_json(include_str!("../../../config/x500_px4_gps.json")).unwrap();
    let hil = config.vehicles[0].hil_tcp.as_ref().unwrap();
    assert!(hil.gz_navsat && hil.gz_x500_rates && hil.sync_actuators);
    assert_eq!(hil.esc_idle_fraction, 0.15);
}
