//! Pluggable flight dynamics backends (FDM).
//!
//! The simulator keeps one [`FdmBackend`] for all vehicles. The backend steps
//! every vehicle in lockstep with a fixed simulation timestep and exposes a
//! uniform state/telemetry view to the rest of the core. The only backend
//! currently shipped is the persistent JSBSim Python sidecar
//! ([`jsbsim::JsbsimBackend`]).

pub mod jsbsim;

use crate::config::{FdmConfig, SimConfig};
use crate::math::{Quat, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FdmKind {
    Multirotor,
    FixedWing,
}

impl FdmKind {
    /// Number of normalized actuator channels consumed by the FDM:
    /// * multirotor: `[FR, AL, FL, AR]` motor throttles in 0..1
    /// * fixed wing: `[throttle 0..1, aileron -1..1, elevator -1..1, rudder -1..1]`
    pub fn actuator_channels(self) -> usize {
        4
    }

    pub fn is_multirotor(self) -> bool {
        matches!(self, FdmKind::Multirotor)
    }

    pub fn is_fixed_wing(self) -> bool {
        matches!(self, FdmKind::FixedWing)
    }
}

/// Normalized actuator command handed to an FDM.
#[derive(Clone, Debug, Default)]
pub struct ActuatorCommand {
    pub channels: Vec<f64>,
}

impl ActuatorCommand {
    pub fn zero(n: usize) -> Self {
        Self {
            channels: vec![0.0; n],
        }
    }

    pub fn from_channels<const N: usize>(channels: [f64; N]) -> Self {
        Self {
            channels: channels.to_vec(),
        }
    }

    pub fn get(&self, i: usize) -> f64 {
        self.channels.get(i).copied().unwrap_or(0.0)
    }
}

/// Full rigid-body state exposed by every FDM.
#[derive(Clone, Debug)]
pub struct VehicleState {
    /// Local NED position relative to home ground, meters.
    pub pos_ned: Vec3,
    /// Local NED velocity, m/s.
    pub vel_ned: Vec3,
    /// body -> NED quaternion `[w, x, y, z]`.
    pub quat: Quat,
    /// Body angular rate (FRD), rad/s.
    pub omega_body: Vec3,
    /// Inertial acceleration dv/dt in NED (includes gravity), m/s^2.
    pub accel_ned: Vec3,
    /// Specific force as an ideal accelerometer reads it (body FRD, m/s^2).
    /// At rest this is approximately `[0, 0, -9.81]`.
    pub specific_force_body: Vec3,
    /// True while resting on the ground / gear weight-on-wheels.
    pub on_ground: bool,
    /// Geodetic position reported by the FDM.
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_msl_m: f64,
}

impl Default for VehicleState {
    fn default() -> Self {
        Self {
            pos_ned: [0.0; 3],
            vel_ned: [0.0; 3],
            quat: [1.0, 0.0, 0.0, 0.0],
            omega_body: [0.0; 3],
            accel_ned: [0.0; 3],
            specific_force_body: [0.0, 0.0, 0.0],
            on_ground: false,
            lat_deg: 0.0,
            lon_deg: 0.0,
            alt_msl_m: 0.0,
        }
    }
}

impl VehicleState {
    /// Height above the local ground plane (meters, positive up).
    pub fn altitude_rel_m(&self) -> f64 {
        -self.pos_ned[2]
    }

    pub fn ground_speed_mps(&self) -> f64 {
        (self.vel_ned[0] * self.vel_ned[0] + self.vel_ned[1] * self.vel_ned[1]).sqrt()
    }

    /// Body angular rate plus NED velocity, convenience for controllers.
    pub fn climb_rate_mps(&self) -> f64 {
        -self.vel_ned[2]
    }

    pub fn heading_rad(&self) -> f64 {
        crate::math::quat_to_euler(self.quat).2
    }
}

/// Extra quantities derived by an FDM for HUD / telemetry / control.
#[derive(Clone, Debug, Default)]
pub struct FdmTelemetry {
    pub airspeed_mps: f64,
    pub groundspeed_mps: f64,
    /// Normalized throttle 0..1 (mean motor throttle for multirotors).
    pub throttle: f64,
    pub alpha_rad: f64,
    pub beta_rad: f64,
    pub engine_thrust_n: [f64; 4],
    pub engine_rpm: [f64; 4],
    pub abs_pressure_pa: f64,
    pub temperature_k: f64,
    pub gear_wow: bool,
}

/// Batch FDM backend. One call advances every vehicle by the same step.
pub trait FdmBackend: Send {
    fn len(&self) -> usize;
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn kind(&self, i: usize) -> FdmKind;
    fn state(&self, i: usize) -> &VehicleState;
    fn telemetry(&self, i: usize) -> &FdmTelemetry;
    /// Advance all vehicles by `dt` with per-vehicle actuator commands and a
    /// shared NED wind vector (m/s).
    fn step_all(
        &mut self,
        controls: &[ActuatorCommand],
        wind_ned: Vec3,
        dt: f64,
    ) -> Result<(), String>;
    /// Restore the configured initial state for all vehicles.
    fn reset_all(&mut self) -> Result<(), String>;
    /// Release external resources (child process, sockets, ...).
    fn shutdown(&mut self);
}

/// Instantiate the FDM backend selected by configuration.
pub fn create_backend(config: &SimConfig) -> Result<Box<dyn FdmBackend>, String> {
    let mut all_jsbsim = true;
    for vehicle in &config.vehicles {
        match &vehicle.fdm {
            FdmConfig::Jsbsim(_) => {}
        }
        if !matches!(&vehicle.fdm, FdmConfig::Jsbsim(_)) {
            all_jsbsim = false;
        }
    }
    if all_jsbsim {
        Ok(Box::new(jsbsim::JsbsimBackend::new(config)?))
    } else {
        Err("no FDM backend available for the configured vehicle set".into())
    }
}
