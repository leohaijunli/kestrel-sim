//! Shared types between the sim, the renderer and the HUD.
//!
//! The simulation thread publishes [`VehicleSnapshot`]s; bevy systems read
//! them through [`SimResource`]. Coordinates are NED (north/east/down), while
//! the bevy world is x=east, y=up, z=south.

use std::sync::{Arc, Mutex};

use bevy::prelude::*;

/// Latest per-vehicle state published by the simulation thread for the
/// renderer. The simulation itself runs on a dedicated thread paced to the
/// wall clock (see `main.rs`): external HIL autopilots compare `HIL_SENSOR`
/// timestamps against real time, so stepping the sim from the render loop
/// (whose frame rate drops under load) can starve the estimator.
#[derive(Clone, Copy)]
pub struct VehicleSnapshot {
    pub pos_ned: [f64; 3],
    pub quat: [f64; 4],
    pub throttle: f64,
    /// Simulation time in seconds (from the sim thread's tick counter).
    pub t_sec: f64,
    /// Local NED velocity, m/s.
    pub vel_ned: [f64; 3],
    /// True when the vehicle rests on the ground.
    pub on_ground: bool,
    /// Per-motor actuator command in `0..=1` (from HIL actuator controls
    /// decoded through the FDM's actuator mapping). Zero means stopped.
    pub motors: [f32; 4],
    /// True when the vehicle is using the built-in autopilot (Direct mode).
    pub has_autopilot: bool,
    /// Arming state from the controller, HIL actuator messages or the replay log.
    pub armed: bool,
    /// Built-in autopilot mode name (`AUTO`, `GUIDED`, ...) or `HIL`.
    pub mode: &'static str,
}

#[derive(Resource)]
pub struct SimResource {
    pub snapshots: Arc<Mutex<Vec<VehicleSnapshot>>>,
}

/// Convert an NED position to the bevy world frame (x=east, y=up, z=south).
pub fn ned_to_world(pos_ned: [f64; 3]) -> Vec3 {
    Vec3::new(pos_ned[1] as f32, -pos_ned[2] as f32, -pos_ned[0] as f32)
}
