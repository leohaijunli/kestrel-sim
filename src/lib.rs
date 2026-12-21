//! KestrelSim library: flight-dynamics simulation core.
//!
//! * [`config`] - JSON scenario/vehicle configuration.
//! * [`fdm`] - flight dynamics backends (persistent JSBSim Python bridge).
//! * [`autopilot`] - built-in Direct-mode autopilot.
//! * [`link`] - per-vehicle UDP + optional HIL TCP MAVLink endpoints.
//! * [`mavlink_io`] - MAVLink message builders/decoders.
//! * [`math`] - vector / quaternion / geodesy helpers.
//! * [`sim`] - fixed-step multi-vehicle simulation loop.
//!
//! The bevy renderer lives in the binary (`src/main.rs` + `src/terrain.rs`).

// Legacy MAVLink message variants (MISSION_REQUEST, MISSION_SET_CURRENT, etc.)
// are marked deprecated by the generated dialect but are still required for wire
// compatibility with existing ground stations.
#![allow(deprecated)]

pub mod autopilot;
pub mod config;
pub mod fdm;
pub mod link;
pub mod main_types;
pub mod math;
pub mod mavlink_io;
pub mod scripting;
pub mod sensor_model;
pub mod sim;
