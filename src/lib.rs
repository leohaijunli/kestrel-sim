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
pub use kestrel_config::config;
pub mod fdm;
mod hil;
pub mod link;
#[cfg(feature = "render")]
pub mod main_types;
pub mod wing_hil;
pub use kestrel_config::math;
pub mod mavlink_io;
pub use kestrel_config::paths;
pub mod scripting;
pub use kestrel_config::sensor_model;
pub mod sim;

/// Resolve the runtime install root, falling back to `CARGO_MANIFEST_DIR` only
/// when running inside a development source checkout.
pub fn install_root() -> std::path::PathBuf {
    paths::install_root_with_fallback(option_env!("CARGO_MANIFEST_DIR").map(std::path::Path::new))
}

pub fn assets_dir() -> std::path::PathBuf {
    paths::assets_dir(option_env!("CARGO_MANIFEST_DIR").map(std::path::Path::new))
}

pub fn logs_dir() -> std::path::PathBuf {
    paths::logs_dir(option_env!("CARGO_MANIFEST_DIR").map(std::path::Path::new))
}

pub fn cache_dir() -> std::path::PathBuf {
    paths::cache_dir(option_env!("CARGO_MANIFEST_DIR").map(std::path::Path::new))
}

/// Studio owns a pipe to each launched process. EOF requests a normal exit,
/// including when Studio closes unexpectedly. Standalone runs never read stdin.
pub mod studio_control {
    use std::sync::atomic::{AtomicBool, Ordering};
    static STOP: AtomicBool = AtomicBool::new(false);

    pub fn listen() {
        if std::env::var("KESTREL_STUDIO_PIPE").as_deref() == Ok("1") {
            std::thread::spawn(|| {
                let _ = std::io::stdin().read_line(&mut String::new());
                STOP.store(true, Ordering::Relaxed);
            });
        }
    }

    pub fn stopping() -> bool {
        STOP.load(Ordering::Relaxed)
    }
}
