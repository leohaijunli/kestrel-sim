//! Optional Rhai scripting hook for the Direct-mode autopilot.
//!
//! A vehicle can set `script_path` in its config to a `.rhai` script file.
//! Each simulation tick, if the script defines a function
//! `on_tick(sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed)` returning a
//! map, [`ScriptHook::tick`] reads two optional keys from that map —
//! `"speed_mps"` and `"throttle_pct"` — and returns them as
//! [`ScriptOverrides`]. The caller (`DirectAutopilot::update`) feeds those
//! into the *existing* `speed_override`/`throttle_override` fields that
//! `MAV_CMD_DO_CHANGE_SPEED` already uses (via `apply_change_speed`), so
//! this hook overrides cruise speed/throttle without the multirotor/
//! fixed-wing control laws needing to know scripting exists at all.
//!
//! Example script (`scripts/climb_then_cruise.rhai`):
//! ```rhai
//! fn on_tick(t, pos_n, pos_e, pos_d, airspeed_mps, armed) {
//!     if t < 30.0 {
//!         #{ throttle_pct: 100.0 }
//!     } else {
//!         #{ speed_mps: 18.0 }
//!     }
//! }
//! ```
//!
//! This is a v1, intentionally narrow hook: two numeric overrides, no access
//! to the full vehicle state or actuator outputs, no way to drive a custom
//! guidance mode. Widening it is a reasonable follow-up once this shape has
//! proven useful, but each addition is new public API that has to stay
//! stable for script authors, so start narrow.
//!
//! NOTE ON VERIFICATION: this module was written against the documented
//! Rhai 1.x API (`Engine::compile_file`, `Engine::call_fn`, `rhai::Map`,
//! `Dynamic::as_float`) but has not been compiled here — double check it
//! against the exact `rhai` version Cargo resolves (see `Cargo.toml`) with
//! `cargo check` before relying on it.

use rhai::{Engine, Scope, AST};

/// Numeric overrides a script can request for one tick. `None` means "don't
/// touch this override" (an existing MAVLink-set value, if any, is left
/// alone).
#[derive(Debug, Default, Clone, Copy)]
pub struct ScriptOverrides {
    pub speed_mps: Option<f64>,
    pub throttle_pct: Option<f64>,
}

/// One compiled script bound to one vehicle. Parsing happens once, in
/// [`ScriptHook::load`]; [`ScriptHook::tick`] only runs the pre-compiled AST,
/// which is the fast path Rhai is designed for.
pub struct ScriptHook {
    engine: Engine,
    ast: AST,
}

impl ScriptHook {
    /// Compile `path`. Returns an error string (never panics) so the caller
    /// can decide whether a bad script should be fatal or just a warning.
    pub fn load(path: &str) -> Result<Self, String> {
        let engine = Engine::new();
        let ast = engine
            .compile_file(path.into())
            .map_err(|e| format!("failed to compile script '{path}': {e}"))?;
        Ok(Self { engine, ast })
    }

    /// Call the script's `on_tick` function, if it defines one. A missing
    /// function, a non-map return value, or a runtime error inside the
    /// script all degrade to "no overrides this tick" rather than stopping
    /// the simulation - a flight sim should not crash the vehicle loop
    /// because one tick's script call failed.
    pub fn tick(
        &mut self,
        sim_time: f64,
        pos_ned: [f64; 3],
        airspeed_mps: f64,
        armed: bool,
    ) -> ScriptOverrides {
        let mut scope = Scope::new();
        let result = self.engine.call_fn::<rhai::Map>(
            &mut scope,
            &self.ast,
            "on_tick",
            (
                sim_time,
                pos_ned[0],
                pos_ned[1],
                pos_ned[2],
                airspeed_mps,
                armed,
            ),
        );
        let Ok(map) = result else {
            return ScriptOverrides::default();
        };
        ScriptOverrides {
            speed_mps: map.get("speed_mps").and_then(|v| v.as_float().ok()),
            throttle_pct: map.get("throttle_pct").and_then(|v| v.as_float().ok()),
        }
    }
}
