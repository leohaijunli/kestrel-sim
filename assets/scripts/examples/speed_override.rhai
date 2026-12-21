// Example Direct-mode scripted override for KestrelSim.
//
// Referenced from a vehicle's `script_path` in config/kestrel_sim.json, e.g.:
//   "script_path": "assets/scripts/examples/speed_override.rhai"
//
// Called once per simulation tick by `crate::scripting::ScriptHook::tick`
// (see `src/scripting.rs`). Must define `on_tick` taking
// (sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed) and returning a map.
// Both `speed_mps` and `throttle_pct` are optional: a key your script never
// sets (or that resolves to a non-finite/invalid value) leaves that
// override untouched for this tick, so you only need to set the one(s) you
// care about. These feed into the same mechanism `MAV_CMD_DO_CHANGE_SPEED`
// uses, so the multirotor/fixed-wing control laws need no awareness that
// scripting exists at all.
//
// This example does two independent things - delete whichever half you
// don't need:
//   1. Ramps the commanded cruise speed down over the first 60s of flight.
//   2. Commands full throttle while armed and below 2m AGL (e.g. during the
//      initial ground roll / climb-out of a takeoff).
fn on_tick(sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed) {
    let overrides = #{};

    if armed {
        // Ramp the commanded cruise speed from 8 m/s down to 3 m/s over the
        // first 60 seconds of flight, then hold at 3 m/s.
        let t = if sim_time < 60.0 { sim_time } else { 60.0 };
        overrides["speed_mps"] = 8.0 - (5.0 * t / 60.0);
    }

    // `pos_d` is the local-NED down coordinate (metres); altitude above the
    // local origin is therefore `-pos_d`.
    let alt_m = -pos_d;
    if armed && alt_m < 2.0 {
        overrides["throttle_pct"] = 100.0;
    }

    overrides
}
