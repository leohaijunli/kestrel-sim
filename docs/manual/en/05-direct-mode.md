# 05 · Direct mode: built-in autopilot, demo mission and script overrides

*(中文版：[../05-direct-mode.md](../05-direct-mode.md))*

With `input_mode = "direct"`, the autopilot built into the simulator process
(`src/autopilot/`) receives ground-station commands over MAVLink and outputs
actuator commands - no external autopilot firmware required. The multirotor
control stack is a Rust port of PX4 v1.18.0 (`src/autopilot/px4_mc.rs`).

## Supported flight modes and commands

| Mode (`HEARTBEAT.custom_mode`) | How it is triggered |
| --- | --- |
| AUTO (3) | `MAV_CMD_MISSION_START` after uploading a mission, or `MAV_CMD_DO_SET_MODE` |
| GUIDED (4) | `SET_POSITION_TARGET_*` / `SET_ATTITUDE_TARGET` / `MAV_CMD_DO_REPOSITION` |
| LOITER (5) | `MAV_CMD_DO_SET_MODE`; entered automatically when a mission ends |
| RTL (6) | `MAV_CMD_NAV_RETURN_TO_LAUNCH` or a mission item |
| LAND (9) | `MAV_CMD_NAV_LAND` or a mission item |
| TAKEOFF (13) | `MAV_CMD_NAV_TAKEOFF` (parameter 7 is the altitude) or a mission item |

Also supported: arm/disarm (`MAV_CMD_COMPONENT_ARM_DISARM`), mission
upload/download/clear/set-current (`MISSION_*`),
`MAV_CMD_DO_CHANGE_SPEED` (speed/throttle override), and
`MAV_CMD_SET_MESSAGE_INTERVAL`. Unsupported commands return
`MAV_RESULT_UNSUPPORTED` with an explanation in the status text; unsupported
mission items are skipped and reported with `MISSION_ITEM_REACHED`.

Multirotor control chain (matching PX4): position/velocity/acceleration
setpoint -> `PositionControl` -> attitude quaternion (reference model + yaw
weight) -> rate PID (windup protection, yaw-torque low-pass) -> control
allocation (effectiveness-matrix pseudo-inverse + sequential desaturation) ->
quad-X mixing. AUTO legs generate jerk-limited position-smoothed trajectories;
takeoff uses a dynamically smooth climb (spoolup + ramp).

## Built-in demo mission `demo_mission = "sweep"`

Direct mode only: about a second after launch the vehicle arms and performs
takeoff (20 m) -> 8-point loiter circle -> five lawnmower sweep legs -> RTL,
land and disarm, with no ground station needed (implementation in
`src/autopilot/demo_mission.rs`). The same route also exists as a MAVLink
ground-station script `mission/sweep_land.py` (connecting to the `udp_bind`
port, e.g. `--udp 127.0.0.1:14560`) for comparison when an external program
drives the vehicle.

Mission-item conventions: a takeoff item uses its target altitude (default
15 m if none); waypoint acceptance radius comes from the item's `param2`
(when > 0.1), otherwise the configured `nav_acc_rad`;
`MAV_CMD_DO_CHANGE_SPEED` takes cruise speed in `param1`, and `param2 < 0`
means leave throttle untouched.

## PX4 parameter cross-reference (common fields)

Multirotor fields live in `vehicles[].autopilot`; names and defaults follow PX4
v1.18.0 field by field (angles are given with `_deg` in the config). The full
set is documented by the grouped comments on `crates/config/src/config.rs::AutopilotConfig`.

| KestrelSim field | PX4 parameter | Default | Meaning |
| --- | --- | --- | --- |
| `mpc_xy_p` | `MPC_XY_P` | 0.95 | horizontal position-loop P gain |
| `mpc_z_p` | `MPC_Z_P` | 1.0 | vertical position-loop P gain |
| `mpc_xy_vel_p_acc` | `MPC_XY_VEL_P_ACC` | 1.8 | horizontal velocity-loop P gain (output is acceleration) |
| `mpc_z_vel_p_acc` | `MPC_Z_VEL_P_ACC` | 4.0 | vertical velocity-loop P gain |
| `mpc_xy_vel_max` | `MPC_XY_VEL_MAX` | 12.0 m/s | horizontal speed limit |
| `mpc_z_vel_max_up` / `mpc_z_vel_max_dn` | `MPC_Z_VEL_MAX_UP` / `_DN` | 3.0 / 1.5 m/s | climb/descent speed limits |
| `mpc_tiltmax_air_deg` | `MPC_TILTMAX_AIR` | 45° | maximum tilt angle in air |
| `mpc_thr_min` / `mpc_thr_max` | `MPC_THR_MIN` / `_MAX` | 0.12 / 1.0 | throttle limits |
| `mpc_thr_hover` | `MPC_THR_HOVER` | 0.413 (measured on F450; PX4 default 0.5) | hover throttle feed-forward |
| `mpc_xy_cruise` | `MPC_XY_CRUISE` | 5.0 m/s | mission cruise speed |
| `mpc_jerk_auto` | `MPC_JERK_AUTO` | 4.0 m/s³ | mission-leg jerk limit |
| `mc_roll_p` / `mc_pitch_p` / `mc_yaw_p` | `MC_ROLL_P` / `MC_PITCH_P` / `MC_YAW_P` | 4.0 / 4.0 / 2.8 | attitude-loop P gains |
| `mc_yaw_weight` | `MC_YAW_WEIGHT` | 0.4 | yaw priority weight |
| `mc_rollrate_p/i/d/k` etc. | `MC_ROLLRATE_P/I/D/K` etc. | see `config.rs` | rate-loop PID (pitch/yaw use the same names with the axis swapped) |
| `mc_airmode` | `MC_AIRMODE` | 0 (off) | control-allocation desaturation strategy |
| `mc_slew_rate_s` | `CA_R*_SLEW` | 0.0 (off) | actuator output slew-rate limit |
| `nav_acc_rad` | `NAV_ACC_RAD` | 10.0 m | default waypoint acceptance radius |
| `com_spoolup_time` | `COM_SPOOLUP_TIME` | 1.0 s | motor spool-up delay after arming |

Fixed-wing uses the `fw_*` fields (bank-to-turn / pitch-for-altitude guidance in
`src/autopilot/fixed_wing.rs`); they have no PX4 counterpart. Defaults are tuned
for a stock c172p-class model.

## Rhai script overrides (`script_path`)

Set `"script_path": "path/to/script.rhai"` on a vehicle and every simulation
step calls the script's
`on_tick(sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed)`. The returned map
may contain `speed_mps` and `throttle_pct`, which take effect through the same
path as `MAV_CMD_DO_CHANGE_SPEED`; missing keys leave the corresponding
override unchanged. A missing script or load failure only logs a warning and
does not affect flight. Example:
`assets/scripts/examples/speed_override.rhai` (speed ramps down over time +
full throttle at low altitude).

Known limitation (measured 2026-12-21): `throttle_pct` is currently only
consumed by the fixed-wing path; the multirotor control stack does not read the
throttle override - so the example script's throttle half has no effect on a
quadrotor while the speed half works. The ground station's `DO_CHANGE_SPEED`
throttle parameter is likewise ineffective for multirotors (matching PX4
behavior).

## Configuring it in the GUI

All direct-mode fields are in the web editor: the `input_mode` /
`demo_mission` dropdowns in the Vehicle & HIL section, and the multirotor /
fixed-wing autopilot parameter sections (see [04](04-web-console.md)).
