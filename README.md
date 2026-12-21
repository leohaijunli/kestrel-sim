# KestrelSim

*(中文说明: [README.zh.md](README.zh.md))*

KestrelSim is a lightweight, standalone flight simulator built to pair with
**PX4** (and other MAVLink/HIL-capable autopilots such as ArduPilot) over a
generic Hardware-In-the-Loop link. It combines **JSBSim** flight dynamics,
**Bevy** PBR 3D rendering, a built-in HUD, flight-data monitoring, and a local
web console - no proprietary bridge, no vendor lock-in, just the standard
MAVLink HIL messages PX4 already speaks.

It also ships a self-contained **built-in autopilot** (a Rust port of PX4's
own multirotor control stack) so the simulator is useful stand-alone, without
a real autopilot attached at all - but the primary design target is pairing
with an actual PX4 instance (SITL or HITL) over the HIL link described below.

> **Status note**: the HIL/PX4 pairing path is implemented and documented
> below from PX4's published HITL conventions, but has not yet been run
> end-to-end against a live PX4 instance as part of this change. If you try
> it, please open an issue with what worked and what didn't - that's the
> single most valuable thing this project needs right now.

## Pairing with PX4 (HIL) - quick start

This section is the primary use case. It assumes you already have a working
[PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) checkout and build
toolchain (see PX4's own [Building PX4 Software](https://docs.px4.io/main/en/dev_setup/building_px4.html)
and [HITL](https://docs.px4.io/main/en/simulation/hitl.html) guides for the
authoritative, always-current instructions - the steps below are a starting
point, not a replacement for them).

1. **Configure the vehicle for HIL in `config/kestrel_sim.json`**:
   ```jsonc
   {
     "vehicles": [{
       "name": "kestrel_quad",
       "sysid": 1,
       "input_mode": "hil",
       "hil_tcp": { "bind": "0.0.0.0:4560" },
       "fdm": { "type": "jsbsim", "model": "F450", "control": "quad_x" }
     }]
   }
   ```
   `input_mode: "hil"` means actuator commands come from the external
   autopilot's `HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET`
   messages, not KestrelSim's own built-in controller.

2. **Start KestrelSim first** so the HIL TCP server is listening:
   ```powershell
   cargo build --release
   .\target\release\kestrel-sim.exe
   ```

3. **Point PX4 at it.** PX4's SITL build connects to a HIL endpoint over TCP;
   consult PX4's HITL documentation for the exact `simulator start` / launch
   flags for your PX4 version, pointing at `127.0.0.1:4560` (or whatever you
   set `hil_tcp.bind` to).

4. **Verify**: once connected, KestrelSim streams `HIL_SENSOR` (every
   simulation tick - see the telemetry-rate table below), `HIL_GPS` and
   `HIL_STATE_QUATERNION` to PX4, and drives the JSBSim model from PX4's
   actuator output. The HUD's top bar should switch from `KESTREL NO SIM` to
   `KESTREL HIL | EXTERNAL` once PX4's heartbeat arrives.

5. Connect your ground station (QGroundControl, etc.) to PX4's own GCS link,
   **not** to the `hil_tcp` port above - that port is reserved for the
   HIL sensor/actuator exchange with the autopilot itself.

### Current HIL telemetry rates

Rates are expressed relative to the simulation step `dt` (default `0.004s` =
250 Hz); if you change `dt` in the config, these scale with it.

| Message | Period | Rate at the default `dt` |
| --- | --- | --- |
| `HIL_SENSOR` | every simulation step (not throttled) | 250 Hz |
| `HIL_GPS` | 0.2 s | 5 Hz |
| `HIL_STATE_QUATERNION` | 0.1 s | 10 Hz |
| `HEARTBEAT` / `SYS_STATUS` / `HOME_POSITION` | 1.0 s | 1 Hz |

## Standalone quick start (no PX4 required)

For exploring the simulator, tuning the built-in autopilot, or CI smoke
testing without any external autopilot attached, the default config ships
with `input_mode: "direct"` and `demo_mission: "sweep"`: the vehicle arms and
flies takeoff -> loiter circle -> lawnmower sweep -> RTL/land automatically,
a few seconds after launch, with no ground station needed:

```powershell
cargo build --release
.\target\release\kestrel-sim.exe
```

Runtime controls: `Space` pauses/resumes the simulation, `.` single-steps one
tick while paused, `F11` toggles borderless fullscreen, `Esc` quits, `T`
toggles the 3D flight-path trail.

## Feature overview

- **Flight dynamics**: a persistent Python bridge process hosting JSBSim
  (`python/jsbsim_bridge.py`, one `FGFDMExec` instance per vehicle); supports
  multirotor (`quad_x`, e.g. F450) and fixed-wing (`fixed_wing`) models.
- **3D scene & HUD**: Bevy renders terrain, the aircraft mesh and propeller
  animation; the HUD top bar reflects live vehicle state (mode, armed, HIL
  vs. direct).
- **Generic MAVLink / HIL interface**: a dedicated UDP MAVLink endpoint per
  vehicle, plus an optional HIL MAVLink TCP server; `HIL_SENSOR` / `HIL_GPS` /
  `HIL_STATE_QUATERNION` downlink and `HIL_ACTUATOR_CONTROLS` /
  `SET_ACTUATOR_CONTROL_TARGET` uplink.
- **Built-in direct-mode autopilot**: a Rust port of PX4 v1.18.0's multirotor
  position/attitude/rate control and control allocation stack (see the PX4
  parameter table below), plus a bank-to-turn/pitch-for-altitude controller
  for fixed-wing. Optional per-vehicle Rhai scripting hook for custom
  speed/throttle overrides.
- **Data monitoring**: CSV logging, a live local-HTTP dashboard, self-
  contained HTML report generation.
- **Web console**: start/stop the simulation locally, a visual config editor,
  environment check & one-click setup, live data monitoring, a standalone 3D
  preview window.
- **Optional high-fidelity sensor model**: bias, noise, drift and scale-factor
  errors for IMU / barometer / magnetometer / GPS.
- **Headless mode**: `kestrel_headless` runs the simulation core with zero
  Bevy/window/GPU dependency, for batch parameter sweeps and CI.

## Directory structure

```
KestrelSim/
|- Cargo.toml               # Rust package kestrel-sim (library kestrel_sim)
|- config/kestrel_sim.json  # default config
|- src/                     # Rust source
|  |- main.rs               # Bevy app entry point (window, camera, screenshots, shortcuts)
|  |- terrain.rs            # terrain heightfield & imagery loading
|  |- aircraft.rs           # aircraft/propeller mesh & animation
|  |- hud.rs                # egui HUD
|  |- stl.rs                # STL loading
|  |- lib.rs                # simulation core library
|  |- config.rs             # config structs & validation
|  |- sim.rs                # fixed-step multi-vehicle simulation loop + CSV logging
|  |- link.rs                # UDP / HIL TCP link
|  |- mavlink_io.rs          # MAVLink message encode/decode
|  |- autopilot/             # built-in direct-mode autopilot (mod.rs protocol handling
|  |                         #   + demo_mission/multirotor/fixed_wing/px4_mc)
|  |- sensor_model.rs       # sensor error model
|  |- main_types.rs         # types shared between the main and simulation threads
|  |- math.rs               # vector/quaternion/geodesy helpers
|  |- fdm/                  # flight-dynamics backend (JSBSim Python bridge)
|  `- bin/kestrel_headless.rs # headless entry point (`cargo build --bin kestrel_headless`)
|- python/jsbsim_bridge.py  # persistent JSBSim bridge process
|- assets/
|  |- aircraft/             # aircraft STL / propeller DAE
|  |- scripts/examples/     # example Rhai scripts for the scripting hook
|  `- terrain/              # heightmap, metadata and locally-generated imagery
|- tools/
|  |- config_gui.py         # console + config editor web service
|  |- setup_env.py          # environment check & one-click setup
|  |- fetch_scene.py        # generate terrain (DEM + imagery) around a home coordinate
|  |- smoke_test.py         # headless regression check (arming/liftoff/rate-stability)
|  |- kestrel.py            # unified developer CLI entry point
|  `- *_template.html       # console / editor / 3D view templates
|- monitor/
|  |- monitor_gui.py        # data dashboard & HTML report generation (--live for live mode)
|  |- monitor_analysis.py   # CSV parsing & flight statistics
|  `- dashboard_template.html
|- logs/                    # run logs, screenshots, reports (gitignored)
`- THIRD_PARTY_LICENSES.md  # third-party licenses and data attribution
```

## Requirements

- **Rust** stable toolchain (`cargo` / `rustc`).
- **Python 3.10+**, plus a project virtualenv `.venv` with `jsbsim==1.3.3`,
  `numpy`, `pillow`, `rasterio` installed.
- Network access is only needed when regenerating terrain imagery
  (Copernicus DEM and Esri World Imagery).

Set up the environment (either path):

```powershell
# Using the environment check / one-click setup script
python tools/setup_env.py --check
python tools/setup_env.py --setup venv terrain build

# or manually
python -m venv .venv
.venv\Scripts\pip install jsbsim==1.3.3 numpy pillow rasterio
.venv\Scripts\python tools/fetch_scene.py --config config/kestrel_sim.json
cargo build --release
```

Or via the unified CLI (see "Developer tools" below):
```powershell
python tools/kestrel.py setup
```

## Headless mode

The simulation core has no Bevy dependency and can run without a window or
GPU - useful for batch parameter sweeps, CI, or any scripted scenario
validation:

```powershell
cargo build --release --bin kestrel_headless
.\target\release\kestrel_headless.exe --config config/kestrel_sim.json --duration 60
```

| Flag | Meaning |
| --- | --- |
| `--config PATH` | config file; defaults to `$KESTREL_SIM_CONFIG`, then `config/kestrel_sim.json` relative to the current directory, falling back to the same path relative to the crate manifest dir if that doesn't exist (both resolutions are logged at startup) |
| `--duration SECS` | simulated duration; omit to run until Ctrl-C |
| `--realtime` | pace simulation time to the wall clock; omit to run as fast as the FDM backend allows |

## Configuration reference (`config/kestrel_sim.json`)

| Field | Meaning |
| --- | --- |
| `dt` | fixed simulation step, seconds (default `0.004`, 250 Hz) |
| `home` | geodetic coordinate of the local NED origin: `lat_deg` / `lon_deg` / `alt_msl` |
| `wind_ned_mps` | constant wind vector (NED, m/s) |
| `log_csv` | CSV log path; empty/null disables logging |
| `snapshot_udp` | optional JSON state-snapshot UDP target (e.g. `127.0.0.1:14600`) |
| `vehicles[]` | 1..16 vehicles, each with its own MAVLink endpoint and sysid |

Per-vehicle fields:

| Field | Meaning |
| --- | --- |
| `name` | vehicle name (default `kestrel_quad`) |
| `sysid` / `compid` | MAVLink system / component id |
| `udp_bind` | this vehicle's UDP MAVLink endpoint, default `127.0.0.1:14560` |
| `input_mode` | `hil`: driven by an external autopilot's HIL actuator commands (pair with PX4 here); `direct`: driven by the built-in autopilot via MAVLink mission/attitude/position commands |
| `demo_mission` | optional, `"sweep"` runs the built-in standalone demo (direct mode only) |
| `hil_encoding` | HIL actuator channel decoding: `unit` (0..1), `signed` (throttle 0..1, surfaces -1..1), `centered` (all -1..1, throttle re-centered) |
| `hil_channels` | optional mapping from FDM channel index to the incoming `controls[]` index |
| `hil_failsafe_timeout_s` | zero actuators if no HIL command is received for this long; `0` disables the check |
| `hil_tcp` | optional HIL MAVLink TCP server (`{ "bind": "0.0.0.0:4560" }`); only used when `input_mode = "hil"` |
| `initial` | initial position (NED), attitude, airspeed or velocity |
| `autopilot` | built-in autopilot parameter overrides (direct mode, PX4-named - see the table below) |
| `script_path` | optional Rhai script (`.rhai`) run every simulation tick in direct mode; `on_tick(sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed)` returns `#{ speed_mps, throttle_pct }` to override cruise speed/throttle. A missing/failed script only warns, flight is unaffected. Start from `assets/scripts/examples/speed_override.rhai` |
| `sensors` | high-fidelity sensor error model (IMU / barometer / magnetometer / GPS) |
| `fdm` | `{ "type": "jsbsim", "model": "F450", "control": "quad_x" }` and similar JSBSim model config |

## Custom JSBSim models

A vehicle has two independent halves: the **dynamics model** (JSBSim, chosen
in config) and the **visual mesh** (STL, loaded from `assets/aircraft/`).
They do not have to match — the mesh is cosmetic only — but for a sensible
setup both should describe the same airframe.

Dynamics model (`vehicles[].fdm`):

```json
"fdm": {
  "type": "jsbsim",
  "model": "F450",
  "control": "quad_x",
  "root_dir": null,
  "aircraft_path": null,
  "engine_path": null,
  "systems_path": null,
  "start_engines": true,
  "init_properties": { "fcs/throttle-cmd-norm": 0.0 },
  "ground_clearance_m": null
}
```

| Field | Meaning |
| --- | --- |
| `model` | JSBSim aircraft directory name (e.g. `F450`, `c172p`, `pa28`) |
| `control` | actuator mapping: `quad_x` (4 motor commands) or `fixed_wing` (throttle + aileron/elevator/rudder) |
| `root_dir` | optional custom JSBSim root directory; replaces the default data root |
| `aircraft_path` / `engine_path` / `systems_path` | optional overrides for the `aircraft` / `engine` / `systems` subdirectories; if any is set, the model is loaded with explicit paths (`load_model_with_paths`) |
| `start_engines` | start piston/jet engines after init (fixed-wing models) |
| `init_properties` | extra JSBSim properties set after initialisation, e.g. throttle idle |
| `ground_clearance_m` | minimum height of the initial state above ground (default 0.2 m for `quad_x`, 1.5 m for `fixed_wing`) |

To fly a model that is not in the default JSBSim data set shipped with the
Python package: put your aircraft directory (containing `<model>.xml` and
its systems/engine files) anywhere on disk, point `aircraft_path` at its
parent directory, and set `model` to the directory name. If your model needs
custom engine/system directories, set `engine_path` / `systems_path` as well;
omitted ones fall back to the JSBSim defaults.

All of these fields are editable in the web console
(`python tools/config_gui.py`, vehicle editor → **JSBSim FDM** section):
`model` (free text with suggestions), the `control` dropdown,
`start_engines`, `ground_clearance_m`, the four optional path fields
(blank = bundled default), and `init_properties` as add/remove rows.
(The visual STL mesh is the one part not configurable there — see below.)

Things a custom model must satisfy for the built-in (direct-mode) autopilot
and HIL actuator mapping to actually drive it:

- The bridge drives exactly these JSBSim properties — a model that does not
  expose them will not respond to controls: `quad_x` → `fcs/cmdFR_ext_nd`,
  `fcs/cmdAL_ext_nd`, `fcs/cmdFL_ext_nd`, `fcs/cmdAR_ext_nd` (0..1, order
  front-right / aft-left / front-left / aft-right); `fixed_wing` →
  `fcs/throttle-cmd-norm`, `fcs/aileron-cmd-norm`,
  `fcs/elevator-cmd-norm`, `fcs/rudder-cmd-norm`.
- The PX4-style defaults in `autopilot` are tuned for the stock F450:
  hover collective `mpc_thr_hover` is 0.413. For a different multirotor,
  measure its hover throttle and set `mpc_thr_hover` accordingly, or
  altitude control will drift; rate/attitude gains may also need retuning.
- `control` must match the built-in autopilot kind (and the HIL encoding
  defaults): `quad_x` for multirotors, `fixed_wing` for airplanes.

Visual mesh: rendered from `assets/aircraft/iris.stl` (path is the
`AIRCRAFT_STL` constant in `src/aircraft.rs`; replace that file, or point
the constant at your own `.stl` under `assets/`). Author the mesh in Gazebo
coordinates — x forward, y left, z up, meters, origin at the model centre —
the transform in `sync_aircraft_transform` assumes exactly that frame.
Propeller hubs are hardcoded to the iris layout
(x ±0.124 m, y ±0.195 m, z 0.05 m) in `spawn_aircraft`; for an airframe of a
very different size, adjust those hub positions too, or the spinning props
will float away from the motors. If the STL is missing, a placeholder box
is shown instead.

## MAVLink / HIL interface

- **UDP endpoint**: `vehicles[].udp_bind` (default `127.0.0.1:14560`), used by
  a ground station or the built-in autopilot (`direct` mode). Assign a
  distinct port per vehicle for multi-vehicle setups.
- **HIL TCP server**: when `hil_tcp` is configured and `input_mode = "hil"`,
  the external autopilot / HIL bridge connects as a TCP client to this
  address (default port 4560). Timed sensor messages (`HIL_SENSOR`,
  `HIL_GPS`, `HIL_STATE_QUATERNION`) are sent only on this connection, and
  `HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET` received on it
  drive the FDM. Connect your ground station to the autopilot's own GCS
  link, not to this port.
- **Link direction**: the simulator sends sensors/state, the autopilot
  returns actuator commands; `hil_encoding` and `hil_channels` adapt to
  different autopilots' channel conventions.

## Web console (GUI)

The GUI is a zero-dependency Python HTTP server (`tools/config_gui.py`,
standard library only) plus two embedded frontend templates
(`tools/control_template.html`, `tools/config_gui_template.html`):

```powershell
python tools/config_gui.py                          # default config, http://127.0.0.1:8768/, opens a browser
python tools/config_gui.py path/to/config.json      # edit a different config file
python tools/config_gui.py --no-open                # do not open a browser
python tools/config_gui.py --check                  # validate the config, print the result, exit
python tools/config_gui.py --host 0.0.0.0 --port 0  # bind address; port 0 picks a free port
python tools/kestrel.py config-gui                  # same, via the unified entry point
```

Options: positional `config` path (default `config/kestrel_sim.json`),
`--host` (default `127.0.0.1`), `--port` (default `8768`), `--no-open`,
`--check`.

### Main page `/` - four cards

1. **Simulation run** - start/stop the local `kestrel-sim` process with the
   editor's current config (binary lookup order: `KESTREL_SIM_BIN`,
   `target/release`, `target/debug`); shows PID, run state, logs and
   console output (`logs/kestrel_sim_console.log`).
2. **Environment** - runs `tools/setup_env.py` checks (Python, `.venv`,
   JSBSim, Rust toolchain, binaries, terrain assets, aircraft model,
   config, logs); one-click `venv + terrain + build` setup.
3. **Data monitor** - embedded `/monitor/` dashboard following
   `logs/kestrel_sim.csv`; generate/open a report (`POST /api/report` →
   `/report/`).
4. **3D view** - latest simulator screenshot; open in a standalone popup
   (`/view/`, refreshed every 3 s while running).

### Config editor `/editor/`

Open via the editor button/modal on the main page or directly at
`/editor/`. Sections, top to bottom:

| Section | Contents |
| --- | --- |
| Simulation | `dt`, home lat/lon/altitude, constant wind, CSV log path, snapshot UDP |
| Vehicle & HIL | name, sysid/compid, UDP bind, `input_mode`, `demo_mission`, HIL encoding/channel map/failsafe, HIL TCP server bind, initial state |
| JSBSim FDM | model, control mapping, engine start, ground clearance, optional JSBSim paths, `init_properties` rows (see [Custom JSBSim models](#custom-jsbsim-models)) |
| Multirotor autopilot | PX4 `MPC_*` / `MC_*` parameters grouped by loop, with per-section reset to defaults |
| Fixed-wing autopilot | `fw_*` guidance/control gains, with reset |
| Sensors | IMU/baro/mag/GPS error-model parameters |
| JSON preview | the live serialized config exactly as it would be saved |

Left panel: vehicle list with **Add** (up to 16), **Duplicate** and
**Remove** (last vehicle cannot be removed); a summary card shows the
selected vehicle's name, sysids, input mode, FDM model/control, clearance,
sensors, autopilot type and HIL TCP bind.

Editing workflow:

- Every change is re-validated automatically (debounced, ~350 ms) against
  the same rules as `src/config.rs::validate`; the badge shows `VALID` or
  `N issues`, and errors are listed in a banner (invalid saves are
  rejected server-side too).
- **Save** (button or `Ctrl+S`) validates and atomically writes the file
  (temp file + rename). If the file changed on disk since it was loaded,
  the save is rejected as a revision conflict — reload before saving.
- **Download** saves the current JSON to your downloads folder without
  touching the file on disk.
- Per-section **Reset ... defaults** buttons restore built-in defaults for
  that section only; **Reset all to defaults** resets the whole editor.

### Routes and APIs

| Path | Purpose |
| --- | --- |
| `/editor/` | visual config editor (`config/kestrel_sim.json`, validation, conflict detection, atomic save) |
| `/view/` | standalone 3D-view popup (screenshot refreshed every 3 s while running) |
| `/monitor/`, `/api/monitor` | live data dashboard and its JSON data endpoint |
| `/report/` | generated `logs/monitor_report.html` |
| `/api/config` (GET/POST) | read / validate / save config |
| `/api/validate` (POST) | validate only |
| `/api/env/check`, `/api/env/setup`, `/api/env/setup/status` | environment checks and the background setup task |
| `/api/run/status`, `/api/run/start`, `/api/run/stop`, `/api/run/logs`, `/api/run/screenshot` | local simulator process control |
| `/api/report` (POST) | generate `logs/monitor_report.html` from the current CSV |

The run directory defaults to the repo root (logs under `logs/`), override
with `KESTREL_RUN_DIR`. Starting a run writes the current config to
`logs/run_config.json` and passes it to the child process via
`KESTREL_SIM_CONFIG`; child stdout/stderr goes to
`logs/kestrel_sim_console.log`.

Environment variables:

| Variable | Meaning |
| --- | --- |
| `KESTREL_SIM_CONFIG` | config file the simulator binary loads at startup |
| `KESTREL_SIM_BIN` | simulator executable the console launches |
| `KESTREL_RUN_DIR` | console run directory (logs under its `logs/` subdir) |
| `KESTREL_ALBEDO` | override terrain albedo image file name (default `terrain_albedo.png`) |
| `KESTREL_LOG_DIR` | `monitor_gui.py` default log directory |
| `FLIGHT_SIM_BRIDGE` / `FLIGHT_SIM_PYTHON` | override JSBSim bridge script / Python interpreter path |

## Data monitoring & reports

```powershell
python monitor/monitor_gui.py logs/kestrel_sim.csv
python monitor/monitor_gui.py logs/kestrel_sim.csv --out report.html --no-open
python monitor/monitor_gui.py logs/kestrel_sim.csv --live --port 8765
```

CSV columns (one row per vehicle per log tick), defined in `src/sim.rs`:

```
time_s,vehicle,lat_deg,lon_deg,alt_msl_m,alt_rel_m,pos_n_m,pos_e_m,pos_d_m,
vn_mps,ve_mps,vd_mps,roll_deg,pitch_deg,yaw_deg,p_rps,q_rps,r_rps,
airspeed_mps,throttle,on_ground,armed,mode,act0,act1,act2,act3
```

## Developer tools

### Unified entry point `tools/kestrel.py`

A thin forwarding layer over the existing `tools/*.py` scripts and cargo
invocations, so you only need to remember one command family:

```powershell
python tools/kestrel.py setup
python tools/kestrel.py terrain
python tools/kestrel.py build
python tools/kestrel.py run
python tools/kestrel.py headless --duration 60
python tools/kestrel.py smoke
python tools/kestrel.py monitor logs/kestrel_sim.csv
python tools/kestrel.py config-gui
```

### Headless smoke test `tools/smoke_test.py`

Catches gross control-law regressions (such as the rate-control jitter fixed
by the PX4 control-stack port) before a human has to notice them: runs a
headless simulation, asserts the vehicle armed and left the ground, and
checks that `p_rps`/`q_rps`/`r_rps` don't exceed a standard-deviation
threshold over the tail of the run.

```powershell
cargo build --release --bin kestrel_headless
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
```

### PX4 parameter cross-reference

The direct-mode multirotor control stack (`src/autopilot/px4_mc.rs`) is
ported field-for-field from PX4 v1.18.0's position/attitude/rate control and
control allocation, reusing PX4's parameter names and defaults so PX4 tuning
experience transfers directly:

| KestrelSim field | PX4 parameter | Default | Meaning |
| --- | --- | --- | --- |
| `mpc_xy_p` | `MPC_XY_P` | 0.95 | horizontal position-loop proportional gain |
| `mpc_z_p` | `MPC_Z_P` | 1.0 | vertical position-loop proportional gain |
| `mpc_xy_vel_p_acc` | `MPC_XY_VEL_P_ACC` | 1.8 | horizontal velocity-loop P gain (output is acceleration) |
| `mpc_z_vel_p_acc` | `MPC_Z_VEL_P_ACC` | 4.0 | vertical velocity-loop P gain |
| `mpc_xy_vel_max` | `MPC_XY_VEL_MAX` | 12.0 m/s | horizontal speed limit |
| `mpc_z_vel_max_up` / `mpc_z_vel_max_dn` | `MPC_Z_VEL_MAX_UP` / `_DN` | 3.0 / 1.5 m/s | climb/descent speed limits |
| `mpc_tiltmax_air_deg` | `MPC_TILTMAX_AIR` | 45 deg | max tilt angle in air |
| `mpc_thr_min` / `mpc_thr_max` | `MPC_THR_MIN` / `_MAX` | 0.12 / 1.0 | throttle limits |
| `mpc_thr_hover` | `MPC_THR_HOVER` | 0.413 (measured for the F450; PX4 default is 0.5) | hover-throttle feed-forward |
| `mpc_xy_cruise` | `MPC_XY_CRUISE` | 5.0 m/s | mission cruise speed |
| `mpc_jerk_auto` | `MPC_JERK_AUTO` | 4.0 m/s^3 | jerk limit for mission legs |
| `mc_roll_p` / `mc_pitch_p` / `mc_yaw_p` | `MC_ROLL_P` / `MC_PITCH_P` / `MC_YAW_P` | 4.0 / 4.0 / 2.8 | attitude-loop proportional gains |
| `mc_yaw_weight` | `MC_YAW_WEIGHT` | 0.4 | yaw priority weight |
| `mc_rollrate_p/i/d/k` etc. | `MC_ROLLRATE_P/I/D/K` etc. | see `config.rs::AutopilotConfig` | rate-loop PID (same pattern for pitch/yaw) |
| `mc_airmode` | `MC_AIRMODE` | 0 (off) | control-allocation desaturation strategy |
| `mc_slew_rate_s` | `CA_R*_SLEW` | 0.0 (off) | actuator output slew-rate limit |
| `nav_acc_rad` | `NAV_ACC_RAD` | 10.0 m | default waypoint acceptance radius |
| `com_spoolup_time` | `COM_SPOOLUP_TIME` | 1.0 s | motor spool-up delay after arming |

The full field list and defaults are documented inline in
`src/config.rs::AutopilotConfig`, grouped by PX4 parameter family (`MPC_*`
position loop, `MC_*` attitude/rate loop, `CA_*` control allocation).

## Terrain & data sources

- Elevation: Copernicus GLO-30 DEM (ESA/Copernicus open data, redistributable).
- Imagery: Esri World Imagery (c) Esri and its licensors, attribution-only
  local use, **may not be redistributed as a dataset**. `assets/terrain/terrain_albedo*.png|jpg`
  and `assets/_cache/` are gitignored; generate them locally after cloning
  with `tools/fetch_scene.py`.
- Full details: [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option. See
[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for third-party
components and data attribution (JSBSim is LGPL-2.1 and is invoked as a
separate process over stdin/stdout, not linked into the Rust binary).
