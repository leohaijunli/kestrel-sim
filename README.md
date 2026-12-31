# KestrelSim

[Studio desktop editor](docs/studio.md) (Chinese guide). Run `cargo run --locked -p kestrel-studio` to edit the default project. Build the simulator binaries in the same profile to launch them from Studio.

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

> **Status note**: the HIL/PX4 pairing path has been verified end-to-end
> against a live PX4 v1.18 SITL instance (2026-12-21): PX4 connected as a
> HIL client, armed, took off to 15 m, flew a 20 m-radius offboard circle
> for 3 laps (~61 s), returned home and landed (`Landing detected` /
> `Disarmed by landing`). The full record is in
> [`docs/test-report-2026-12-21.md`](docs/test-report-2026-12-21.md).
> HITL (physical flight-controller hardware) has not been tested yet;
> reports of what worked or didn't are still very welcome.

## Runtime screenshot gallery

[Browse all 20 runtime screenshots](docs/captures/README.md)

| Studio camera director | Box60 front-quarter view | Box60 in rain |
| :---: | :---: | :---: |
| ![Studio camera director](docs/captures/Studio-12.jpg) | ![Box60 front-quarter view](docs/captures/000001.jpg) | ![Box60 in rain](docs/captures/Rain.jpg) |

## Kestrel-E fixed-wing SITL from Studio

On Linux, open `config/powered.json` in Studio. Go to **Physical Parameters → Test Mission**, enter the PX4 1.18 SITL build directory and QGroundControl executable, and select **Save and Start PX4 + QGC**. In QGC, open and upload the generated `Kestrel-E.plan`, then return to Fly and hold **Start Mission**. Studio archives the flight and shuts down its PX4 and QGC processes after one right-hand orbit. [Setup and dependencies](docs/fw-sitl.md#从-studio-启动)

Two flights were uploaded and started from QGroundControl 5.1.5 with PX4 SITL 1.18.0 and JSBSim 1.3.3 at 250 Hz. Both completed rail launch, climb, cruise at the 60 m target and one right-hand orbit. The second run also verified that Studio reported completion. The figures below are from the first run, with altitude measured in JSBSim relative to the test field.

| Phase | Measured result |
| --- | --- |
| Rail exit | 1.85 s after simulation start at 20.00 m/s |
| Climb | Peak altitude 63.20 m |
| Cruise | Entered at 19.67 s. Mean altitude 59.58 m |
| Right orbit | Entered at 33.08 s. Altitude 59.17–59.96 m. Turned 360.03° |
| End of run | 66.19 s |

![Studio's fixed-wing PX4 and QGC launch controls](docs/images/kestrel-e-qgc/studio-entry.png)

![Live QGroundControl views of rail exit, climb, cruise and right orbit](docs/images/kestrel-e-qgc/qgc-mission.jpg)

![Native Bevy replay with HUD from the same flight](docs/images/kestrel-e-qgc/bevy-replay.jpg)

## X500 closed-loop QGroundControl comparison

[Continuous Orbit Box60 report, QGC screenshots and curves](reports/x500-qgc-orbit/README.md)

QGroundControl 5.1.5 uploaded and started the same 60 m task on PX4 SITL 1.18 for both backends. Both completed a continuous orbit, the box, RTL and automatic disarm. Rendering was disabled.

| Latest paired run | KestrelSim | Gazebo Harmonic |
|---|---:|---:|
| Orbit attitude RMS, roll / pitch / yaw residual | 0.201° / 0.056° / 0.110° | 0.178° / 0.078° / 0.141° |
| Orbit radius RMSE | 0.174 m | 0.241 m |
| Box cross-track RMSE | 0.323 m | 0.513 m |
| RTF | 1.002 | 0.944 |
| Simulator and PX4 CPU, one logical core = 100% | 35.56% | 79.99% |
| Host CPU steal | 19.00% | 29.54% |

KestrelSim ran approximately in real time. Heartbeat timing bounds the RTF measurement to roughly one second at the interval edges. The unequal steal rates limit performance attribution in this single paired run.

## X500 open-loop dynamics verification

[V&V 0.1 / 0.2 protocol and rerun instructions](docs/x500-vv.md) · [Interactive curves](reports/x500-vv-0.2/report.html) · [PDF](reports/x500-vv-0.2/report.pdf)

The D01–D08 harness replays the same four motor commands through Kestrel's JSBSim backend and Gazebo Harmonic at 250 Hz, bypassing PX4 and the estimator. The archived comparison covers model outputs only. D03 has no acceptance threshold. Recompute the metrics with Python and NumPy, or repeat the simulations on Linux.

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
   set `hil_tcp.bind` to). The exact command line used in the verified
   2026-12-21 flight is in
   [`docs/manual/en/06-hil-px4.md`](docs/manual/en/06-hil-px4.md).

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

The native HUD's bottom-left **MAP** tab opens a north-up track and relative-altitude history for the primary vehicle. Click it again to collapse the panel. History is sampled up to 5 Hz in simulation time and starts over after a replay seek. [HUD minimap screenshot](docs/images/hud-minimap.jpg)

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

## Manual

Configuration reference, custom JSBSim models, the Web console (GUI),
direct-mode/Demo/PX4 parameters, HIL pairing, headless tooling and
monitoring are documented in the manual:
**[English](docs/manual/en/README.md)** | **[中文](docs/manual/README.md)**.

- [01 · Getting started](docs/manual/en/01-getting-started.md) - environment, build, first flight, troubleshooting
- [02 · Configuration](docs/manual/en/02-configuration.md) - config loading rules, all fields, environment variables, validation
- [03 · Custom JSBSim models](docs/manual/en/03-custom-jsbsim-model.md) - dynamics model paths and the fcs/* interface, visual STL mesh
- [04 · Web console](docs/manual/en/04-web-console.md) - GUI launch options, main-page cards, config editor workflow, routes/APIs
- [05 · Direct mode](docs/manual/en/05-direct-mode.md) - built-in autopilot modes, sweep demo, PX4 parameter cross-reference, Rhai script overrides
- [06 · HIL / PX4 pairing](docs/manual/en/06-hil-px4.md) - HIL link and encodings, PX4 SITL quick pairing, verified flight case
- [07 · Headless, tools & monitoring](docs/manual/en/07-headless-tools-monitoring.md) - headless runner, smoke test, unified CLI, data monitor and reports

Test records (patch verification results, PX4-stack regression numbers,
PX4 SITL HIL flight) are kept in
[`docs/test-report-2026-12-21.md`](docs/test-report-2026-12-21.md).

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
