# KestrelSim v1.0 Alpha

**Pre-release preview** · [中文](README.zh.md) · [Studio guide](docs/studio.en.md) · [English manual](docs/manual/en/README.md) · [Gazebo comparison](reports/kestrel-e-return/README.md)

Use Studio to configure aircraft, wind and sensor errors, run PX4 SITL missions with QGroundControl, and inspect recorded flights. Start with the X500 quadrotor or the Kestrel-E fixed wing.

| Engineering question | KestrelSim workflow |
| --- | --- |
| How well did PX4 estimate the flight path? | Align the ULog with simulated truth, then zoom both traces to the same sample. |
| Where does the quadrotor model start to drift? | Replay recorded motor inputs in short segments and reset each segment to the logged state. |
| Did the aircraft settle at first contact? | Compare contact, landing detection and disarm times. Review the same recording from four camera angles. |

**How closely did the simulators agree?** In one matched Kestrel-E approach, the RMS differences from Gazebo were **0.37 m laterally, 0.83° in heading and 0.97° in bank** over 30 seconds. Both reproduced the fading oscillation. The [archived test](reports/kestrel-e-return/README.md) used shared aerodynamic assumptions. It supports repeatability in this scenario. Flight data is still needed to establish real-world accuracy.

The Alpha label identifies this product preview. The package versions and flight records below retain their original versions. No new Alpha acceptance run is claimed.

## Open Studio

Run `cargo run --locked -p kestrel-studio` to edit the default project. Build the simulator binaries in the same profile to launch them from Studio.

KestrelSim is a lightweight, standalone flight simulator built to pair with
**PX4** (and other MAVLink/HIL-capable autopilots such as ArduPilot) over a
generic Hardware-In-the-Loop link. It combines **JSBSim** flight dynamics,
**Bevy** PBR 3D rendering, a built-in HUD, flight-data monitoring, and the native
Studio desktop application. PX4 connects through standard MAVLink HIL messages.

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

## Prebuilt release packages · v0.9.4

Linux headless (`linux-headless`), Linux desktop (`linux-desktop`) and Windows + WSL2 portable (`windows-portable`) bundles can be unpacked, verified, installed, relocated and upgraded without source code or a Rust toolchain. Read-only install resources are separated from user-writable configs/logs/caches, and upgrades preserve existing user configuration. The Windows bundle includes native Studio/CLI binaries plus an embedded Linux headless runtime that `Start-WSL-SITL.cmd` installs and launches inside WSL2. High-resolution terrain imagery is not redistributed and is downloaded on demand.

### Getting started with Studio and PX4

Switch between English and Chinese in the Studio toolbar. In **PX4 SITL**, read the current status, any blocking issue and the next step at the top. Expand diagnostics for link data and historical logs.

From source on Windows or Ubuntu, run `python tools/kestrel.py setup --check` for a read-only inventory. Use `setup --all` for dependency installation and a release build. For Linux or WSL2 with PX4 1.18 already built, run `python tools/kestrel.py quickstart --check`. This may prepare the simulation environment. In a bundle, replace `python tools/kestrel.py` with `./kestrel` or `.\Start-WSL-SITL.cmd`.

With no mode selected, `quickstart` and `sitl` check the environment unless `QGC_EXECUTABLE` selects managed QGC. Use `--external-qgc` for an existing station or `--qgc PATH` to launch one. Both wait for manual upload and start. Disconnect real hardware before using `--headless`, which uploads and arms one simulated mission automatically. See the [trial guide](docs/p0.md).

[Deployment and packaging guide](docs/deployment.md) · [Release packager](tools/package_release.py) · [Release workflow](.github/workflows/release.yml)

## Studio PX4 diagnostics · v0.9.2

Open **PX4 SITL** in Studio to check the local PX4 1.18 build, libraries and ports. Choose X500 (4001) or Kestrel-E (1032). Studio can start PX4 and QGroundControl, use a running QGC, or listen to a forwarded telemetry stream from an external simulator. Stopping the session leaves external processes running. Disconnect physical flight hardware before testing.

On Linux, follow the [build steps](docs/sitl-090.md#准备), activate the simulation Python environment and set `PX4_BUILD` and `QGC_EXECUTABLE`. Run `FLIGHT_SIM_PYTHON="$(command -v python)" cargo run --locked --release -p kestrel-studio -- config/powered.json`. After preflight, open the new plan in QGC, verify Home, upload, then hold **Start Mission** in Fly. Studio shows the first blocking condition, mission acceptance, arming command, ACK, heartbeat, actuator feedback and HIL timing. To debug at a frame boundary, pause before suspending PX4, then resume PX4 before stepping 4 ms or continuing.

[Studio guide](docs/studio.en.md#px4-sitl) · [Saanich test report and screenshots](reports/sitl-092/README.md) · [Flight results](reports/sitl-092/results.json)

## Full flights at Saanich · PX4 SITL v0.9.1

[Play both flights locally](reports/sitl-091/index.html) · [Acceptance report, QGC captures and flight data](reports/sitl-091/README.md) · [Results](reports/sitl-091/results.json) · [Verify the logs](reports/sitl-091/verify.py)

QGroundControl 5.1.5 uploaded and started both missions at Saanich, BC. The Linux launcher used the same set of Release binaries, PX4 v1.18.0 and JSBSim 1.3.3 at 250 Hz. Each native Bevy replay runs at 1× from before takeoff through automatic disarm, with the HUD and English captions. Open `reports/sitl-091/index.html` locally to jump to a chapter or step through either landing one frame at a time.

| [Kestrel-E · full flight 3:07](reports/sitl-091/kestrel-e-full.mp4) | [X500 · full flight 3:48](reports/sitl-091/x500-full.mp4) |
|---|---|
| Rail launch, climb, cruise, right orbit and westbound approach. | Vertical takeoff, continuous orbit, box and return to launch. |
| [![Kestrel-E belly touchdown](reports/sitl-091/kestrel-e-touchdown.jpg)](reports/sitl-091/kestrel-e-landing.jpg) | [![X500 first ground contact](reports/sitl-091/x500-low.jpg)](reports/sitl-091/x500-landing.jpg) |
| [Landing close-up · 18 s](reports/sitl-091/kestrel-e-landing.mp4) · Belly contact at 8.00 s, then a 33.86 m slide on simulated grass. | [Landing close-up · 12 s](reports/sitl-091/x500-landing.mp4) · First contact at 5.80 s, then brief bounces. Final offset from the arming position: 6.6 cm. |

The [launcher](docs/sitl-090.md) reads Home from the user's powered.json or the bundled Saanich site in BC. Use `--home-from config/x500_px4_gps.json` to reproduce the historical Zurich baseline. Upload the newly generated plan for each manual run. The X500 launcher handles the continuous orbit, box and RTL by default.

## Kestrel-E fixed-wing SITL from Studio

Select **Kestrel-E** on the PX4 page. **Physical Parameters → Test Mission** also opens the managed session. Copy the path to this run's eight-item `Kestrel-E.plan` and use QGC to upload and start it. The default `landing` route covers rail launch, climb, 60 m cruise, a timed right orbit, a westbound approach and a belly landing. Recording continues for four seconds after disarm. [Setup and dependencies](docs/fw-sitl.md#从-studio-启动)

Earlier Studio trials ended after one orbit. The CLI still supports that QGC regression with `--route local`. [Earlier Studio controls](docs/images/kestrel-e-qgc/studio-entry.png) · [QGC captures](docs/images/kestrel-e-qgc/qgc-mission.jpg) · [Bevy replay](docs/images/kestrel-e-qgc/bevy-replay.jpg)

## X500 closed-loop QGroundControl comparison

[Historical Zurich comparison: Continuous Orbit Box60, QGC screenshots and curves](reports/x500-qgc-orbit/README.md)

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

4. **Verify**: check that PX4 receives `HIL_SENSOR`, `HIL_GPS` and
   `HIL_STATE_QUATERNION` and that KestrelSim receives `HIL_ACTUATOR_CONTROLS`
   from PX4. The native HUD labels the configured input mode `HIL | EXTERNAL`
   even before a connection is established. The actuator messages supply the
   `ARMED` or `DISARMED` state. `GROUND` indicates contact in the dynamics model.

5. Connect your ground station (QGroundControl, etc.) to PX4's own GCS link,
   **not** to the `hil_tcp` port above - that port is reserved for the
   HIL sensor/actuator exchange with the autopilot itself.

### Current HIL telemetry rates

At a 4 ms physics step, the [Saanich flights](reports/sitl-091/README.md#同批-release-与锁步)
used the following nominal rates in simulation time:

| Message | X500 | Kestrel-E |
| --- | ---: | ---: |
| `HIL_SENSOR` | 250 Hz | 250 Hz |
| `HIL_GPS` | 30 Hz | 10 Hz |
| `HIL_STATE_QUATERNION` | 200 Hz average | 200 Hz average |

PX4 requested message 115 every 5,000 µs. Both bridges send the latest sample
on the first tick that reaches each deadline, so the gaps are 4 or 8 ms.
The default truth rate is 10 Hz until requested. X500 uses `hil_tcp.gz_navsat`;
the generic HIL configuration uses a 5 Hz GPS fallback when both that option
and the sensor model are off. In Direct mode, `HEARTBEAT`, `SYS_STATUS` and
`HOME_POSITION` go over UDP at 1 Hz. The HIL TCP link carries no vehicle heartbeat.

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
tick while paused, `F11` toggles borderless fullscreen, `Esc` quits, `H`
shows or hides the HUD, and `T` toggles the 3D flight-path trail.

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
- **[Studio](docs/studio.en.md)** lets you manage multiple aircraft, preview and export JSON drafts, check your environment, and run simulations.
- **CSV monitoring** displays live tracks, per-aircraft statistics, and model or EKF overlays directly in Studio. No browser or web server is needed.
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
|  |- config_gui.py         # Studio launcher and configuration checks
|  |- setup_env.py          # environment check & one-click setup
|  |- fetch_scene.py        # generate terrain (DEM + imagery) around a home coordinate
|  |- smoke_test.py         # headless regression check (arming/liftoff/rate-stability)
|  |- kestrel.py            # unified developer CLI entry point
|  `- *_template.html       # console / editor / 3D view templates
|- monitor/
|  |- monitor_gui.py        # Studio CSV launcher and offline export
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

Configuration reference, custom JSBSim models, Studio,
direct-mode/Demo/PX4 parameters, HIL pairing, headless tooling and
monitoring are documented in the manual:
**[English](docs/manual/en/README.md)** | **[中文](docs/manual/README.md)**.

- [01 · Getting started](docs/manual/en/01-getting-started.md) - environment, build, first flight, troubleshooting
- [02 · Configuration](docs/manual/en/02-configuration.md) - config loading rules, all fields, environment variables, validation
- [03 · Custom JSBSim models](docs/manual/en/03-custom-jsbsim-model.md) - dynamics model paths and the fcs/* interface, visual STL mesh
- [04 · Studio](docs/manual/en/04-web-console.md) - native launch, fleet management, project files and interactive plots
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
