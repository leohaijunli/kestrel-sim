# KestrelSim Studio user guide

**v1.0 Alpha · Pre-release preview** · [中文](studio.md) · [Manual](manual/en/README.md) · [Gazebo comparison](../reports/kestrel-e-return/README.md)

Studio is the native desktop editor and flight review tool. Start with **Overview** to edit a project, **PX4 SITL** to fly a simulated mission, or **Logs and replay** to inspect a recording. You can review an existing flight without starting PX4 or QGroundControl (QGC).

## Open your first project

From the repository root with stable Rust installed, run these commands.

```sh
cargo build --locked -p kestrel-sim --bins
cargo run --locked -p kestrel-studio -- config/kestrel_sim.json
```

The first command builds the simulators. You can skip it for editing alone. Keep Studio and the simulator in the same build profile. For release builds, add `--release` to both commands. Studio uses software rendering. Running the flight model requires the JSBSim Python environment described in [Getting started](manual/en/01-getting-started.md).

Use the language button in the toolbar to switch to English. Studio stores the selection in `studio-language.txt` in the user data directory. Set `KESTREL_STUDIO_LANG=en` or `zh` to override it at startup. Project values, telemetry and external program logs retain their original text.

1. Open a JSON file from **File** or drag it into Studio. Without an argument, Studio checks `KESTREL_SIM_CONFIG` before using the default project.
2. In **Overview**, check the selected aircraft, home position and pending changes. Fix the first validation error before launching. Use the local environment check under **Simulation** to inspect runtime dependencies separately.
3. Set position in north, east, down (NED) coordinates. A start 10 m above the origin has a down component of −10 m. A 0.004 s physics step gives 250 Hz. Resolution, MSAA, shadows and headless mode are session options.
4. Save with **Ctrl+S**. **Save and launch** writes the selected project. Changes saved during a flight take effect on the next launch.

**Protect your edits.** If another application changes the file, Studio blocks an overwrite. Preview and export your validated draft to a different filename before reloading from disk. Export keeps the current project open and leaves external CAD files in place. Recheck relative paths if the destination changes. Discarding edits restores the last loaded or saved state for all aircraft.

## Aircraft, sensors and weather

- **Fleet.** Stop the session before editing the fleet. Add an F450, duplicate an aircraft or remove one. Standard projects support 1–16 vehicles. Rail and powered fixed-wing projects use one. A duplicate receives a new name, system ID and independent ports. Set a separate starting position yourself.
- **Model.** Choose the source units before importing an STL. The mesh uses forward, left and up axes. It controls appearance. Use the JSBSim model check to read mass, centre of gravity and inertia. Verify writable initialization properties on a separately loaded model.
- **Physics workbench.** For F450, X500 and IronMan650 projects, inspect the frame, payloads, motors and thrust directions. Use forward, right and down body coordinates for mass properties. Exclude separately entered payloads from empty mass. Load the generated model and check the readback before saving. These presets include estimated parameters.
- **Sensors and control.** Try one change at a time, such as accelerometer bias. Group resets affect the whole group even when search filters hide fields. Studio edits the built-in controller. Manage external PX4 parameters in QGC.
- **Weather.** Start in calm air. The gust model uses a 12 s northward sinusoid. Turbulence uses seeded noise. Visibility and rain affect rendering. Rain adds no aerodynamic load.

A MAVLink initial-state import takes a single snapshot. Forward a trusted telemetry copy to a free local UDP port, select the source IDs and check the origin, freshness and sensor health. Preview the state before applying it to the draft. Explicit NED velocity takes precedence over initial airspeed. The snapshot initializes the next run and does not continuously correct it.

## PX4 SITL

**Disconnect real flight hardware before starting.** Use Linux for PX4 SITL. The Windows portable launcher runs PX4, simulation and Linux QGC inside WSL 2. Use absolute Linux paths there. For a Linux source build, activate the simulation Python environment and adjust the example paths below.

```sh
cargo build --locked --release -p kestrel-sim --bins
cargo build --locked --release -p kestrel-wing-hil
export FLIGHT_SIM_PYTHON="$(command -v python)"
export PX4_BUILD="$HOME/PX4-Autopilot/build/px4_sitl_default"
export QGC_EXECUTABLE="$HOME/QGroundControl.AppImage"
cargo run --locked --release -p kestrel-studio -- config/powered.json
```

| Mode | What Studio starts | What stays running after Stop |
| --- | --- | --- |
| Managed QGC | Simulator, PX4 and QGC | External processes only |
| Existing QGC | Simulator and PX4 | Your existing QGC on UDP 14550 |
| External PX4, read-only | A telemetry listener, normally on 127.0.0.1:14551 | External simulator, PX4 and QGC |

1. Choose the aircraft and connection mode. Check **Home and mission**. X500 uses Saanich unless you choose project Home. Kestrel-E uses the rail, Home and airframe in a powered project, otherwise the fixed-wing preset.
2. Run **Check setup**. Read the current blocker and next step at the top. When ready, save and launch. Wait for preflight checks to pass with the simulated aircraft disarmed.
3. Copy the generated plan path. In QGC **Plan**, open that exact file, verify Home and the route, then upload. Check the mission acknowledgement in Studio.
4. In QGC **Fly**, hold **Start Mission**. Check for an arm request, acknowledgement, armed heartbeat and actuator feedback. Let the flight finish and wait for the report after disarm.

| Aircraft | Plan | What to watch |
| --- | --- | --- |
| X500, airframe 4001 | `X500-Box60.plan`, 31 items | The default helper flies a continuous orbit, resumes the rectangle and returns to launch. |
| Kestrel-E, airframe 1032 | `Kestrel-E.plan`, 8 items | Launch follows mission readback and arming. The westbound return ends in a planned LAND item. |

![Kestrel-E mission in QGroundControl](../reports/sitl-091/kestrel-e-qgc-route.jpg)

### Troubleshooting

| Symptom | Check first |
| --- | --- |
| Port or library conflict | Inspect `session.json` and `sitl.log`. Select existing QGC if already running. Build the wing library in the same profile. |
| Missing heartbeat | Check processes, UDP forwarding and debugger state. The heartbeat timeout is 3 s. |
| EKF not ready | Inspect GPS quality, sensor health and recent estimator status. Keep PX4 preflight checks enabled. |
| Mission uploaded, aircraft stationary | Verify the selected vehicle, route, Start Mission command, ACK and armed heartbeat. Compare recent status text with `px.log`. |
| Waiting for actuator feedback | Inspect TCP 4560, `sim.log` and `px.log`. An expired same-frame wait stops the armed simulation. |

Expand diagnostics for timestamps and historical logs. For debugging, pause at a step boundary before suspending PX4. Resume PX4 first, then advance one 4 ms step or resume the simulation. In read-only mode the first valid PX4 1/1 heartbeat locks the sender. Restart listening to change sources. A one-way copy cannot verify the complete HIL exchange.

## Review a flight

Open the session under `logs/<project>/<run>/`. The archive pairs `flight.csv` with the saved `config.json`. For offline ULog analysis, install `python/requirements-fw-sitl.txt` in the local interpreter selected by `FLIGHT_SIM_PYTHON`.

| Task | Input | Output |
| --- | --- | --- |
| Inspect a trace | Completed or growing CSV with `time_s` or `elapsed_s` | Per-aircraft statistics, a north-up track and linked charts |
| Compare motor inputs | Quadrotor PX4 `.ulg` | `replay.csv`, model snapshot and error summary |
| Review an entire flight | Run directory with ULog and simulation truth, plus `metrics.json` for fixed wing | `aligned_50hz.csv`, estimator errors and mission evidence |

**CSV monitor.** Drop in a CSV or select the archived flight. Auto-refresh checks for complete rows once per second while the page is open. Hover to inspect the nearest plotted sample, scroll to zoom at the pointer, drag to pan and right-click to reset. Both plots share time in seconds. Delta is orange minus blue. Angular differences wrap to ±180°. Long traces may be downsampled for display. Statistics use all valid rows.

**Open-loop comparison.** Inspect the flight segment before running. Times are relative to the ULog start, including the start and excluding the end. Confirm the model and local origin. F450 requires project physics. Record the interval and reset period with your result.

- Log-driven mode supplies the recorded state each frame and scores only computed quantities.
- Continuous mode initializes once and shows accumulated drift.
- Segmented mode resets from the log every second by default. Reset samples are excluded from state error statistics.

Find the results under `analysis/analysis-*` in the project log directory. Check `summary.json` for incomplete evidence. Keep it with the CSV so the viewer can distinguish PWM microseconds from normalized commands.

## Replay and export

Use Space to pause, the arrow keys to seek five seconds and Home to restart. Replay reads the archive without connecting to PX4. It uses recorded weather and the current camera draft.

![Four-camera Director in Studio](captures/Studio-12.jpg)

Director stores four camera presets and a timeline. Set the first cut at zero seconds. Use **G** to toggle the four-camera monitor, click a view for a temporary override and press Enter to return to automatic cuts. F1–F6 select standard views. F7 cycles views, F8–F10 select custom or fixed shots and F12 selects the crane shot. Preview low passes because the camera does not check for terrain or tree collisions.

Install FFmpeg, choose an unused output name and substitute your own recording directory.

```sh
python tools/native_video.py demo.mp4 --binary target/release/kestrel-sim --config recording/config.json --replay recording/flight.csv --start 20 --seconds 30 --speed 1 --fps 30 --shot auto --clean
```

For resumable exports, provide `--frames frames/movie1` on the first run and add `--resume` with the same inputs after interruption. Keep the scene and models unchanged.

[Configuration reference](manual/en/02-configuration.md) · [PX4 and HIL](manual/en/06-hil-px4.md) · [Model and imagery credits](../THIRD_PARTY_LICENSES.md)
