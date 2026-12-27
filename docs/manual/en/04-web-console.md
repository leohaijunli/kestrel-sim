# 04 · Web console (GUI) guide

*(中文版：[../04-web-console.md](../04-web-console.md))*

The GUI is a zero-dependency Python HTTP server (`tools/config_gui.py`,
standard library only) plus two embedded frontend templates
(`tools/control_template.html`, `tools/config_gui_template.html`). The same
pages handle config editing, starting/stopping the simulation, and live
monitoring.

## Launch

```powershell
python tools/config_gui.py                          # default config, http://127.0.0.1:8768/, opens a browser
python tools/config_gui.py path/to/config.json      # edit a different config file
python tools/config_gui.py --no-open                # do not open a browser
python tools/config_gui.py --check                  # validate the config and exit
python tools/config_gui.py --host 0.0.0.0 --port 0  # bind address; port 0 = pick a free port
python tools/kestrel.py config-gui                  # via the unified entry point (see 07)
```

Options: positional `config` (default `config/kestrel_sim.json`), `--host`
(default `127.0.0.1`), `--port` (default `8768`), `--no-open`, `--check`.

## Main page `/`: four cards

1. **Simulation run**: start/stop the local `kestrel-sim` process with the
   editor's current config (binary lookup order: `KESTREL_SIM_BIN` ->
   `target/release` -> `target/debug`); shows PID, run state, logs and console
   output (written to `logs/kestrel_sim_console.log`). On start, the current
   config is written to `logs/run_config.json` and passed to the child via
   `KESTREL_SIM_CONFIG`.
2. **Environment**: runs `tools/setup_env.py` checks (Python, `.venv`, JSBSim,
   Rust toolchain, executables, terrain assets, aircraft model, config, logs);
   supports one-click `venv + terrain + build` setup.
3. **Data monitor**: embedded `/monitor/` live dashboard following
   `logs/kestrel_sim.csv`; generate and open a report (`POST /api/report` ->
   `/report/`).
4. **3D view**: shows the latest screenshot (debug builds capture at 12 s/16 s);
   open it in a standalone popup at `/view/` (refreshed every 3 s while
   running).

## Config editor `/editor/`

Sections, top to bottom:

| Section | Contents |
| --- | --- |
| Simulation | `dt`, home lat/lon/altitude, constant wind, CSV log path, snapshot UDP |
| Vehicle & HIL | name, sysid/compid, UDP bind, `input_mode`, `demo_mission`, HIL encoding/channel map/failsafe, HIL TCP server bind, initial state |
| JSBSim FDM | model, control mapping, engine start, ground clearance, optional JSBSim paths, `init_properties` row editor (see [03](03-custom-jsbsim-model.md)) |
| Multirotor autopilot | PX4 `MPC_*` / `MC_*` parameters grouped by control loop (cross-reference in [05](05-direct-mode.md)), each group resettable |
| Fixed-wing autopilot | `fw_*` guidance/control gains, resettable |
| Sensors | IMU/barometer/magnetometer/GPS error-model parameters |
| JSON preview | live serialization of the current config (exactly what would be saved) |

The left panel lists the vehicles: **Add** (up to 16), **Duplicate**, **Remove**
(the last vehicle cannot be removed); a summary card shows the selected
vehicle's name, system IDs, input mode, FDM model/control mapping, ground
clearance, sensors, autopilot type and HIL TCP bind.

Editing workflow:

- Every change is re-validated automatically (debounced ~350 ms) against the
  same rules as `crates/config/src/config.rs::validate`; the badge shows `VALID` or
  `N issues`, and errors are listed in a banner. The server validates on save
  too, rejecting invalid configs with per-error messages.
- **Save** (button or `Ctrl+S`): after validation it writes atomically (temp
  file + rename) and reports the path and byte count.
- **Conflict detection**: if the file changed on disk since it was loaded
  (revision mismatch), the save is rejected - reload before saving so nobody
  else's edits are overwritten.
- **Download**: downloads the current JSON to your browser's download folder
  without writing the file on disk.
- **Reset**: each section has its own "reset to defaults" button;
  **Reset all to defaults** resets the whole editor to the built-in defaults.

## Routes and APIs

| Path | Purpose |
| --- | --- |
| `/`, `/index.html`, `/control.html` | main page (four cards) |
| `/editor/` | visual config editor |
| `/view/` | standalone 3D-view popup |
| `/monitor/`, `/api/monitor` | live data dashboard and its JSON endpoint |
| `/report/`, `/report/monitor_report.html` | generated `logs/monitor_report.html` |
| `/api/config` (GET/POST) | read / validate / save config (POST with revision performs conflict detection) |
| `/api/validate` (POST) | validate only |
| `/api/env/check`, `/api/env/setup`, `/api/env/setup/status` | environment checks and background setup task |
| `/api/run/status`, `/api/run/start`, `/api/run/stop`, `/api/run/logs`, `/api/run/screenshot` | local simulator process control |
| `/api/report` (POST) | generate `logs/monitor_report.html` from the current CSV |
| `/api/health` | health check (returns the config file path) |

The run directory defaults to the repository root (logs under `logs/`);
override it with `KESTREL_RUN_DIR`. Related environment variables are listed in
the table in [02](02-configuration.md).
