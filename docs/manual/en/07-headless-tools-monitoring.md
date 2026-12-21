# 07 · Headless runs, smoke tests, unified entry point and data monitoring

*(中文版：[../07-headless-tools-monitoring.md](../07-headless-tools-monitoring.md))*

## Headless runner `kestrel_headless`

```powershell
kestrel_headless [--config PATH] [--duration SECS] [--realtime]
```

- `--config`: config file. Default resolution order: `KESTREL_SIM_CONFIG`
  environment variable -> `config/kestrel_sim.json` relative to the current
  directory -> the same path under the manifest directory (fallback, with the
  reason printed to stderr). If neither exists, the error lists both candidate
  absolute paths.
- `--duration`: simulated duration in seconds; omit to run until Ctrl-C.
- `--realtime`: pace to the wall clock (the same real-time cadence as the
  windowed build; use this for HIL integration). By default it runs as fast as
  possible, which suits batch/regression runs.

At startup it prints every `KESTREL_SIM_CONFIG` / `FLIGHT_SIM_PYTHON` /
`FLIGHT_SIM_BRIDGE` variable that is set, one per line (`env override: ...`),
making path problems easy to diagnose. The CSV log path and column definitions
match the windowed build (see monitoring below) and are controlled by the
config's `log_csv`.

## Smoke test `tools/smoke_test.py`

It does not build anything - build first:

```powershell
cargo build --release --bin kestrel_headless
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
```

The script runs a headless simulation with a temporary config copy (logs go to
a temp directory, leaving the repository config/logs untouched) and asserts:
the vehicle did arm, did leave the ground, and over the last `--tail-seconds`
(default 15 s) the standard deviations of `p_rps`/`q_rps`/`r_rps` are all at or
below `--max-rate-std` (default 0.5 rad/s). A rate std above the threshold is
treated as a suspected rate-loop limit cycle, reported per axis, with exit code
1; all passing gives exit code 0. CI (`.github/workflows/ci.yml`) uses exactly
this to guard the anti-oscillation regression after the PX4 port.

## Unified entry point `tools/kestrel.py`

A pure forwarding layer (arguments pass through to the underlying script or
`cargo`, exit codes propagate):

```powershell
python tools/kestrel.py setup            # setup_env.py --setup venv terrain build
python tools/kestrel.py terrain          # fetch_scene.py
python tools/kestrel.py build [args]     # cargo build --release [args]
python tools/kestrel.py run [args]       # cargo run --release --bin kestrel-sim [args]
python tools/kestrel.py headless [args]  # cargo run --release --bin kestrel_headless -- [args]
python tools/kestrel.py smoke [args]     # tools/smoke_test.py [args]
python tools/kestrel.py monitor <csv> [args]
python tools/kestrel.py config-gui [args]
```

An unknown subcommand exits with code 2; no subcommand prints help and exits
with code 1.

## Data monitoring and reports

```powershell
python monitor/monitor_gui.py logs/kestrel_sim.csv                              # generate a self-contained HTML report and open it
python monitor/monitor_gui.py logs/kestrel_sim.csv --out report.html --no-open  # write the given file only, no browser
python monitor/monitor_gui.py logs/kestrel_sim.csv --live --port 8765           # local HTTP live dashboard, page polls the CSV
```

The dashboard shows: stat cards (rows, duration, max altitude, path length,
airborne/armed time, max speed, climb/descent extremes), an N/E ground track
(ground vs airborne), altitude and groundspeed time series, the latest sample,
mode distribution and log metadata. Any compatible CSV can also be dragged onto
the page and parsed locally (nothing is uploaded). The web console can generate
it in one click too: the report action on the third main-page card ->
`/report/` (see [04](04-web-console.md)).

CSV columns (one row per vehicle per logging period, defined in `src/sim.rs`):

```
time_s,vehicle,lat_deg,lon_deg,alt_msl_m,alt_rel_m,pos_n_m,pos_e_m,pos_d_m,
vn_mps,ve_mps,vd_mps,roll_deg,pitch_deg,yaw_deg,p_rps,q_rps,r_rps,
airspeed_mps,throttle,on_ground,armed,mode,act0,act1,act2,act3
```

## Environment-check CLI

```powershell
python tools/setup_env.py --check                       # check only, change nothing
python tools/setup_env.py --setup venv terrain build    # run the named actions as needed
python tools/setup_env.py --all                         # run every action in dependency order
```

Checks cover: Python interpreter, `.venv`, JSBSim library, Rust toolchain,
executables, terrain assets, aircraft model, config validation, logs and
reports. Via the unified entry point this is `python tools/kestrel.py setup`.
