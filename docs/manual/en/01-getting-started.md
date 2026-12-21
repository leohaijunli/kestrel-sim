# 01 · Getting started: environment, build and first flight

*(中文版：[../01-getting-started.md](../01-getting-started.md))*

## Requirements

- A Rust toolchain (stable);
- Python 3 with `jsbsim` installed in the project's `.venv` (the JSBSim
  bridge process is launched with that interpreter). Check with
  `python tools/setup_env.py --check`, or configure everything at once with
  `--all` (see [07](07-headless-tools-monitoring.md));
- Terrain assets: startup fails if `assets/terrain/terrain_albedo.png`,
  `terrain_height.png` or `terrain_meta.json` is missing. Generate them for
  the configured `home` with
  `python tools/fetch_scene.py --config config/kestrel_sim.json`;
- `assets/environment/*.ktx2` (IBL environment maps) are not shipped with the
  repository. When absent, the renderer falls back to a directional light plus
  ambient light and only logs a notice - nothing breaks.

## Build

```powershell
cargo build --release                        # windowed + headless
cargo build --release --bin kestrel_headless # headless only
cargo build -j 1 --bin kestrel-sim           # debug build (auto-screenshot and other debug features are debug-only)
```

Windows debug links occasionally fail with
`LNK1318: Unexpected PDB error; LIMIT (12)` (oversized debug PDBs): kill any
leftover `mspdbsrv` process, delete `target\debug\deps\*.pdb` and
`incremental`, then retry - or build with
`$env:CARGO_PROFILE_DEV_DEBUG="0"`. Watch disk space: `target\debug` can grow
to tens of GB, and a full system drive makes linking/compilation fail with
misleading errors, so check free space first.

## First flight (the default config flies itself)

The repository's default `config/kestrel_sim.json` uses
`input_mode = "direct"` plus `demo_mission = "sweep"`:

```powershell
.\target\release\kestrel-sim.exe
```

About a second after launch the vehicle arms itself and performs: takeoff to
20 m -> loiter circle -> five lawnmower sweep legs -> return, descend, land and
disarm. No external program is needed at any point. In the window, `T` toggles
the 3D flight-path trail (HUD trail), and `Esc` or the top-right × quits. The
bottom-left inset is the downward belly camera; the trail and its ground
projection are drawn only in the main 3D view and never appear in the camera
image.

## Headless smoke test (no window)

```powershell
cargo build --release --bin kestrel_headless
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
# expected output: SMOKE TEST PASSED
```

Or run the headless binary directly:
`.\target\release\kestrel_headless.exe --config config/kestrel_sim.json --duration 90`
(flags and path fallback rules are in
[07](07-headless-tools-monitoring.md)).

## Launching from the GUI

```powershell
python tools/config_gui.py   # opens http://127.0.0.1:8768/ in a browser
```

Click **Start** on the main page's Simulation run card to launch with the
current config; details in [04](04-web-console.md).

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| `JSBSim bridge exited before handshake` | `.venv` is missing or its interpreter has no `jsbsim` package. The log prints `no project .venv python found (tried: ...)` with the fix; alternatively point `FLIGHT_SIM_PYTHON` at an interpreter that has jsbsim. |
| `failed to load config ... The system cannot find the file` | Look at the config-path line in the startup log: the windowed build prints `resolved config path: <absolute>`, the headless build prints `using config ...` or a fallback explanation. Passing an absolute path via `--config` or `KESTREL_SIM_CONFIG` is the most reliable option. |
| Port already in use (4560 / 14560) | Another instance is still running (a second window, or a process that did not exit). Stop the old instance first; `netstat -ano \| findstr :4560` finds the owning PID. |
| Linker error `LNK1318` | See the PDB cleanup steps in "Build" above. |
| Terrain fails to load / all black | Make sure the three files under `assets/terrain/` exist; if not, rerun `fetch_scene.py` (it downloads imagery and elevation for the current `home`). |
| Strange failures caused by low disk space | Check free space first. WSL virtual disks and old build artifacts (`target\debug\*.pdb`, `incremental`) are usually the biggest consumers; confirm they are regenerable before deleting. |
