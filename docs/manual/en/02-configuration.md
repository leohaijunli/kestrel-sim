# 02 · Configuration reference

*(中文版：[../02-configuration.md](../02-configuration.md))*

The config file lives at `config/kestrel_sim.json` by default. Every field has
a built-in default and omitted fields are filled in automatically (old field
names are ignored), but keeping the complete file as your baseline is
recommended.

## Loading rules (which file is actually read)

| Binary | Priority (first match wins) | Startup log |
| --- | --- | --- |
| Windowed `kestrel-sim` | `KESTREL_SIM_CONFIG` -> existing path relative to the current directory -> user config directory (`KESTREL_USER_DIR/config/`) -> install root (`KESTREL_HOME` or ancestor search from the executable; compile-time `CARGO_MANIFEST_DIR` only as a last-resort dev-tree fallback) | `resolved config path: <absolute>`, plus one `env override: ...` line per environment variable that is set |
| Headless `kestrel_headless` | `--config` -> `KESTREL_SIM_CONFIG` -> current-directory relative path -> user config directory -> install root (same dev-tree `CARGO_MANIFEST_DIR` fallback) | `using config ...` or the fallback reason; if no candidate exists, the error lists the candidates |
| Studio `kestrel-studio` | first argument -> `KESTREL_SIM_CONFIG` -> `kestrel_sim.json` in the user config directory (if present) -> `config/kestrel_sim.json` under the install root | the editor shows the opened project file; SITL run directories go under the user log directory |

Prebuilt release bundles (see the [deployment guide](../../deployment.md)) no
longer require a source checkout or `CARGO_MANIFEST_DIR`: read-only install
resources live under `KESTREL_HOME`, while user-writable configs, logs and
caches default to `~/.local/share/kestrel-sim` on Linux or
`%LOCALAPPDATA%\KestrelSim` on Windows. Override them individually with
`KESTREL_USER_DIR`, `KESTREL_LOG_DIR`, and `KESTREL_CACHE_DIR`.

When the simulation is launched from the web console, the currently edited
config is written to `logs/run_config.json` in the run directory and passed to
the child process via `KESTREL_SIM_CONFIG` (see
[04](04-web-console.md)). Config changes only take effect after restarting the
simulation process (there is no hot reload).

CLI validation: `python tools/config_gui.py --check [config-file]` validates
and exits.

## Top-level fields

| Field | Meaning |
| --- | --- |
| `dt` | fixed simulation timestep (seconds), default `0.004` (250 Hz), valid range 0.0005-0.05 |
| `home` | geographic anchor of the local NED origin: `lat_deg` / `lon_deg` / `alt_msl` |
| `wind_ned_mps` | constant wind vector (NED, m/s) |
| `log_csv` | CSV log path (relative to the run directory); empty/null disables logging |
| `snapshot_udp` | optional JSON state-snapshot UDP target (e.g. `127.0.0.1:14600`) |
| `vehicles[]` | 1..16 vehicles, each with its own MAVLink endpoint and system ID |

## Per-vehicle fields

| Field | Meaning |
| --- | --- |
| `name` | vehicle name (default `kestrel_quad`), used in logs; must be unique |
| `sysid` / `compid` | MAVLink system / component ID; `sysid` must be unique in 1..=254, `compid` non-zero |
| `udp_bind` | UDP MAVLink endpoint bound by this vehicle (default `127.0.0.1:14560`); must be unique across vehicles (port 0 picks any free port, useful for tests) |
| `input_mode` | `hil`: actuator commands come from an external autopilot over HIL; `direct`: the built-in autopilot drives the vehicle through MAVLink mission/attitude/position commands |
| `demo_mission` | optional; `"sweep"` enables the built-in direct-mode demo (auto-arm, takeoff -> circle -> sweep -> return/land); only effective with `input_mode = "direct"` |
| `hil_encoding` | HIL actuator channel decoding: `unit` (0..1), `signed` (throttle 0..1, control surfaces -1..1), `centered` (all channels -1..1, throttle centered); omitted means the airframe default (multirotor `unit`, fixed-wing `signed`) |
| `hil_channels` | optional map from FDM channel index to external `controls[]` index (e.g. `[4,5,6,7]`); omitted means identity |
| `hil_failsafe_timeout_s` | if no HIL command arrives for this long, actuator outputs are zeroed; `0` disables the check |
| `hil_tcp` | optional HIL MAVLink TCP server (`{ "bind": "0.0.0.0:4560" }`); only valid with `input_mode = "hil"`; the external autopilot connects as a TCP client |
| `initial` | initial position `pos_ned` (NED, relative to home), attitude `roll_deg/pitch_deg/yaw_deg`, `vel_ned` (optional) or `airspeed_mps` |
| `autopilot` | built-in autopilot parameter overrides (direct mode). Multirotor fields reuse PX4 v1.18 parameter names and defaults (cross-reference in [05](05-direct-mode.md)); fixed-wing uses `fw_*` fields |
| `script_path` | optional Rhai script executed every step in direct mode; see [05](05-direct-mode.md) |
| `sensors` | high-fidelity sensor error models (IMU/barometer/magnetometer/GPS); with `enabled: false` the legacy HIL stream is used (recommended off when pairing with an external autopilot - PX4 is sensitive to sensor errors, see [06](06-hil-px4.md)) |
| `fdm` | JSBSim dynamics model configuration, see [03](03-custom-jsbsim-model.md) |

## Validation rules (matching `crates/config/src/config.rs`)

- `dt`, home latitude/longitude, wind vector and initial state must be finite
  and in range;
- `sysid` unique (1..=254), `compid` non-zero, vehicle names unique,
  `udp_bind` and `hil_tcp.bind` ports must not collide (except 0);
- `hil_tcp` may only appear with `input_mode = "hil"` and must be a valid
  `IP:port` literal;
- key autopilot limits/gains must be finite and positive, the tilt limit must
  be in (0°, 90°), `mpc_thr_hover` in (0, 1), and fixed-wing
  `fw_cruise_airspeed_mps` greater than `fw_min_airspeed`;
- the JSBSim model name must be non-empty and `init_properties` values must be
  finite.

The web editor runs the same rules in the background before saving (see
[04](04-web-console.md)); invalid configs are rejected before anything is
written to disk.

## Environment variables

| Variable | Applies to | Meaning |
| --- | --- | --- |
| `KESTREL_HOME` | whole workspace / release scripts | read-only install root (`config/`, `python/`, `tools/`, `assets/`, ...); when unset, discovered from the executable directory upward |
| `KESTREL_USER_DIR` | whole workspace / release scripts | user-writable root; defaults to `$XDG_DATA_HOME/kestrel-sim` or `$HOME/.local/share/kestrel-sim` on Linux and `%LOCALAPPDATA%\KestrelSim` on Windows |
| `KESTREL_LOG_DIR` | simulator / Studio / SITL scripts / `monitor_gui.py` | logs and flight archives; defaults to `$KESTREL_USER_DIR/logs` (`logs/` in a source checkout) |
| `KESTREL_CACHE_DIR` | simulator / sector and terrain caches | writable tile and sector cache; defaults to `$KESTREL_USER_DIR/cache` (`assets/_cache/` in a source checkout) |
| `KESTREL_ASSETS_DIR` | windowed simulator / Studio | alternative `assets/` directory; defaults to `$KESTREL_HOME/assets` |
| `KESTREL_BIN_DIR` | release launcher / Studio SITL | prebuilt binary directory (normally `bin/` under the install root) |
| `KESTREL_WING_HIL` | fixed-wing SITL | path to `libkestrel_wing_hil.so` (Linux bundles: `lib/libkestrel_wing_hil.so`) |
| `KESTREL_SIM_CONFIG` | windowed / headless / GUI-launched child process | config file to load |
| `KESTREL_SIM_BIN` | web console | simulator executable to launch (when omitted, `target/release` then `target/debug` are searched) |
| `KESTREL_RUN_DIR` | web console | run directory (logs live in its `logs/` subdirectory), defaults to the repo root |
| `KESTREL_ALBEDO` | windowed | override the terrain albedo image file name (default `terrain_albedo.png`) |
| `FLIGHT_SIM_BRIDGE` | simulator | override the JSBSim bridge script path (default `python/jsbsim_bridge.py` under the install root) |
| `FLIGHT_SIM_PYTHON` | simulator / SITL | Python interpreter used to launch the JSBSim bridge and SITL scripts (must have the `jsbsim` package) |

At startup the windowed build prints every variable above that is set, one per
line (`env override: NAME=value`), which makes "why didn't my config change
take effect?" easy to diagnose.
