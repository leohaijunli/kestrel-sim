# KestrelSim Manual

**v1.0 Alpha · Pre-release preview** · [中文版](../README.md) · [Studio guide](../../studio.en.md) · [Gazebo comparison](../../../reports/kestrel-e-return/README.md)

This manual is split by topic into several files, managed from this index.
For the project overview and feature summary see the repository root
[`README.md`](../../../README.md) (English) and
[`README.zh.md`](../../../README.zh.md) (Chinese). The code is the source of
truth: if the manual and the code disagree, trust the code - and please open
an issue so the manual can be fixed.

## Quick start (30 seconds)

```powershell
# 1. Build (on a fresh checkout run the environment check / one-click setup first, see 01-getting-started.md)
cargo build --release

# 2. Windowed mode: the default config arms and flies the whole demo automatically
.\target\release\kestrel-sim.exe

# 3. Or verify headlessly (90 s of simulation)
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90

# 4. Open the Studio desktop application
cargo build --release --locked -p kestrel-studio
python tools/kestrel.py config-gui
```

## Chapters

| File | Contents | For |
| --- | --- | --- |
| [01-getting-started.md](01-getting-started.md) | requirements, build, first flight, headless smoke test, troubleshooting | first-time users |
| [02-configuration.md](02-configuration.md) | config loading rules, every field, environment variables, validation | before changing any parameter |
| [03-custom-jsbsim-model.md](03-custom-jsbsim-model.md) | swapping the JSBSim dynamics model and the visual STL mesh | custom airframes |
| [04-web-console.md](04-web-console.md) | Studio, project files, fleet editing and interactive charts | configure/launch/monitor graphically |
| [05-direct-mode.md](05-direct-mode.md) | built-in autopilot modes, demo mission, PX4 parameter cross-reference, Rhai script overrides | flying without an external autopilot |
| [06-hil-px4.md](06-hil-px4.md) | HIL protocol and encodings, PX4 SITL pairing, verified flight case | external autopilot / PX4 integration |
| [07-headless-tools-monitoring.md](07-headless-tools-monitoring.md) | headless runner, smoke test, unified CLI entry point, data monitoring and reports, environment-check CLI | scripting and regression testing |

## Suggested reading paths

- **Just want to fly once**: [01](01-getting-started.md) then run the
  windowed build - the default config flies the complete demo mission with no
  external programs.
- **Swapping the airframe**: [02](02-configuration.md) then
  [03](03-custom-jsbsim-model.md); for the graphical workflow use the editor
  described in [04](04-web-console.md).
- **Connecting PX4**: [06](06-hil-px4.md) (includes the verified SITL flight
  from 2026-12-21).
- **Regression/automation**: [07](07-headless-tools-monitoring.md).

## Related documents

- [Test record (2026-12-21)](../../test-report-2026-12-21.md): the eight
  DX-patch tests, PX4 control-stack regression numbers, and the PX4 SITL HIL
  flight results.
- [Third-party licenses](../../../THIRD_PARTY_LICENSES.md): terrain imagery
  and elevation-data sources and their usage terms.
- Repository root `README.md` / `README.zh.md`: project overview, quick
  starts, directory layout, terrain and licensing notes (detailed reference
  material now lives in this manual).
