"""Local Linux PX4 SITL developer launcher. No benchmark patches required."""
import argparse
import ctypes
import importlib
import json
import math
import mmap
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from sitl_runtime import RELAY, X500_MOTOR_LOG_HZ, prepare_px4, relay_rc, terminate


def default_project():
    if os.getenv("KESTREL_USER_DIR"):
        saved = Path(os.environ["KESTREL_USER_DIR"]) / "config/powered.json"
        if saved.is_file():
            return saved
    return ROOT / "config/powered.json"


def logs_root():
    if os.getenv("KESTREL_LOG_DIR"):
        return Path(os.environ["KESTREL_LOG_DIR"])
    if os.getenv("KESTREL_USER_DIR"):
        return Path(os.environ["KESTREL_USER_DIR"]) / "logs"
    if (ROOT / "Cargo.toml").is_file():
        return ROOT / "logs"
    return Path(os.getenv("XDG_DATA_HOME", Path.home() / ".local/share")) / "kestrel-sim/logs"


class Session:
    """Lifecycle data for Studio; telemetry is published separately by Rust."""
    def __init__(self, out, args):
        self.out = out
        self.data = dict(model=args.model, python=sys.executable, instance=0, system_id=1,
                         airframe=4001 if args.model == "x500" else 1032,
                         qgc="managed" if args.qgc else "external")

    def update(self, **values):
        self.data.update(values)
        tmp = self.out / "session.tmp"
        tmp.write_text(json.dumps(self.data, ensure_ascii=False, indent=2))
        tmp.replace(self.out / "session.json")


def port_available(port):
    with socket.socket(type=socket.SOCK_STREAM if port == 4560 else socket.SOCK_DGRAM) as sock:
        if port == 4560:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            addr = "0.0.0.0" if port in (13030, 14280, 14550, 14580, 18570) else "127.0.0.1"
            sock.bind((addr, port))
        except OSError as exc:
            raise ValueError(f"Port {port} ({'TCP' if port == 4560 else 'UDP'}): {exc}") from exc


def libraries(path, wrapper=False):
    if wrapper:
        with path.open('rb') as file:
            if file.read(2) == b'#!':  # e.g. QGC AppRun sets its own LD_LIBRARY_PATH
                print(f"Wrapper {path}: see qgc.log for runtime dependencies")
                return
    deps = subprocess.run(["ldd", path], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                          env=dict(os.environ, LC_ALL="C"))
    output = deps.stdout
    for line in output.splitlines():
        if "not found" in line or "cannot open shared object" in line:
            raise ValueError(f"{path}: {line.strip()}")
    if getattr(deps, 'returncode', 0) and 'statically linked' not in output:
        raise ValueError(f"ldd {path}: {output.strip()}")


def stamp_mode(exe):
    # A capability hint, not verification of mixer sample provenance.
    if exe.stat().st_size:
        with exe.open('rb') as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as data:
            if data.find(b'KESTREL_SOURCE_STAMP\0') >= 0:
                return 'source_requested' if 'KESTREL_SOURCE_STAMP' in os.environ else 'source_off'
    return 'publication'


def check_wing_project(path):
    from powered import validate
    from rail import Rail

    data = json.loads(path.read_text(encoding='utf-8-sig'))
    try:
        vehicle, = data['vehicles']
        if (data['dt'] != .004 or data['wind_ned_mps'] != [0, 0, 0]
                or vehicle['fdm']['model'] != 'KestrelE' or vehicle['fdm']['control'] != 'fixed_wing'
                or data.get('fw_aero', 'linear') not in ('linear', 'nonlinear')
                or data.get('fw_substeps', 1) not in (1, 2, 4, 8)):
            raise ValueError('Expected one Kestrel-E, 250 Hz, still air and supported aerodynamics')
        validate(data['powered'])
        Rail(**data['rail']).solve(data['powered']['mass_kg'])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'Invalid Kestrel-E project {path}: {exc}') from exc


def box_plan(home):
    from px4_box60 import route
    lat, lon = home["lat_deg"], home["lon_deg"]
    items = []
    for entry in route(lat, lon):
        _, _, seq, frame, cmd, _, auto, a, b, c, yaw, x, y, z = entry
        items.append(dict(type="SimpleItem", autoContinue=bool(auto), command=cmd,
                          doJumpId=seq + 1, frame=frame, Altitude=z, AltitudeMode=1,
                          AMSLAltAboveTerrain=None,
                          params=[a, b, c, None if math.isnan(yaw) else yaw, x / 1e7, y / 1e7, z]))
    return dict(fileType="Plan", groundStation="QGroundControl", version=1,
                mission=dict(version=2, firmwareType=12, vehicleType=2, cruiseSpeed=5,
                             hoverSpeed=5, plannedHomePosition=[lat, lon, home["alt_msl"] + .24],
                             items=items), geoFence=dict(version=2, circles=[], polygons=[]),
                rallyPoints=dict(version=2, points=[]))


def check(args, session=None):
    build = args.px4.expanduser().resolve()
    if (build / "build").is_dir() and not (build / "bin/px4").exists():
        build /= "build/px4_sitl_default"
    args.px4 = build
    if session:
        session.update(stage="python", build=str(build))
    check_dependencies()
    print("Python", sys.executable, "PX4", build)
    if getattr(args, 'wing_project', None):
        if session:
            session.update(stage='project')
        check_wing_project(args.wing_project)
    if session:
        session.update(stage="px4")
    rc = build / "etc/init.d-posix/px4-rc.mavlinksim"
    if not rc.is_file():
        raise ValueError(f"Missing {rc}. Pass --px4 /path/to/build/px4_sitl_default")
    airframe = "4001" if args.model == "x500" else "1032"
    if not any((rc.parent / "airframes").glob(f"{airframe}_*")):
        raise ValueError(f"Missing airframe {airframe} for {args.model}")
    modules = ['simulator_mavlink']
    if getattr(args, 'continuous_orbit', False):
        modules.extend(['commander', 'listener', 'param'])
    if getattr(args, 'diagnostics', False):
        relay_rc(rc.with_name('px4-rc.mavlink'))
        modules.extend(['mavlink', 'commander', 'ekf2', 'control_allocator', 'navigator'])
        if args.model == 'x500':
            modules.extend(['mc_pos_control', 'mc_att_control', 'mc_rate_control'])
        else:
            modules.extend(['fw_mode_manager', 'fw_att_control', 'fw_rate_control', 'fw_lat_lon_control'])
    binaries = [build / "bin/px4", *(build / f"bin/px4-{name}" for name in modules)]
    if args.model == "x500":
        binaries.append(args.sim)
    if args.qgc:
        args.qgc = args.qgc.expanduser().resolve()
        binaries.append(args.qgc)
    for exe in binaries:
        if not exe.is_file() or not os.access(exe, os.X_OK):
            raise ValueError(f"Missing executable {exe}")
    version = build / "src/lib/version/build_git_version.h"
    tags = [l for l in version.read_text().splitlines() if l.startswith(
        ("#define PX4_GIT_VERSION_STR ", "#define PX4_GIT_TAG_STR "))]
    info = {line.split()[1]: line.split('"')[1] for line in tags if line.count('"') >= 2}
    if not info.get('PX4_GIT_TAG_STR', '').startswith('v1.18.'):
        if session:
            raise ValueError(f"Expected a PX4 v1.18.x build: {version}")
        print("Warning: expected a PX4 v1.18.x build", file=sys.stderr)
    print(*tags, sep="\n")
    args.stamp = stamp_mode(build / "bin/px4")
    print(f"Clock: {args.stamp} (source verification requires a patched build and trace)")
    if getattr(args, "require_source_stamp", False) and args.stamp != "source_requested":
        raise ValueError("Source-stamp mode requires patched PX4 and KESTREL_SOURCE_STAMP=1")
    if session:
        session.update(stage='libraries', version=info.get('PX4_GIT_TAG_STR'),
                       commit=info.get('PX4_GIT_VERSION_STR'), stamp=args.stamp)
    # The POSIX module entry points are normally symlinks to one binary.
    for exe in dict.fromkeys(p.resolve() for p in binaries):
        libraries(exe, exe == args.qgc)
    if args.model == "kestrel-e":
        if not args.library.is_file():
            raise ValueError(f"Missing {args.library}. Build kestrel-wing-hil first")
        libraries(args.library)
        if session:
            lib = ctypes.CDLL(str(args.library))
            for name in ('ks_open', 'ks_exchange', 'ks_close'):
                if not hasattr(lib, name):
                    raise ValueError(f'{args.library}: missing symbol {name}')
    ports = [4560, 14580, 18570, 14280, 13030, 14540 if args.model == "kestrel-e" else 14562]
    if getattr(args, 'continuous_orbit', False):
        ports.append(14540)
    if args.qgc:
        ports.append(14550)
    if getattr(args, 'diagnostics', False):
        ports.append(RELAY)
    if session:
        session.update(stage="ports", ports=ports)
    for port in ports:
        port_available(port)
    if session:
        session.update(stage="checked")
    print("OK", args.model, flush=True)
    return tags


def check_dependencies():
    for name in ("jsbsim", "numpy", "pymavlink.dialects.v20.common", "pyulog"):
        try:
            importlib.import_module(name)
        except ImportError as exc:
            raise ImportError(f"{name}: {exc}. Use quickstart --check to prepare Python dependencies.") from exc


def x500(args, out, session=None):
    from prepare_px4_118 import x500_params
    build = args.px4
    env = dict(os.environ, PX4_SYS_AUTOSTART="4001", PX4_SIMULATOR="mavlink",
               PATH=str(build / "bin") + os.pathsep + os.environ["PATH"],
               FLIGHT_SIM_BRIDGE=str(ROOT / "python/jsbsim_bridge.py"),
               FLIGHT_SIM_PYTHON=sys.executable)
    env.update({"PX4_PARAM_" + k: str(v) for k, v in x500_params().items()})
    if args.debug_control:
        env['KESTREL_DEBUG_DIR'] = str(out)
    if session:
        env.update(KESTREL_SITL_DIAGNOSTICS=str(out), KESTREL_STUDIO_PIPE="1")
    etc = prepare_px4(build, out, env)
    (out / "logs").mkdir()
    config = json.loads((ROOT / "config/x500_px4_gps.json").read_text())
    config["home"] = args.home
    config_path = out / ("config.json" if args.studio_pipe else "x500.json")
    config["log_csv"] = str(out / ("flight.csv" if args.studio_pipe else "logs/x500_gps.csv"))
    config_path.write_text(json.dumps(config, indent=2))
    plan = out / "X500-Box60.plan"
    plan.write_text(json.dumps(box_plan(config["home"]), indent=2, allow_nan=False))
    print("QGC plan:", plan, flush=True)
    print("Waiting for QGC: upload this 31-item plan, then select Start Mission in Fly."
          if args.qgc or args.external_qgc else "Waiting for external mission control. No automatic arm.", flush=True)
    cmd = [args.sim, "--config", config_path, "--realtime"]
    if args.duration:
        cmd.extend(["--duration", str(args.duration)])
    sim = px = None
    try:
        sim = start(cmd, out, "sim.log", env, pipe=bool(session))
        px = start([build / "bin/px4", "-d", etc], out, "px.log", env)
        supervise(args, out, session, sim, px, env)
    finally:
        if px:
            terminate(px)
        if sim:
            stop_sim(sim, out)


def start(cmd, cwd, name, env, pipe=False):
    with (cwd / name).open("a") as log:
        return subprocess.Popen(cmd, cwd=cwd, env=env, stdin=subprocess.PIPE if pipe else subprocess.DEVNULL,
                                stdout=log, stderr=subprocess.STDOUT)


def stop_sim(sim, out):
    if sim.stdin:
        sim.stdin.close()
        if sim.poll() is None:
            (out / 'stop').touch()
            try:
                sim.wait(timeout=10)  # let the fixed-wing host reap its own PX4
            except subprocess.TimeoutExpired:
                pass
    terminate(sim)


def check_stop(args, delay):
    if args.studio_pipe:
        if (args.out / "studio-stop").exists():
            raise KeyboardInterrupt
        if select.select([sys.stdin], [], [], delay)[0]:
            raise KeyboardInterrupt
    elif delay:
        time.sleep(delay)


def supervise(args, out, session, sim, px=None, env=None):
    """Manage owned processes by handle. External QGC is never signalled."""
    base = out if px or args.studio_pipe else out / 'flight'
    qgc = None
    orbit = None
    orbit_status = None
    landed_at = None
    try:
        if args.qgc:
            qgc = start([args.qgc], out, 'qgc.log', os.environ)
        if session:
            session.update(stage='starting', sim_pid=sim.pid, px_pid=px.pid if px else None,
                           qgc_pid=qgc.pid if qgc else None)
        remaining = 45
        last = time.monotonic()
        ready = False
        while sim.poll() is None:
            check_stop(args, 0.2)
            if px and px.poll() is not None:
                raise RuntimeError(f"PX4 exited. See {out}/px.log")
            if px and ready and (getattr(args, "continuous_orbit", False) or getattr(args, "finish_on_land", False)):
                log = (out / "px.log").read_text(errors="replace")
                landed = "Disarmed by landing" in log
                if args.continuous_orbit and not landed and orbit is None and "Takeoff detected" in log:
                    cfg = out / ("config.json" if args.studio_pipe else "x500.json")
                    orbit = start([sys.executable, "-u", ROOT / "tools/x500_perf/continuous_orbit.py",
                                   "--run-dir", out, "--home-from", cfg, "--verify-box60"],
                                  out, "orbit.log", env)
                    orbit_status = "checking"
                    if session:
                        session.update(orbit=orbit_status)
                if orbit and orbit_status == "checking" and orbit.poll() is not None:
                    orbit_status = "failed" if orbit.returncode else "complete"
                    print(f"Orbit {orbit_status}. See {out}/orbit.log", flush=True)
                    if session:
                        session.update(orbit=orbit_status)
                    if orbit.returncode:
                        message = f"Orbit helper failed. See {out}/orbit.log"
                        if getattr(args, "headless", False):
                            raise RuntimeError(message)
                        print(message + " Check flight mode and take control in QGC.", flush=True)
                        if session:
                            session.update(orbit_error=message)
                if landed and args.finish_on_land:
                    landed_at = landed_at or time.monotonic()
                    if time.monotonic() - landed_at >= 4:
                        return
            if not ready:
                now = time.monotonic()
                if not (out / 'paused').exists():
                    remaining -= now - last
                last = now
                path = base / 'px.log'
                log = path.read_text(errors="replace") if path.exists() else ''
                if "Simulator connected" in log and "Startup script returned successfully" in log:
                    ready = True
                    if session:
                        pid = px.pid if px else int((base / 'px4.pid').read_text())
                        session.update(stage="running", px_pid=pid)
                    print("PX4 connected. Check arming status in QGC.", flush=True)
                elif remaining < 0:
                    raise RuntimeError(f"PX4 startup timed out. See {path}")
            if session and args.qgc:
                if qgc and qgc.poll() is not None:
                    session.update(qgc_pid=None, qgc_error=f'QGC exited ({qgc.returncode}). See qgc.log')
                    qgc = None
                if (out / 'restart-qgc').exists():
                    (out / 'restart-qgc').unlink()
                    try:
                        path = out / 'diagnostics.json'
                        if not ready or not can_restart(path):
                            raise ValueError('Restart requires a live, disarmed PX4 and HIL')
                        if qgc:
                            terminate(qgc)
                            qgc = None
                        port_available(14550)
                        qgc = start([args.qgc], out, 'qgc.log', os.environ)
                        session.update(qgc_pid=qgc.pid, qgc_error=None)
                    except (OSError, ValueError) as exc:
                        session.update(qgc_pid=qgc.pid if qgc else None, qgc_error=str(exc))
        if sim.returncode or not ready:
            raise RuntimeError(f"Simulator exit {sim.returncode}. See {out}/sim.log and {base}/px.log")
    finally:
        if orbit:
            terminate(orbit)
        if qgc:
            terminate(qgc)


def can_restart(path):
    # The Rust observer checks both disarmed states, live actuator replies
    # and any pending ARM request. Fail closed on old or missing snapshots.
    with path.open() as snapshot:
        age = time.time() - os.fstat(snapshot.fileno()).st_mtime
        diag = json.load(snapshot)
    return (0 <= age <= 2 and isinstance(diag, dict) and diag.get('monitor_only') is False
            and diag.get('qgc_restart_allowed') is True)


def read_home(path):
    data = json.loads(path.read_text(encoding='utf-8-sig'))
    home = data.get("home", {}) if isinstance(data, dict) else {}
    if not isinstance(home, dict) or not all(
        type(home.get(k)) in (float, int) and math.isfinite(home[k])
        for k in ("lat_deg", "lon_deg", "alt_msl")
    ) or abs(home["lat_deg"]) >= 90 or abs(home["lon_deg"]) > 180:
        raise ValueError(f"Invalid project home in {path}")
    return home


def wing(args, out, session):
    base = out if args.studio_pipe else out / "flight"
    cmd = [sys.executable, "-u", ROOT / "python/fw_sitl.py", args.px4, base, "--route", args.route]
    env = dict(os.environ, KESTREL_WING_HIL=str(args.library))
    if args.debug_control:
        env['KESTREL_DEBUG_DIR'] = str(out)
    if args.wing_project:
        cmd.extend(["--config", args.wing_project])
    elif args.home_from:
        config = json.loads((ROOT / "config/powered.json").read_text())
        config["home"] = args.home
        cfg = out / "powered.json"
        cfg.write_text(json.dumps(config, indent=2))
        cmd.extend(["--config", cfg])
    if session:
        # The parent owns QGC in both airframes. The wing host can only
        # read back the mission, never upload or request mission start.
        if base != out:
            base.mkdir()
        env['KESTREL_SITL_DIAGNOSTICS'] = str(out)
        sim = start([*cmd, '--studio-pipe', '--external-qgc'], out, 'sim.log', env, pipe=True)
        try:
            supervise(args, out, session, sim)
        finally:
            stop_sim(sim, out)
    else:
        if args.qgc:
            cmd.extend(["--qgc", args.qgc])
        if args.external_qgc:
            cmd.append('--external-qgc')
        subprocess.run(cmd, check=True, env=env)
    report = subprocess.check_output([sys.executable, ROOT / "python/fw_metrics.py", base])
    (out / "metrics.json").write_bytes(report)


def open_session(args, out):
    if args.studio_pipe:
        # Studio has reserved the archive and opened its log before spawn.
        if (out / "studio-stop").exists():
            raise KeyboardInterrupt
        for entry in out.iterdir():
            if entry.name not in ('sitl.log', 'home.json', 'config.json') and not entry.match('vehicle-*.stl'):
                raise ValueError(f'Expected a new Studio archive: {entry}')
        if args.model == 'x500' and (out / 'config.json').exists():
            raise ValueError(f'X500 archive already contains config.json: {out}')
    else:
        out.mkdir(parents=True)
    print('Diagnostics', out, flush=True)
    return Session(out, args)


def select_mode(args):
    """A bare invocation checks setup. Only explicit automation may arm SITL."""
    if not (args.headless or args.external_qgc or args.qgc or getattr(args, "runs", None)):
        if os.getenv("QGC_EXECUTABLE"):
            args.qgc = Path(os.environ["QGC_EXECUTABLE"])
        else:
            print("Check only. Use --external-qgc or --qgc APP for manual control, "
                  "or --headless for an automated SITL flight.", flush=True)
            return "check"
    return "manual" if args.qgc or args.external_qgc else "auto"


def main(command, argv):
    parser = argparse.ArgumentParser(prog=f"kestrel.py {command}")
    parser.add_argument("model", choices=["x500", "kestrel-e"])
    parser.add_argument("--px4", type=Path, default=os.getenv("PX4_BUILD"))
    project = parser.add_mutually_exclusive_group()
    project.add_argument("--home-from", type=Path, help="Use home from a Studio project")
    project.add_argument("--wing-project", type=Path, help="Use the full powered Kestrel-E project")
    parser.add_argument("--diagnostics", action="store_true", help="Enable the local GCS relay and JSON diagnostics")
    parser.add_argument("--studio-pipe", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--profile", choices=["debug", "release"], default="release")
    parser.add_argument("--debug-control", action="store_true", help="Enable frame stepping via run directory")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--duration", type=int, help="X500 simulation seconds")
    parser.add_argument("--require-source-stamp", action="store_true",
                        help="Require PX4 source timestamp instrumentation enabled")
    parser.add_argument("--continuous-orbit", action=argparse.BooleanOptionalAction, default=None,
                        help="Assist verified Box60 after takeoff (default with QGC)")
    parser.add_argument("--finish-on-land", action=argparse.BooleanOptionalAction, default=None,
                        help="Finish X500 and export a report after landing (default with QGC)")
    parser.add_argument("--route", choices=["landing", "local", "east", "north"],
                        help="Kestrel-E: landing (default) or an orbit-only regression")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--qgc", type=Path)
    mode.add_argument("--external-qgc", action="store_true", help="Wait for an existing QGC to upload and start")
    mode.add_argument("--headless", action="store_true", help="Automatically fly one local SITL mission, including simulated arming")
    args = parser.parse_args(argv)
    if args.model != "x500" and (args.continuous_orbit or args.finish_on_land):
        parser.error("Orbit and finish-on-land options require x500")
    if command == "sitl" and not args.diagnostics and select_mode(args) == "check":
        command = "doctor"
    for name in ("continuous_orbit", "finish_on_land"):
        if getattr(args, name) is None:
            setattr(args, name, bool(args.model == "x500" and (args.qgc or args.external_qgc or args.headless)))
    if args.model == "x500" and not args.home_from:
        args.home_from = default_project()
    elif args.model == "kestrel-e" and not (args.home_from or args.wing_project) and default_project() != ROOT / "config/powered.json":
        args.home_from = default_project()
    if not args.px4:
        args.px4 = Path.home() / "PX4-Autopilot"
    if args.studio_pipe and not (args.out and args.diagnostics):
        parser.error("--studio-pipe requires --diagnostics and a reserved --out directory")
    if args.wing_project and args.model != 'kestrel-e':
        parser.error("--wing-project requires kestrel-e")
    if command == 'sitl' and args.diagnostics and not (args.qgc or args.external_qgc):
        parser.error("--diagnostics requires --qgc or --external-qgc for manual mission control")
    if args.duration is not None and (args.model != "x500" or args.duration <= 0):
        parser.error("--duration requires x500 and positive seconds")
    if args.route and args.model != "kestrel-e":
        parser.error("--route requires kestrel-e")
    if args.model == "kestrel-e" and args.route is None:
        args.route = "landing"
    if command == "sitl" and args.model == "x500" and args.headless:
        if not args.continuous_orbit or not args.finish_on_land or args.duration or args.debug_control:
            parser.error("Automated Box60 runs through landing. Use --external-qgc for manual settings.")
        from repeat_flights import main as repeat
        flags = ["--px4", str(args.px4), "--home-from", str(args.home_from),
                 "--profile", args.profile, "--runs", "1"]
        if args.out:
            flags.extend(["--out", str(args.out)])
        if args.require_source_stamp:
            flags.append("--require-source-stamp")
        return repeat(flags)
    bin_override = os.getenv("KESTREL_BIN_DIR")
    if bin_override:
        binaries = Path(bin_override).expanduser().resolve()
    elif (ROOT / "bin" / "kestrel_headless").is_file() and not (
        Path(os.getenv("CARGO_TARGET_DIR", ROOT / "target")).resolve() / args.profile / "kestrel_headless"
    ).is_file():
        binaries = ROOT / "bin"
    else:
        binaries = Path(os.getenv("CARGO_TARGET_DIR", ROOT / "target")).resolve() / args.profile
    args.sim = binaries / "kestrel_headless"
    lib_candidates = [
        Path(os.getenv("KESTREL_WING_HIL")) if os.getenv("KESTREL_WING_HIL") else None,
        binaries / "libkestrel_wing_hil.so",
        ROOT / "lib" / "libkestrel_wing_hil.so",
    ]
    args.library = next((p.resolve() for p in lib_candidates if p and p.is_file()), (binaries / "libkestrel_wing_hil.so").resolve())
    out = (args.out or logs_root() / args.model / str(time.time_ns())).resolve()
    session = None
    try:
        if args.diagnostics:
            session = open_session(args, out)
            session.update(stage='project')
        if args.wing_project:
            args.wing_project = args.wing_project.resolve()
            print('Kestrel-E project', args.wing_project, 'Home', read_home(args.wing_project))
        if args.home_from:
            args.home_from = args.home_from.resolve()
        args.home = read_home(args.home_from or args.wing_project or default_project())
        print("Home", args.home)
        if session:
            session.update(home=args.home)
        tags = check(args, session)
        check_stop(args, 0)
        if command == "doctor":
            return 0
        if not session:
            out.mkdir(parents=True)
        print("Run", out, flush=True)
        if args.model == 'x500':
            args.motor_log_hz = X500_MOTOR_LOG_HZ
        (out / "launch.json").write_text(json.dumps(dict(vars(args), version=tags),
                                                    default=str, indent=2))
        if args.model == "x500":
            x500(args, out, session)
        else:
            wing(args, out, session)
        if args.finish_on_land or args.model == "kestrel-e":
            from flight_report import generate
            if session:
                session.update(stage="report")
            report = generate(out, out, native=True) if args.studio_pipe else generate(out, out)
            if report["issues"]:
                raise RuntimeError("Review flight report: " + ", ".join(report["issues"]))
        if session:
            session.update(stage='finished')
        return 0
    except KeyboardInterrupt:
        if session:
            session.update(stage='stopped')
        return 130
    except (ImportError, ValueError, OSError, RuntimeError, KeyError, IndexError, subprocess.SubprocessError) as exc:
        print(f"{command}: {exc}", file=sys.stderr)
        if session:
            session.update(error=str(exc))
        return 1
