"""Local Linux PX4 SITL developer launcher. No benchmark patches required."""
import argparse
import importlib
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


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


def check(args):
    build = args.px4.expanduser().resolve()
    if (build / "build").is_dir() and not (build / "bin/px4").exists():
        build /= "build/px4_sitl_default"
    args.px4 = build
    for name in ("jsbsim", "numpy", "pymavlink.dialects.v20.common", "pyulog"):
        importlib.import_module(name)
    print("Python", sys.executable, "PX4", build)
    rc = build / "etc/init.d-posix/px4-rc.mavlinksim"
    if not rc.is_file():
        raise ValueError(f"Missing {rc}. Pass --px4 /path/to/build/px4_sitl_default")
    airframe = "4001" if args.model == "x500" else "1032"
    if not any((rc.parent / "airframes").glob(f"{airframe}_*")):
        raise ValueError(f"Missing airframe {airframe} for {args.model}")
    binaries = [build / "bin/px4", build / "bin/px4-simulator_mavlink"]
    if args.model == "x500":
        binaries.append(args.sim)
    elif not args.library.is_file():
        raise ValueError(f"Missing {args.library}. Build kestrel-wing-hil first")
    if args.qgc:
        args.qgc = args.qgc.expanduser().resolve()
        binaries.append(args.qgc)
    for exe in binaries:
        if not exe.is_file() or not os.access(exe, os.X_OK):
            raise ValueError(f"Missing executable {exe}")
        deps = subprocess.run(["ldd", exe], capture_output=True, text=True)
        for line in deps.stdout.splitlines():
            if "not found" in line:
                raise ValueError(f"{exe}: {line.strip()}")
    ports = [4560, 14580, 18570, 14540 if args.model == "kestrel-e" else 14562]
    if args.qgc:
        ports.append(14550)
    for port in ports:
        with socket.socket(type=socket.SOCK_STREAM if port == 4560 else socket.SOCK_DGRAM) as sock:
            if port == 4560:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(("127.0.0.1", port))
            except OSError as exc:
                raise ValueError(f"Port {port}: {exc}") from exc
    version = build / "src/lib/version/build_git_version.h"
    tags = [l for l in version.read_text().splitlines() if l.startswith(
        ("#define PX4_GIT_VERSION_STR ", "#define PX4_GIT_TAG_STR "))]
    if not any('"v1.18.' in tag for tag in tags):
        print("Warning: expected a PX4 v1.18.x build", file=sys.stderr)
    print(*tags, sep="\n")
    print("OK", args.model, flush=True)
    return tags


def x500(args, out):
    from prepare_px4_118 import x500_params
    build = args.px4
    etc = out / "etc"
    shutil.copytree(build / "etc", etc)
    rc = etc / "init.d-posix/px4-rc.mavlinksim"
    rc.write_text(rc.read_text().replace("EKF2_MULTI_IMU 3", "EKF2_MULTI_IMU 0")
                  .replace("SENS_IMU_MODE 0", "SENS_IMU_MODE 1"))
    env = dict(os.environ, PX4_SYS_AUTOSTART="4001", PX4_SIMULATOR="mavlink",
               PATH=str(build / "bin") + os.pathsep + os.environ["PATH"],
               FLIGHT_SIM_BRIDGE=str(ROOT / "python/jsbsim_bridge.py"),
               FLIGHT_SIM_PYTHON=sys.executable)
    env.update({"PX4_PARAM_" + k: str(v) for k, v in x500_params().items()})
    (out / "logs").mkdir()
    config = json.loads((ROOT / "config/x500_px4_gps.json").read_text())
    if args.home_from:
        config["home"] = read_home(args.home_from)
    config_path = out / "x500.json"
    config_path.write_text(json.dumps(config, indent=2))
    plan = out / "X500-Box60.plan"
    plan.write_text(json.dumps(box_plan(config["home"]), indent=2, allow_nan=False))
    print("QGC plan:", plan, flush=True)
    cmd = [args.sim, "--config", config_path, "--realtime"]
    if args.duration:
        cmd.extend(["--duration", str(args.duration)])
    children = []

    def start(command, name, environment):
        with (out / name).open("w") as log:
            proc = subprocess.Popen(command, cwd=out, env=environment,
                                    stdout=log, stderr=subprocess.STDOUT)
        children.append(proc)
        return proc

    try:
        sim = start(cmd, "sim.log", env)
        px = start([build / "bin/px4", "-d", etc], "px.log", env)
        if args.qgc:
            start([args.qgc], "qgc.log", os.environ)
        deadline = time.monotonic() + 45
        ready = False
        while sim.poll() is None:
            if not ready:
                log = (out / "px.log").read_text(errors="replace")
                if "Simulator connected" in log and "Startup script returned successfully" in log:
                    ready = True
                    print("PX4 connected. Check arming status in QGC.", flush=True)
                elif time.monotonic() > deadline:
                    raise RuntimeError(f"PX4 startup timed out. See {out}/px.log")
            if px.poll() is not None:
                raise RuntimeError(f"PX4 exited. See {out}/px.log")
            time.sleep(0.2)
        if sim.returncode or not ready:
            raise RuntimeError(f"Startup or runtime failure. See {out}/sim.log and px.log")
    finally:
        for proc in reversed(children):
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def read_home(path):
    data = json.loads(path.read_text())
    home = data.get("home", {}) if isinstance(data, dict) else {}
    if not isinstance(home, dict) or not all(
        type(home.get(k)) in (float, int) and math.isfinite(home[k])
        for k in ("lat_deg", "lon_deg", "alt_msl")
    ) or abs(home["lat_deg"]) >= 90 or abs(home["lon_deg"]) > 180:
        raise ValueError(f"Invalid project home in {path}")
    return home


def main(command, argv):
    parser = argparse.ArgumentParser(prog=f"kestrel.py {command}")
    parser.add_argument("model", choices=["x500", "kestrel-e"])
    parser.add_argument("--px4", type=Path, default=os.getenv("PX4_BUILD"))
    parser.add_argument("--home-from", type=Path, help="Use home from a Studio project")
    parser.add_argument("--profile", choices=["debug", "release"], default="release")
    parser.add_argument("--debug-control", action="store_true", help="Enable frame stepping via run directory")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--duration", type=int, help="X500 simulation seconds")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--qgc", type=Path)
    mode.add_argument("--headless", action="store_true")
    args = parser.parse_args(argv)
    if not args.px4:
        parser.error("Set PX4_BUILD or pass --px4 BUILD")
    if args.duration is not None and (args.model != "x500" or args.duration <= 0):
        parser.error("--duration requires x500 and positive seconds")
    binaries = Path(os.getenv("CARGO_TARGET_DIR", ROOT / "target")).resolve() / args.profile
    args.sim = binaries / "kestrel_headless"
    args.library = Path(os.getenv("KESTREL_WING_HIL", binaries / "libkestrel_wing_hil.so")).resolve()
    try:
        if args.home_from:
            args.home_from = args.home_from.resolve()
            print("Home", read_home(args.home_from))
        tags = check(args)
        if command == "doctor":
            return 0
        out = (args.out or ROOT / "logs" / args.model / str(time.time_ns())).resolve()
        out.mkdir(parents=True)
        if args.debug_control:
            os.environ["KESTREL_DEBUG_DIR"] = str(out)
        print("Run", out, flush=True)
        (out / "launch.json").write_text(json.dumps(dict(vars(args), version=tags),
                                                    default=str, indent=2))
        if args.model == "x500":
            x500(args, out)
        else:
            cmd = [sys.executable, "-u", ROOT / "python/fw_sitl.py", args.px4, out / "flight"]
            if args.home_from:
                config = json.loads((ROOT / "config/powered.json").read_text())
                config["home"] = read_home(args.home_from)
                cfg = out / "powered.json"
                cfg.write_text(json.dumps(config, indent=2))
                cmd.extend(["--config", cfg])
            if args.qgc:
                cmd.extend(["--qgc", args.qgc])
            subprocess.run(cmd, check=True, env=dict(os.environ, KESTREL_WING_HIL=str(args.library)))
            report = subprocess.check_output([sys.executable, ROOT / "python/fw_metrics.py", out / "flight"])
            (out / "metrics.json").write_bytes(report)
        return 0
    except KeyboardInterrupt:
        return 130
    except (ImportError, ValueError, OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"{command}: {exc}", file=sys.stderr)
        return 1
