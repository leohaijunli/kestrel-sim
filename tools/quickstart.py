"""First flight on Linux or Windows + WSL2. A local PX4 build is required."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

from sitl import ROOT, default_project, logs_root, read_home, select_mode

ENTRY = ROOT / "tools/kestrel.py"


def windows(argv, distro):
    if not shutil.which("wsl.exe"):
        raise RuntimeError("WSL unavailable. Install WSL2 with Ubuntu 24.04.")
    wsl = ["wsl.exe", "-d", distro, "--exec"]
    def probe(*cmd):
        p = subprocess.run(wsl + list(cmd), capture_output=True, timeout=35)
        msg = (p.stdout + p.stderr).replace(b"\0", b"").decode("utf-8", "replace").strip()
        if p.returncode:
            raise RuntimeError(f"WSL {distro}: {msg}. Check wsl.exe -l -v and KESTREL_WSL_DISTRO.")
        return p.stdout.decode("utf-8").strip()
    kernel = probe("uname", "-r")
    if "microsoft-standard" not in kernel.lower() and "wsl2" not in kernel.lower():
        raise RuntimeError(f"Expected a WSL2 kernel, got {kernel}")
    print(f"WSL2 {distro}, kernel {kernel}", flush=True)
    def translate(path):
        value = probe("wslpath", "-a", str(path))
        if not value.startswith("/"):
            raise RuntimeError(f"Failed to map {path} into {distro}")
        return value
    forwarded = []
    for item in argv:
        key, sep, value = item.rpartition("=")
        if len(value) >= 3 and value[1] == ":" and value[2] in "\\/":
            value = translate(value)
        forwarded.append(key + sep + value)
    if not any(x == "--px4" or x.startswith("--px4=") for x in argv) and os.getenv("PX4_BUILD"):
        build = os.environ["PX4_BUILD"]
        forwarded += ["--px4", translate(build) if Path(build).drive else build]
    if (os.getenv("QGC_EXECUTABLE") and not any(
            x.split("=", 1)[0] in ("--headless", "--runs", "--external-qgc", "--qgc") for x in argv)):
        forwarded += ["--qgc", os.environ["QGC_EXECUTABLE"]]
    if (ROOT / "wsl/run.sh").is_file():
        cmd = ["bash", translate(ROOT / "wsl/run.sh")]
    else:
        cmd = ["python3", translate(ENTRY)]
    return subprocess.call(wsl + cmd + ["quickstart", *forwarded])


def ensure_runtime(model):
    """Install dependencies in a dedicated environment only. Never modify system Python."""
    venv = Path(os.getenv("XDG_DATA_HOME", Path.home() / ".local/share")) / "kestrel-sim/.venv-px4"
    if os.getenv("KESTREL_USER_DIR"):
        venv = Path(os.environ["KESTREL_USER_DIR"]) / ".venv-px4"
    elif (ROOT / "Cargo.toml").exists() and "microsoft" not in os.uname().release.lower():
        venv = ROOT / "target/venv-px4"
    py = venv / "bin/python"
    deps = ROOT / "python/requirements-fw-sitl.txt"
    verify = ("import jsbsim, numpy, pymavlink, pyulog, importlib.metadata as md, sys;"
              "sys.exit(not all(md.version(k)==v for k,v in "
              "(l.strip().split('==') for l in open(sys.argv[1]) if '==' in l)))")
    def ready(exe):
        return exe.is_file() and subprocess.run([exe, "-c", verify, deps],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    if ready(Path(sys.executable)):
        py = Path(sys.executable)
    elif not ready(py):
        if not py.exists():
            subprocess.run([sys.executable, "-m", "venv", venv], check=True)
        subprocess.run([py, "-m", "pip", "install", "-r", deps], check=True)
        if not ready(py):
            raise RuntimeError(f"Dependency import failed for {py}. Check {deps}.")
    binary = "kestrel_headless" if model == "x500" else "libkestrel_wing_hil.so"
    if (ROOT / "Cargo.toml").exists() and not os.getenv("KESTREL_BIN_DIR"):
        if "microsoft" in os.uname().release.lower():
            os.environ.setdefault("CARGO_TARGET_DIR", str(Path.home() / ".cache/kestrel-sim/wsl-target"))
        if not shutil.which("cargo"):
            raise RuntimeError("Source build requires Rust. Alternatively run the prebuilt Linux bundle.")
        target = ["--no-default-features", "-p", "kestrel-sim", "--bin", binary] if model == "x500" else ["-p", "kestrel-wing-hil"]
        subprocess.run(["cargo", "build", "--locked", "--release", *target], cwd=ROOT, check=True)
    return py


def main(argv):
    started = time.monotonic()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", nargs="?", default="x500", choices=["x500", "kestrel-e"])
    parser.add_argument("--px4", type=Path, default=os.getenv("PX4_BUILD"))
    parser.add_argument("--home-from", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--distro", default=os.getenv("KESTREL_WSL_DISTRO", "Ubuntu-24.04"))
    parser.add_argument("--check", action="store_true", help="Prepare dependencies and check only, no flight")
    parser.add_argument("--runs", type=int, help="Automated X500 trials (use 20 for repeatability)")
    parser.add_argument("--studio-run", help=argparse.SUPPRESS)
    parser.add_argument("--continuous-orbit", action=argparse.BooleanOptionalAction, default=None,
                        help=argparse.SUPPRESS)
    parser.add_argument("--require-source-stamp", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--qgc", type=Path, help="Launch a Linux QGC executable in the SITL environment")
    mode.add_argument("--external-qgc", action="store_true", help="Use existing QGC on UDP 14550")
    mode.add_argument("--headless", action="store_true", help="Run one automated simulated flight (includes simulated arming)")
    args = parser.parse_args(argv)
    if args.continuous_orbit is not None and not args.studio_run:
        parser.error("Set orbit options via sitl x500 --external-qgc")
    if args.studio_run and (not (args.qgc or args.external_qgc) or args.out or args.home_from):
        parser.error("Studio requires manual QGC and an exclusive run directory")
    if args.runs is not None and (args.runs < 1 or args.model != "x500" or args.qgc or args.external_qgc):
        parser.error("--runs requires a positive count and automated X500")
    try:
        if sys.platform == "win32":
            return windows(argv, args.distro)
        if sys.platform != "linux":
            raise RuntimeError("PX4 launch requires Linux or Windows with WSL2")
        if sys.version_info < (3, 12):
            raise RuntimeError("Run quickstart with Python 3.12+ and the matching venv package")
        build = (args.px4 or Path.home() / "PX4-Autopilot").expanduser().resolve()
        if not (build / "bin/px4").is_file():
            build /= "build/px4_sitl_default"
        if not (build / "bin/px4").is_file():
            raise RuntimeError(f"Missing {build}/bin/px4. Pass --px4 with an existing Linux PX4 1.18 build.")
        if select_mode(args) == "check":
            args.check = True
        qgc = args.qgc
        if qgc and (qgc.suffix.lower() == ".exe" or not os.access(qgc.expanduser(), os.X_OK)):
            raise RuntimeError("Use a Linux QGC executable, or --external-qgc for an existing local connection")
        if args.studio_run:
            if "wsl2" not in os.uname().release.lower() and "microsoft-standard" not in os.uname().release.lower():
                raise RuntimeError("Windows Studio requires WSL2")
            mapped = subprocess.check_output(["wslpath", "-a", args.studio_run.removeprefix("\\\\?\\")],
                                             text=True, timeout=15).strip()
            if not Path(mapped).is_absolute() or not (Path(mapped) / "sitl.log").is_file():
                raise RuntimeError("Cannot map Studio run directory into WSL2")
            args.out = Path(mapped)
            if (args.out / "studio-stop").exists():
                return 130
            args.home_from = args.out / ("home.json" if args.model == "x500" else "config.json")
        project = (args.home_from or default_project()).expanduser().resolve()
        read_home(project)
        py = ensure_runtime(args.model)
        out = (args.out or logs_root() / args.model / str(time.time_ns())).resolve()
        site_flag = "--wing-project" if args.studio_run and args.model == "kestrel-e" else "--home-from"
        flags = ["--px4", build, site_flag, project]
        if args.studio_run:
            flags.extend(["--studio-pipe", "--debug-control", "--out", out])
            if args.continuous_orbit is not None:
                flags.append("--continuous-orbit" if args.continuous_orbit else "--no-continuous-orbit")
        if args.require_source_stamp:
            flags.append("--require-source-stamp")
        manual = bool(qgc or args.external_qgc)
        mode_flags = ["--qgc", qgc.expanduser().resolve()] if qgc else ["--external-qgc"] if manual else ["--headless"]
        if manual:
            mode_flags.append("--diagnostics")
        elif args.model == "x500" and args.check:
            mode_flags.append("--continuous-orbit")
        if args.check:
            cmd = ["doctor", args.model, *flags, *mode_flags]
        elif args.model == "x500" and not manual:
            print("Automated X500 SITL only. Box60 includes simulated arm and landing.", flush=True)
            cmd = ["repeat", *flags, "--runs", str(args.runs or 1), "--out", out]
        else:
            cmd = ["sitl", args.model, *flags, *mode_flags]
            if not args.studio_run:
                cmd.extend(["--out", out])
        ready_at = time.monotonic()
        code = subprocess.call([py, "-u", ENTRY, *cmd], env=dict(os.environ, FLIGHT_SIM_PYTHON=str(py)))
        print(f"Preparation {ready_at-started:.1f} s | Total {time.monotonic()-started:.1f} s | Exit {code}",
              flush=True)
        return code
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as exc:
        print(f"Quickstart: {exc}", file=sys.stderr)
        return 1
