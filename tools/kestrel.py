#!/usr/bin/env python3
"""Single entry point for KestrelSim's day-to-day developer tasks.

Wraps the existing tools/*.py scripts and cargo invocations behind one
command so a new contributor only has to remember
`python tools/kestrel.py <subcommand>` instead of each script's own flags.
Legacy subcommands shell out to the existing tool/cargo command
unchanged - this is a discoverability layer, not a reimplementation, so all
existing per-script documentation (README.md, --help on each script) still
applies.

Usage:
    python tools/kestrel.py quickstart --check [--px4 BUILD]   # prepare and check, no flight
    python tools/kestrel.py quickstart x500 --headless        # automated SITL, arms simulation
    python tools/kestrel.py quickstart x500 --external-qgc    # upload and start in QGC
    python tools/kestrel.py repeat --px4 BUILD --runs 20
    python tools/kestrel.py report RUN_DIR [--out REPORT_DIR]
    python tools/kestrel.py open-loop FLIGHT.ulg [--inspect | --mode environment|continuous|segmented]
    python tools/kestrel.py doctor x500 --px4 BUILD
    python tools/kestrel.py sitl kestrel-e --px4 BUILD --headless
    python tools/kestrel.py align <run_dir> [--out report.json]
    python tools/kestrel.py setup --check         # source environment only
    python tools/kestrel.py terrain                # fetch_scene.py
    python tools/kestrel.py build [extra cargo args]
    python tools/kestrel.py run [extra cargo args] # windowed kestrel-sim binary
    python tools/kestrel.py headless [extra args]  # kestrel_headless
    python tools/kestrel.py smoke [extra args]      # tools/smoke_test.py
    python tools/kestrel.py monitor [CSV] [--live]       # native Studio
    python tools/kestrel.py config-gui [PROJECT.json]    # native Studio

Any arguments after the subcommand are forwarded unchanged to the
underlying tool.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def run(cmd: list[str]) -> int:
    print(f"+ {' '.join(cmd)}", file=sys.stderr)
    return subprocess.call(cmd, cwd=ROOT)


def cmd_setup(argv: list[str]) -> int:
    return run([sys.executable, "tools/setup_env.py", *(argv or ["--check"])])


def cmd_terrain(argv: list[str]) -> int:
    return run([sys.executable, "tools/fetch_scene.py", "--config", "config/kestrel_sim.json", *argv])


def cmd_build(argv: list[str]) -> int:
    return run(["cargo", "build", "--release", *argv])


def cmd_run(argv: list[str]) -> int:
    return run(["cargo", "run", "--release", "--bin", "kestrel-sim", *argv])


def cmd_headless(argv: list[str]) -> int:
    return run(["cargo", "run", "--release", "--bin", "kestrel_headless", "--", *argv])


def cmd_smoke(argv: list[str]) -> int:
    return run([sys.executable, "tools/smoke_test.py", *argv])


def studio(project=None, csv=None, live=False):
    """Launch the desktop editor/monitor without starting a flight or HTTP service."""
    name = "kestrel-studio.exe" if os.name == "nt" else "kestrel-studio"
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target"))
    dirs = [ROOT / "bin", target / "release", target / "debug"]
    if os.name == "nt":
        dirs.insert(1, target / "x86_64-pc-windows-msvc" / "release")
    candidates = [d / name for d in dirs if (d / name).is_file()]
    if not candidates:
        print("Studio is missing. Build with cargo build --locked --release -p kestrel-studio "
              "or install the desktop package.", file=sys.stderr)
        return 1
    binary = max(candidates, key=lambda f: f.stat().st_mtime_ns) if (ROOT / "Cargo.toml").is_file() else candidates[0]
    env = dict(os.environ, KESTREL_STUDIO_AUTOSTART="0", KESTREL_STUDIO_PAGE="0")
    env.setdefault("FLIGHT_SIM_PYTHON", sys.executable)
    env.pop("KESTREL_STUDIO_CSV", None)
    env.pop("KESTREL_STUDIO_LIVE", None)
    if csv:
        env.update(KESTREL_STUDIO_CSV=str(Path(csv).resolve()), KESTREL_STUDIO_LIVE=str(int(live)))
    cmd = [str(binary)]
    if project:
        cmd.append(str(Path(project).resolve()))
    return subprocess.call(cmd, cwd=ROOT, env=env)


def cmd_monitor(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Monitor a CSV file in KestrelSim Studio.")
    parser.add_argument("csv", nargs="?")
    parser.add_argument("--live", action="store_true")
    args = parser.parse_args(argv)
    path = args.csv or Path(os.environ.get("KESTREL_LOG_DIR", ROOT / "logs")) / "kestrel_sim.csv"
    return studio(csv=path, live=args.live)


def cmd_config_gui(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Edit the project in KestrelSim Studio.")
    parser.add_argument("config", nargs="?")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args(argv)
    if args.check:
        from config_gui import check_config, DEFAULT_CONFIG_PATH
        return check_config(args.config or DEFAULT_CONFIG_PATH)
    return studio(project=args.config)


def cmd_align(argv: list[str]) -> int:
    return run([sys.executable, "tools/ulog_align.py", *argv])


def cmd_package(argv: list[str]) -> int:
    return run([sys.executable, "tools/package_release.py", *argv])


SUBCOMMANDS = {
    "setup": cmd_setup,
    "terrain": cmd_terrain,
    "build": cmd_build,
    "run": cmd_run,
    "headless": cmd_headless,
    "smoke": cmd_smoke,
    "monitor": cmd_monitor,
    "config-gui": cmd_config_gui,
    "align": cmd_align,
    "package": cmd_package,
}


def main() -> int:
    argv = sys.argv[1:]
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0 if argv else 1
    name, rest = argv[0], argv[1:]
    if name == "open-loop":
        try:
            from open_loop import main as replay
        except ImportError as e:
            hint = ("Install the Python dependencies from python/requirements-fw-sitl.txt."
                    if e.name in ("numpy", "pyulog", "jsbsim") else "Check the KestrelSim installation.")
            print(f"Open-loop import failed: {e}. {hint}", file=sys.stderr)
            return 1
        return replay(rest)
    if name in ("quickstart", "repeat", "report"):
        if name == "quickstart":
            from quickstart import main as execute
        elif name == "repeat":
            from repeat_flights import main as execute
        else:
            from flight_report import main as execute
        return execute(rest)
    if name in ("doctor", "sitl"):
        from sitl import main as sitl_main
        return sitl_main(name, rest)
    handler = SUBCOMMANDS.get(name)
    if handler is None:
        print(
            f"unknown subcommand '{name}' (choices: doctor, sitl, quickstart, repeat, report, open-loop, {', '.join(sorted(SUBCOMMANDS))})",
            file=sys.stderr,
        )
        return 2
    return handler(rest)


if __name__ == "__main__":
    if sys.platform == "win32":
        for stream in (sys.stdout, sys.stderr):
            if stream and not stream.isatty():
                stream.reconfigure(encoding="utf-8")
    raise SystemExit(main())
