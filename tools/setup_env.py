#!/usr/bin/env python3
"""Environment detection and one-click setup for KestrelSim.

Checks what is needed to run the simulator (JSBSim Python venv, terrain
assets, Rust toolchain / built simulator binary, config validity, logs, ...)
and can fix the missing pieces:

    venv      create .venv and install jsbsim / numpy / pillow / rasterio
    terrain   generate the terrain scene from the config home
    build     compile the simulator binary with cargo (release)

Studio and the CLI use this module for environment checks and setup.

CLI usage:
    python tools/setup_env.py --check
    python tools/setup_env.py --setup venv terrain build
    python tools/setup_env.py --all
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG_PATH = REPO_ROOT / "config" / "kestrel_sim.json"
VENV_REL = ".venv"


def _run(cmd, timeout=None, cwd=None):
    try:
        return subprocess.run(cmd, capture_output=True, text=True,
                              timeout=timeout, cwd=cwd)
    except FileNotFoundError:
        return None
    except subprocess.TimeoutExpired as exc:
        return exc


class _Missing:
    returncode = -1
    stdout = ""
    stderr = "command not found"


def run(cmd, timeout=None, cwd=None):
    out = _run(cmd, timeout=timeout, cwd=cwd)
    if out is None:
        return _Missing()
    if isinstance(out, subprocess.TimeoutExpired):
        missing = _Missing()
        missing.stderr = f"command timed out after {timeout}s: {cmd[0]}"
        return missing
    return out


def venv_dir():
    return REPO_ROOT / VENV_REL


def venv_python():
    d = venv_dir()
    if os.name == "nt":
        return d / "Scripts" / "python.exe"
    return d / "bin" / "python"


def venv_pip():
    d = venv_dir()
    if os.name == "nt":
        return d / "Scripts" / "pip.exe"
    return d / "bin" / "pip"


def venv_exists():
    return venv_python().is_file()


def binary_candidates():
    exe = "kestrel-sim.exe" if os.name == "nt" else "kestrel-sim"
    env = os.environ.get("KESTREL_SIM_BIN")
    cands = [Path(env)] if env else []
    cands += [REPO_ROOT / "target" / "release" / exe,
              REPO_ROOT / "target" / "debug" / exe]
    return cands


def find_binary():
    for path in binary_candidates():
        if path.is_file():
            return path
    return None


def check(config_path=None, run_dir=None, *, studio=False):
    """Return a list of check items: {key,label,state,detail,hint,fix}."""
    config_path = Path(config_path or DEFAULT_CONFIG_PATH)
    checks = []

    def add(key, label, state, detail="", hint="", fix=None):
        checks.append({"key": key, "label": label, "state": state,
                       "detail": detail, "hint": hint, "fix": fix})

    # --- Python interpreter ---
    pyv = run([sys.executable, "--version"])
    pyver = (pyv.stdout or pyv.stderr or "").strip() if pyv.returncode == 0 else ""
    if pyver:
        add("python", "Python 3 interpreter", "ok", pyver)
    else:
        add("python", "Python 3 interpreter", "bad", "not found",
            "Install Python 3.10+ and retry.", "venv")

    # --- Virtual environment with JSBSim ---
    if venv_exists():
        add("venv", "Python venv (.venv)", "ok", str(venv_dir().relative_to(REPO_ROOT)))
    else:
        add("venv", "Python venv (.venv)", "bad", "missing",
            "Creates .venv and installs jsbsim/numpy/pillow/rasterio.", "venv")

    # --- JSBSim library inside the venv ---
    if venv_exists():
        out = run([str(venv_python()), "-c",
                   "import jsbsim; print(getattr(jsbsim, '__version__', 'unknown'))"],
                  timeout=40)
        ver = (out.stdout or out.stderr or "").strip()
        if out.returncode == 0 and ver:
            add("jsbsim", "JSBSim library", "ok", ver)
        else:
            add("jsbsim", "JSBSim library", "bad", "not installed",
                "Installs jsbsim into the venv.", "venv")
    else:
        add("jsbsim", "JSBSim library", "warn", "skipped (no venv)",
            "Create the venv first.", "venv")

    # --- Rust toolchain ---
    cargo = run(["cargo", "--version"], timeout=20)
    rustc = run(["rustc", "--version"], timeout=20)
    if cargo.returncode == 0 and rustc.returncode == 0:
        add("rust", "Rust toolchain (cargo + rustc)", "ok",
            f"{(cargo.stdout or '').strip()} / {(rustc.stdout or '').strip()}")
    else:
        detail = (cargo.stderr or rustc.stderr or "cargo/rustc not found").strip()
        add("rust", "Rust toolchain (cargo + rustc)", "bad", detail,
            "Install Rust from https://rustup.rs and reopen the terminal.")

    # --- Built simulator binary ---
    binary = find_binary()
    if binary is not None:
        try:
            rel = str(binary.resolve().relative_to(REPO_ROOT.resolve()))
        except ValueError:
            rel = str(binary)
        add("binary", "Simulator binary (kestrel-sim)", "ok", rel)
    else:
        add("binary", "Simulator binary (kestrel-sim)", "warn", "not built",
            "Build with cargo build --release (or click the setup button).", "build")

    # --- Terrain assets ---
    tdir = REPO_ROOT / "assets" / "terrain"
    albedo = tdir / os.environ.get("KESTREL_ALBEDO", "terrain_albedo.png")
    height = tdir / "terrain_height.png"
    meta = tdir / "terrain_meta.json"
    present = [p.name for p in (albedo, height, meta) if p.is_file()]
    if all(p.is_file() for p in (albedo, height, meta)):
        add("terrain", "Terrain scene (albedo + height + meta)", "ok", ", ".join(present))
    else:
        missing = [p.name for p in (albedo, height, meta) if not p.is_file()]
        add("terrain", "Terrain scene (albedo + height + meta)", "bad",
            "missing: " + ", ".join(missing),
            "Downloads DEM + Esri imagery via tools/fetch_scene.py (needs network).",
            "terrain")

    # --- Aircraft model ---
    if (REPO_ROOT / "assets" / "aircraft" / "iris.stl").is_file():
        add("aircraft", "Aircraft STL (iris.stl)", "ok", "present")
    else:
        add("aircraft", "Aircraft STL (iris.stl)", "bad", "missing",
            "Restore assets/aircraft/iris.stl.")

    if studio:
        # Studio validates its in-memory draft with the shared Rust schema.
        return checks

    # --- Config validation ---
    try:
        from config_gui import normalize, validate
        text = config_path.read_text(encoding="utf-8-sig")
        cfg = normalize(json.loads(
            text, parse_constant=lambda v: (_ for _ in ()).throw(ValueError(v))))
        errs = validate(cfg)
    except Exception as exc:
        errs = [f"cannot parse {config_path}: {exc}"]
    if not errs:
        add("config", "Config validation", "ok", config_path.name)
    else:
        add("config", "Config validation", "bad", f"{len(errs)} issue(s) · {errs[0]}",
            "Fix the issues in the editor, then re-check.", None)

    # --- Logs / report ---
    logs_dir = (Path(run_dir) / "logs") if run_dir else (REPO_ROOT / "logs")
    csv = logs_dir / "kestrel_sim.csv"
    report = logs_dir / "monitor_report.html"
    detail = f"{csv.name if csv.is_file() else 'no csv'}, " \
             f"{report.name if report.is_file() else 'no report'}"
    add("logs", "Logs & report", "ok", detail)

    return checks


# ---------------------------------------------------------------------------
# Setup actions (each yields log lines)
# ---------------------------------------------------------------------------


def _log(cmd):
    return "$ " + " ".join(str(c) for c in cmd)


def setup_venv():
    """Create .venv and install jsbsim/numpy/pillow/rasterio."""
    yield _log([sys.executable, "-m", "venv", str(venv_dir())])
    out = run([sys.executable, "-m", "venv", str(venv_dir())], timeout=180)
    if out.returncode != 0:
        yield (out.stderr or out.stdout or "venv creation failed").strip()
        raise RuntimeError("could not create .venv")
    yield "venv created"
    yield _log([str(venv_python()), "-m", "pip", "install", "--upgrade", "pip"])
    out = run([str(venv_python()), "-m", "pip", "install", "--upgrade", "pip"], timeout=300)
    if out.returncode != 0:
        yield (out.stderr or "pip upgrade failed").strip()[-400:]
    pkgs = ["-r", str(REPO_ROOT / "python/requirements-fw-sitl.txt"), "pillow", "rasterio"]
    yield _log([str(venv_pip()), "install", *pkgs])
    out = run([str(venv_pip()), "install", *pkgs], timeout=900)
    if out.returncode != 0:
        yield (out.stderr or out.stdout or "pip install failed").strip()[-800:]
        raise RuntimeError("pip install failed")
    yield "jsbsim/numpy/pillow/rasterio installed"


def setup_terrain():
    """Generate DEM height + albedo + meta from the config home."""
    py = str(venv_python()) if venv_exists() else sys.executable
    cmd = [py, str(REPO_ROOT / "tools" / "fetch_scene.py"),
           "--config", str(DEFAULT_CONFIG_PATH)]
    yield _log(cmd)
    out = run(cmd, timeout=3600, cwd=str(REPO_ROOT))
    tail = (out.stderr or out.stdout or "fetch_scene finished").strip()
    if out.returncode != 0:
        yield tail[-1200:]
        raise RuntimeError("fetch_scene failed")
    yield tail[-1200:]
    yield "terrain scene generated"


def setup_build():
    """Compile the KestrelSim binary in release mode."""
    cmd = ["cargo", "build", "--locked", "--release", "--workspace"]
    yield _log(cmd)
    out = run(cmd, timeout=3600, cwd=str(REPO_ROOT))
    tail = ((out.stdout or "") + "\n" + (out.stderr or "")).strip()
    yield tail[-1800:]
    if out.returncode != 0:
        raise RuntimeError("cargo build failed")
    binary = find_binary()
    if binary is not None:
        yield f"built {binary}"
    yield "simulator binary built"


SETUP_ACTIONS = {
    "venv": setup_venv,
    "terrain": setup_terrain,
    "build": setup_build,
}

ACTION_ORDER = ["venv", "terrain", "build"]


def run_setup(action):
    """Run one setup action, yielding output lines. Raises on failure."""
    fn = SETUP_ACTIONS.get(action)
    if fn is None:
        raise ValueError(f"unknown setup action: {action} (expected one of {list(SETUP_ACTIONS)})")
    yield from fn()


def setup(actions, reporter=None):
    """Run several setup actions; report is called with (action, line)."""
    ok_all = True
    for action in actions:
        if reporter:
            reporter(action, f"== starting setup: {action}")
        try:
            for line in run_setup(action):
                if reporter:
                    reporter(action, line)
        except Exception as exc:
            ok_all = False
            if reporter:
                reporter(action, f"ERROR: {exc}")
    return ok_all


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--studio", action="store_true", help="Studio has checked the project draft")
    parser.add_argument("--check", action="store_true", help="run environment checks")
    parser.add_argument("--setup", nargs="*", metavar="ACTION",
                        help="setup action(s): " + ", ".join(SETUP_ACTIONS))
    parser.add_argument("--all", action="store_true",
                        help="run all setup actions in dependency order")
    parser.add_argument("--config",
                        help="config path for the checks (default: config/kestrel_sim.json)")
    args = parser.parse_args(argv)

    if args.all:
        args.setup = ACTION_ORDER

    if args.setup:
        ok = setup(args.setup, reporter=lambda action, line: print(f"[{action}] {line}"))
        return 0 if ok else 1

    # default / --check: print the check table
    print(f"KestrelSim environment checks ({REPO_ROOT})")
    print("-" * 72)
    bad = 0
    for c in check(args.config, studio=args.studio):
        icon = {"ok": "OK ", "warn": "~~ ", "bad": "!! "}[c["state"]]
        print(f"  {icon} {c['label']:<38} {c['detail']}")
        if c["hint"]:
            print(f"      hint: {c['hint']}")
        if c["state"] == "bad":
            bad += 1
    print("-" * 72)
    if bad:
        print(f"{bad} issue(s) need attention; run: python tools/setup_env.py --all")
        return 1
    print("all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
