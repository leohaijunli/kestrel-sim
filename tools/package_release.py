"""Build portable release bundles for Linux (headless / desktop) and Windows + WSL2.

Separates read-only install resources (bin/, lib/, config/, python/, tools/, assets/)
from user-writable configs/logs/caches (`KESTREL_USER_DIR`), generates a version
manifest (`manifest.json`) and `SHA256SUMS.txt`, and supports offline verification
and upgrade-preserving installation.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import stat
import subprocess
import sys
import tarfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]

PYTHON_FILES = [
    "python/jsbsim_bridge.py",
    "python/quad_profiles.py",
    "python/quad_replay.py",
    "python/rotor_dynamics.py",
    "python/fw_sitl.py",
    "python/fw_aero.py",
    "python/fw_metrics.py",
    "python/powered.py",
    "python/rail.py",
    "python/sitl_runtime.py",
    "python/requirements-fw-sitl.txt",
]

TOOL_FILES = [
    "tools/kestrel.py",
    "tools/config_gui.py",  # CLI config-gui --check validator, no web templates needed
    "tools/quickstart.py",
    "docs/studio.md",
    "tools/repeat_flights.py",
    "tools/flight_report.py",
    "tools/open_loop.py",
    "tools/replay_inputs.py",
    "tools/replay_report.py",
    "tools/replay_plot.js",
    "docs/p0.md",
    "tools/package_release.py",
    "tools/sitl.py",
    "tools/px4_box60.py",
    "tools/prepare_px4_118.py",
    "tools/x500_alignment.py",
    "tools/ulog_align.py",
    "tools/x500_ci_flight.py",
    "tools/smoke_test.py",
    "tools/fetch_scene.py",
    "tools/native_video.py",
    "tools/px4-118-lockstep.patch",
    "tools/releaseks.px4board",
    "tools/x500_perf/continuous_orbit.py",
]

CONFIG_FILES = [
    "config/kestrel_sim.json",
    "config/box60.json",
    "config/powered.json",
    "config/rail.json",
    "config/x500_px4_gps.json",
    "config/px4_box60.json",
]

LICENSE_FILES = [
    "LICENSE-MIT",
    "LICENSE-APACHE",
    "THIRD_PARTY_LICENSES.md",
]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def git_rev() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
    except Exception:
        return "unknown"


def copy_rel(rel: str, dst_root: Path) -> None:
    src = ROOT / rel
    if not src.is_file():
        raise FileNotFoundError(f"Missing required release input: {src}")
    dst = dst_root / rel
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)


def write_executable(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8", newline=chr(10))
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def create_linux_wrappers(bundle: Path, desktop: bool) -> None:
    kestrel_sh = """#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
export KESTREL_HOME="$ROOT"
export KESTREL_BIN_DIR="$ROOT/bin"
export KESTREL_WING_HIL="$ROOT/lib/libkestrel_wing_hil.so"
export KESTREL_USER_DIR="${KESTREL_USER_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/kestrel-sim}"
export KESTREL_LOG_DIR="${KESTREL_LOG_DIR:-$KESTREL_USER_DIR/logs}"
mkdir -p "$KESTREL_USER_DIR/config" "$KESTREL_LOG_DIR"
PY="${FLIGHT_SIM_PYTHON:-$KESTREL_USER_DIR/.venv/bin/python}"
if [ -z "${FLIGHT_SIM_PYTHON:-}" ] && [ -x "$KESTREL_USER_DIR/.venv-px4/bin/python" ]; then PY="$KESTREL_USER_DIR/.venv-px4/bin/python"; fi
if [ ! -x "$PY" ]; then PY="$(command -v python3 || command -v python)"; fi
export FLIGHT_SIM_PYTHON="$PY"
exec "$PY" "$ROOT/tools/kestrel.py" "$@"
"""
    write_executable(bundle / "kestrel", kestrel_sh)

    install_sh = """#!/usr/bin/env bash
# Install or upgrade KestrelSim into PREFIX without overwriting user configs/logs.
set -euo pipefail
SRC="$(cd "$(dirname "$0")" && pwd)"
PREFIX="${1:-${HOME}/.local/opt/kestrel-sim}"
USER_DIR="${KESTREL_USER_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/kestrel-sim}"
mkdir -p "$PREFIX" "$USER_DIR/config" "$USER_DIR/logs" "$USER_DIR/cache"
for sub in bin lib config python tools docs assets; do
  if [ -d "$SRC/$sub" ]; then
    rm -rf "$PREFIX/$sub"
    cp -a "$SRC/$sub" "$PREFIX/$sub"
  fi
done
for f in kestrel kestrel-studio.sh install.sh manifest.json SHA256SUMS.txt README-RELEASE.md THIRD_PARTY_LICENSES.md LICENSE-MIT LICENSE-APACHE; do
  if [ -f "$SRC/$f" ]; then
    cp -a "$SRC/$f" "$PREFIX/$f"
  fi
done
# Seed default user configs only if missing (upgrade preserves user edits).
for cfg in "$PREFIX"/config/*.json; do
  base="$(basename "$cfg")"
  if [ ! -f "$USER_DIR/config/$base" ]; then
    cp "$cfg" "$USER_DIR/config/$base"
  fi
done
echo "Installed KestrelSim to $PREFIX"
echo "User data preserved at $USER_DIR"
"""
    write_executable(bundle / "install.sh", install_sh)

    if desktop:
        studio_sh = """#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
export KESTREL_HOME="$ROOT"
export KESTREL_BIN_DIR="$ROOT/bin"
export KESTREL_WING_HIL="$ROOT/lib/libkestrel_wing_hil.so"
export KESTREL_USER_DIR="${KESTREL_USER_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/kestrel-sim}"
export KESTREL_LOG_DIR="${KESTREL_LOG_DIR:-$KESTREL_USER_DIR/logs}"
mkdir -p "$KESTREL_USER_DIR/config" "$KESTREL_LOG_DIR"
for cfg in "$ROOT"/config/*.json; do
  base="$(basename "$cfg")"
  [ -f "$KESTREL_USER_DIR/config/$base" ] || cp "$cfg" "$KESTREL_USER_DIR/config/$base"
done
PY="${FLIGHT_SIM_PYTHON:-$KESTREL_USER_DIR/.venv/bin/python}"
if [ -z "${FLIGHT_SIM_PYTHON:-}" ] && [ -x "$KESTREL_USER_DIR/.venv-px4/bin/python" ]; then PY="$KESTREL_USER_DIR/.venv-px4/bin/python"; fi
if [ ! -x "$PY" ]; then PY="$(command -v python3 || command -v python)"; fi
export FLIGHT_SIM_PYTHON="$PY"
CFG="${1:-$KESTREL_USER_DIR/config/powered.json}"
exec "$ROOT/bin/kestrel-studio" "$CFG"
"""
        write_executable(bundle / "kestrel-studio.sh", studio_sh)


def create_windows_wrappers(bundle: Path, wsl_tarball: Path | None) -> None:
    start_cmd = r"""@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "KESTREL_HOME=%~dp0"
if "%KESTREL_HOME:~-1%"=="\" set "KESTREL_HOME=%KESTREL_HOME:~0,-1%"
if not defined KESTREL_USER_DIR set "KESTREL_USER_DIR=%LOCALAPPDATA%\KestrelSim"
if not defined KESTREL_LOG_DIR set "KESTREL_LOG_DIR=%KESTREL_USER_DIR%\logs"
if not exist "%KESTREL_USER_DIR%\config" mkdir "%KESTREL_USER_DIR%\config"
if not exist "%KESTREL_LOG_DIR%" mkdir "%KESTREL_LOG_DIR%"
for %%F in ("%KESTREL_HOME%\config\*.json") do (
  if not exist "%KESTREL_USER_DIR%\config\%%~nxF" copy /y "%%F" "%KESTREL_USER_DIR%\config\%%~nxF" >nul
)
set "CFG=%~1"
if "%CFG%"=="" set "CFG=%KESTREL_USER_DIR%\config\powered.json"
if not defined FLIGHT_SIM_PYTHON if exist "%KESTREL_USER_DIR%\.venv\Scripts\python.exe" set "FLIGHT_SIM_PYTHON=%KESTREL_USER_DIR%\.venv\Scripts\python.exe"
"%KESTREL_HOME%\bin\kestrel-studio.exe" "%CFG%"
exit /b %ERRORLEVEL%
"""
    (bundle / "Start-KestrelSim-Portable.cmd").write_text(start_cmd, encoding="utf-8", newline=chr(13) + chr(10))

    wsl_cmd = r"""@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "DISTRO=%KESTREL_WSL_DISTRO%"
if "%DISTRO%"=="" set "DISTRO=Ubuntu-24.04"
set "WSL_DIR="
wsl.exe -d "%DISTRO%" --exec uname -r | findstr /I "microsoft-standard WSL2" >nul
if errorlevel 1 (
  echo WSL2 check failed. Check wsl.exe -l -v and KESTREL_WSL_DISTRO.
  exit /b 1
)
set "WIN_HOME=%~dp0"
if "%WIN_HOME:~-1%"=="\" set "WIN_HOME=%WIN_HOME:~0,-1%"
if not exist "%WIN_HOME%\wsl\run.sh" (
  echo This bundle does not include the embedded Linux headless runtime.
  exit /b 1
)
if defined WSLENV (
  set "WSLENV=PX4_BUILD:QGC_EXECUTABLE:KESTREL_WSL_HOME:KESTREL_USER_DIR:KESTREL_LOG_DIR:KESTREL_WSL_TARBALL:%WSLENV%"
) else (
  set "WSLENV=PX4_BUILD:QGC_EXECUTABLE:KESTREL_WSL_HOME:KESTREL_USER_DIR:KESTREL_LOG_DIR:KESTREL_WSL_TARBALL"
)
for /f "usebackq delims=" %%P in (`wsl.exe -d "%DISTRO%" wslpath -a "%WIN_HOME%\wsl"`) do set "WSL_DIR=%%P"
if "%WSL_DIR%"=="" (
  echo Failed to convert path for WSL distro %DISTRO%.
  exit /b 1
)
if "%~1"=="" goto :firstflight
wsl.exe -d "%DISTRO%" --exec bash "%WSL_DIR%/run.sh" %*
exit /b %ERRORLEVEL%
:firstflight
wsl.exe -d "%DISTRO%" --exec bash "%WSL_DIR%/run.sh" quickstart --check
set "RESULT=%ERRORLEVEL%"
pause
exit /b %RESULT%
"""
    (bundle / "Start-WSL-SITL.cmd").write_text(wsl_cmd, encoding="utf-8", newline=chr(13) + chr(10))

    if wsl_tarball is not None:
        wsl_dir = bundle / "wsl"
        wsl_dir.mkdir()
        dst_tarball = wsl_dir / wsl_tarball.name
        shutil.copy2(wsl_tarball, dst_tarball)
        run_sh = r"""#!/usr/bin/env bash
# Install (when missing or version changed) and run the embedded Linux headless runtime.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
TARBALL="${KESTREL_WSL_TARBALL:-$(find "$HERE" -maxdepth 1 -name 'kestrel-sim-*-linux-headless.tar.gz' | head -n 1)}"
if [ -z "$TARBALL" ] || [ ! -f "$TARBALL" ]; then
  echo "Embedded Linux headless runtime archive not found under $HERE" >&2
  exit 1
fi
NAME="$(basename "$TARBALL")"
VER="${NAME#kestrel-sim-}"
VER="${VER%-linux-headless.tar.gz}"
PREFIX="${KESTREL_WSL_HOME:-$HOME/.local/opt/kestrel-sim}"
USER_DIR="${KESTREL_USER_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/kestrel-sim}"
INSTALLED=""
if [ -f "$PREFIX/manifest.json" ]; then
  INSTALLED="$(sed -n 's/.*"version"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' "$PREFIX/manifest.json" | head -n 1)"
fi
DIGEST="$(sha256sum "$TARBALL" | cut -d' ' -f1)"
if [ "$INSTALLED" != "$VER" ] || [ "$(cat "$PREFIX/.runtime-sha256" 2>/dev/null || true)" != "$DIGEST" ]; then
  TMP="$(mktemp -d)"
  trap 'rm -rf "$TMP"' EXIT
  tar -xzf "$TARBALL" -C "$TMP"
  (cd "$TMP/kestrel-sim-$VER-linux-headless" && sha256sum --quiet -c SHA256SUMS.txt)
  KESTREL_USER_DIR="$USER_DIR" bash "$TMP/kestrel-sim-$VER-linux-headless/install.sh" "$PREFIX" >&2
  echo "$DIGEST" > "$PREFIX/.runtime-sha256"
  rm -rf "$TMP"
  trap - EXIT
fi
export KESTREL_USER_DIR="$USER_DIR"
export KESTREL_LOG_DIR="${KESTREL_LOG_DIR:-$USER_DIR/logs}"
exec "$PREFIX/kestrel" "$@"
"""
        (wsl_dir / "run.sh").write_text(run_sh, encoding="utf-8", newline=chr(10))
        (wsl_dir / "run.sh").chmod(0o755)

    install_ps1 = r"""param(
    [string]$InstallDir = "$env:LOCALAPPDATA\Programs\KestrelSim",
    [string]$UserDir = "$env:LOCALAPPDATA\KestrelSim"
)
$ErrorActionPreference = "Stop"
$Src = Split-Path -Parent $MyInvocation.MyCommand.Path
New-Item -ItemType Directory -Force -Path $InstallDir, "$UserDir\config", "$UserDir\logs", "$UserDir\cache" | Out-Null
foreach ($sub in @("bin", "lib", "config", "python", "tools", "docs", "assets", "wsl")) {
    $srcSub = Join-Path $Src $sub
    if (Test-Path $srcSub) {
        $dstSub = Join-Path $InstallDir $sub
        if (Test-Path $dstSub) { Remove-Item -Recurse -Force $dstSub }
        Copy-Item -Recurse -Force $srcSub $dstSub
    }
}
foreach ($f in @("Start-KestrelSim-Portable.cmd", "Start-WSL-SITL.cmd", "install.ps1", "manifest.json", "SHA256SUMS.txt", "README-RELEASE.md", "THIRD_PARTY_LICENSES.md", "LICENSE-MIT", "LICENSE-APACHE")) {
    $sf = Join-Path $Src $f
    if (Test-Path $sf) { Copy-Item -Force $sf (Join-Path $InstallDir $f) }
}
Get-ChildItem (Join-Path $InstallDir "config\*.json") | ForEach-Object {
    $target = Join-Path "$UserDir\config" $_.Name
    if (-not (Test-Path $target)) { Copy-Item $_.FullName $target }
}
Write-Host "Installed KestrelSim to $InstallDir"
Write-Host "User configs and logs preserved at $UserDir"
"""
    (bundle / "install.ps1").write_text(install_ps1, encoding="utf-8", newline=chr(13) + chr(10))


def write_release_notes(bundle: Path, version: str, kind: str) -> None:
    windows = kind.startswith("windows")
    extra = ""
    if windows:
        extra = (
            "- The Windows bundle embeds `wsl/kestrel-sim-"
            f"{version}-linux-headless.tar.gz`. `Start-WSL-SITL.cmd` installs or upgrades it "
            "under `~/.local/opt/kestrel-sim` inside WSL2 (or `KESTREL_WSL_HOME`) and forwards "
            "its arguments to the Linux `kestrel` launcher.\n"
        )
    elif kind == "linux-desktop":
        extra = (
            "- Launch the desktop Studio with `./kestrel-studio.sh`; `./kestrel` exposes the "
            "CLI/SITL tools.\n"
        )
    text = rf"""# KestrelSim {version} ({kind})

- Studio · click English / 中文 in the top bar. The user preference is separate from project files.
- Without a mode or QGC_EXECUTABLE, quickstart checks setup only. Use --external-qgc with an existing QGC.
- First flight with a local PX4 1.18 build and Python 3.12 + venv. Use {'Start-WSL-SITL.cmd' if windows else './kestrel'} quickstart --px4 /path/to/build/px4_sitl_default --headless for one automated X500 simulation. Add --check to prepare without flying. Replace --headless with --qgc /path/to/linux/QGroundControl for manual upload and start.
- Generate a debrief with the report subcommand. The repeat subcommand runs 20 sequential X500 SITL flights by default.
- Read-only install files live under `bin/`, `lib/`, `config/`, `python/`, `tools/`, and `assets/`; see `THIRD_PARTY_LICENSES.md` for asset attribution.
- User-writable configs, logs, and caches default to `KESTREL_USER_DIR` (`~/.local/share/kestrel-sim` on Linux, `%LOCALAPPDATA%\KestrelSim` on Windows).
- Re-running `install.sh` (Linux) or `install.ps1` (Windows) replaces program binaries while preserving existing files in `KESTREL_USER_DIR/config` and `KESTREL_USER_DIR/logs`.
- Verify package integrity with `sha256sum -c SHA256SUMS.txt` (Linux) or `python tools/package_release.py --verify <bundle_dir>`.
{extra}- Optional high-resolution terrain imagery is downloaded on demand via `python tools/fetch_scene.py --imagery-only --zoom 18 --albedo-px 7570` (not redistributed in the archive).
"""
    (bundle / "README-RELEASE.md").write_text(text, encoding="utf-8", newline=chr(10))


def check_runtime(archive: Path, version: str) -> None:
    """An older WSL runtime can have the same version but lack the current CLI."""
    prefix = f"kestrel-sim-{version}-linux-headless/"
    try:
        with tarfile.open(archive, "r:gz") as package:
            meta = json.load(package.extractfile(prefix + "manifest.json"))
            if meta["version"] != version or meta["kind"] != "linux-headless":
                raise ValueError("Wrong Linux runtime version or platform")
            for rel in TOOL_FILES + PYTHON_FILES + CONFIG_FILES:
                data = package.extractfile(prefix + rel).read()
                if hashlib.sha256(data).hexdigest() != meta["files"][rel]["sha256"]:
                    raise ValueError(f"Damaged Linux runtime file: {rel}")
                if data.replace(b"\r\n", b"\n") != (ROOT / rel).read_bytes().replace(b"\r\n", b"\n"):
                    raise ValueError(f"Linux runtime differs from this checkout: {rel}")
    except (tarfile.TarError, KeyError, AttributeError) as e:
        raise ValueError(f"Invalid or incomplete Linux runtime: {e}") from e


def build_bundle(
    kind: str,
    version: str,
    target_dir: Path,
    out_dir: Path,
    archive: bool = True,
    wsl_tarball: Path | None = None,
) -> Path:
    is_win = kind.startswith("windows")
    desktop = kind != "linux-headless"
    exe_suffix = ".exe" if is_win else ""

    # Validate platform-specific packaging inputs before touching existing output.
    if is_win:
        if wsl_tarball is None:
            raise ValueError("windows-portable requires --wsl-tarball (embedded Linux headless runtime)")
        if not wsl_tarball.is_file():
            raise FileNotFoundError(f"Missing WSL Linux headless tarball: {wsl_tarball}")
        expected = f"kestrel-sim-{version}-linux-headless.tar.gz"
        if wsl_tarball.name != expected:
            raise ValueError(f"WSL tarball must be named {expected}, got {wsl_tarball.name}")
        check_runtime(wsl_tarball, version)
    elif wsl_tarball is not None:
        raise ValueError("--wsl-tarball is only valid for windows-portable")

    if not version or any(c not in "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.-_" for c in version):
        raise ValueError("Invalid release label")
    required = ["kestrel_headless"] + (["kestrel-studio", "kestrel-sim"] if desktop else [])
    needed = [target_dir / (name + exe_suffix) for name in required]
    if not is_win:
        needed.append(target_dir / "libkestrel_wing_hil.so")
    for path in needed:
        if not path.is_file():
            raise FileNotFoundError(f"Missing build input: {path}")
    name = f"kestrel-sim-{version}-{kind}"
    bundle = out_dir.resolve() / name
    if bundle.exists():
        raise FileExistsError(f"Use a new --out directory or --version to preserve {bundle}")
    bundle.mkdir(parents=True)

    # Copy binaries
    (bundle / "bin").mkdir()
    bins = ["kestrel_headless"]
    if desktop:
        bins.extend(["kestrel-studio", "kestrel-sim"])
    for b in bins:
        src = target_dir / f"{b}{exe_suffix}"
        if not src.is_file():
            raise FileNotFoundError(f"Missing built binary: {src}")
        shutil.copy2(src, bundle / "bin" / f"{b}{exe_suffix}")

    # Copy Linux fixed-wing HIL shared library
    if not is_win:
        lib_src = target_dir / "libkestrel_wing_hil.so"
        if not lib_src.is_file():
            raise FileNotFoundError(f"Missing built library: {lib_src}")
        (bundle / "lib").mkdir()
        shutil.copy2(lib_src, bundle / "lib" / "libkestrel_wing_hil.so")

    for rel in PYTHON_FILES + TOOL_FILES + CONFIG_FILES + LICENSE_FILES:
        copy_rel(rel, bundle)

    if desktop:
        # Copy small runtime assets; high-resolution Esri albedo imagery stays
        # on-demand (licence forbids redistribution).
        for rel in [
            "assets/aircraft/iris.stl",
            "assets/aircraft/x500.stl",
            "assets/aircraft/tarot650.stl",
            "assets/terrain/terrain_meta.json",
            "assets/terrain/terrain_height.png",
            "assets/terrain/terrain_surface.png",
            "assets/terrain/terrain_normal.png",
            "assets/field/ground.wesl",
            "assets/field/horizon.wesl",
            "assets/tiles/tileset.json",
            "assets/tiles/saanich.json",
            "assets/tiles/tree0.glb",
            "assets/tiles/tree1.glb",
            "assets/tiles/tree2.glb",
            "assets/tiles/tree3.glb",
            "assets/tiles/CDLA-Permissive-2.0.txt",
            "assets/scripts/examples/speed_override.rhai",
        ]:
            copy_rel(rel, bundle)
        for tile in sorted((ROOT / "assets/terrain/sentinel").glob("*.jpg")):
            copy_rel(f"assets/terrain/sentinel/{tile.name}", bundle)

    if is_win:
        create_windows_wrappers(bundle, wsl_tarball.resolve())
    else:
        create_linux_wrappers(bundle, desktop=desktop)
    write_release_notes(bundle, version, kind)

    # Checksums and manifest (exclude manifest.json & SHA256SUMS.txt from checksum list)
    files_meta = {}
    checksum_lines = []
    for p in sorted(bundle.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(bundle).as_posix()
        if rel in ("manifest.json", "SHA256SUMS.txt"):
            continue
        digest = sha256(p)
        files_meta[rel] = dict(bytes=p.stat().st_size, sha256=digest)
        checksum_lines.append(f"{digest}  {rel}")

    (bundle / "SHA256SUMS.txt").write_text(
        chr(10).join(checksum_lines) + chr(10), encoding="utf-8", newline=chr(10)
    )
    manifest = dict(
        name="kestrel-sim",
        version=version,
        kind=kind,
        git_commit=git_rev(),
        host_platform=platform.platform(),
        python_requirements=(ROOT / "python/requirements-fw-sitl.txt").read_text(encoding="utf-8").splitlines(),
        files=files_meta,
    )
    (bundle / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + chr(10),
        encoding="utf-8",
        newline=chr(10),
    )

    if archive:
        if is_win:
            zip_path = out_dir.resolve() / f"{name}.zip"
            with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                for p in sorted(bundle.rglob("*")):
                    if p.is_file():
                        zf.write(p, f"{name}/{p.relative_to(bundle).as_posix()}")
            print(f"Packaged {zip_path} ({zip_path.stat().st_size / 1e6:.2f} MB)")
        else:
            tar_path = out_dir.resolve() / f"{name}.tar.gz"
            def linux_permissions(info):
                # Cross-packaging on Windows otherwise loses the execute bits.
                if info.isdir() or info.name.startswith(name + "/bin/") or info.name in (
                    name + "/kestrel", name + "/install.sh", name + "/kestrel-studio.sh"
                ):
                    info.mode = 0o755
                else:
                    info.mode = 0o644
                return info
            with tarfile.open(tar_path, "w:gz") as tf:
                tf.add(bundle, arcname=name, filter=linux_permissions)
            print(f"Packaged {tar_path} ({tar_path.stat().st_size / 1e6:.2f} MB)")

    print(f"Bundle ready: {bundle} ({len(files_meta)} files)")
    return bundle


def verify_bundle(bundle: Path) -> None:
    bundle = bundle.resolve()
    manifest = json.loads((bundle / "manifest.json").read_text(encoding="utf-8"))
    sums = {}
    for line in (bundle / "SHA256SUMS.txt").read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        digest, rel = line.split("  ", 1)
        sums[rel] = digest
    if set(sums) != set(manifest["files"]):
        raise ValueError("SHA256SUMS.txt and manifest.json file sets disagree")
    for rel, meta in manifest["files"].items():
        p = bundle / rel
        if not p.is_file():
            raise FileNotFoundError(f"Missing file in bundle: {rel}")
        actual = sha256(p)
        if actual != meta["sha256"] or actual != sums[rel] or p.stat().st_size != meta["bytes"]:
            raise ValueError(f"Checksum or size mismatch for {rel}")
    print(f"Verified bundle {bundle.name}: {len(sums)} files OK")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", type=Path, help="Verify an unpacked release bundle directory")
    parser.add_argument(
        "--kind",
        choices=["linux-headless", "linux-desktop", "windows-portable"],
        default="linux-headless",
    )
    parser.add_argument("--version", default="0.9.4")
    parser.add_argument("--target-dir", type=Path, default=ROOT / "target/release")
    parser.add_argument("--out", type=Path, default=ROOT / "dist")
    parser.add_argument(
        "--wsl-tarball",
        type=Path,
        help="Linux headless .tar.gz to embed in windows-portable for WSL2 execution",
    )
    parser.add_argument("--no-archive", action="store_true")
    args = parser.parse_args()
    if args.verify:
        verify_bundle(args.verify)
        return 0
    build_bundle(
        args.kind,
        args.version,
        args.target_dir.resolve(),
        args.out,
        not args.no_archive,
        args.wsl_tarball,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
