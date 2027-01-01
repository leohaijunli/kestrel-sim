"""Verify the portable v0.9.4 release-package acceptance evidence.

Uses the Python 3.11+ standard library only. Run from anywhere with
`python reports/release-094/verify.py`.
"""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXPECTED_MANIFESTS = {
    "kestrel-sim-0.9.4-linux-headless": ("0.9.4", "linux-headless", 37, 0),
    "kestrel-sim-0.9.4-linux-desktop": ("0.9.4", "linux-desktop", 138, 81),
    "kestrel-sim-0.9.4.1-linux-headless": ("0.9.4.1", "linux-headless", 37, 0),
    "kestrel-sim-0.9.4-windows-portable": ("0.9.4", "windows-portable", None, 81),
    "kestrel-sim-0.9.4.1-windows-portable": ("0.9.4.1", "windows-portable", None, 81),
}
LICENSES = ("LICENSE-MIT", "LICENSE-APACHE", "THIRD_PARTY_LICENSES.md")


def require(ok: bool, msg: str) -> None:
    if not ok:
        raise ValueError(msg)


def load(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def sha(path: Path) -> str:
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def read_log(rel: str) -> str:
    return (ROOT / "logs" / rel).read_text(encoding="utf-8", errors="replace")


def check_files(index: dict) -> None:
    expected = {"results.json"}
    for sub in ("logs", "manifests"):
        expected.update(p.relative_to(ROOT).as_posix() for p in (ROOT / sub).rglob("*") if p.is_file())
    listed = set(index["files"])
    require(listed == expected, f"Manifest mismatch: {sorted(listed ^ expected)}")
    for name in sorted(expected):
        entry = index["files"][name]
        p = ROOT / name
        require(entry["sha256"] == sha(p) and entry["bytes"] == p.stat().st_size, f"Changed: {name}")
    print(f"SHA-256 and size verified: {len(expected)} files")


def check_artifacts_and_manifests(results: dict) -> None:
    linux = results["artifacts"]["linux"]
    windows = results["artifacts"]["windows"]
    for key in ("kestrel-sim-0.9.4-linux-headless", "kestrel-sim-0.9.4-linux-desktop", "kestrel-sim-0.9.4.1-linux-headless"):
        entry = linux[key]
        require(entry["bytes"] > 0 and re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]), f"{key}: artifact")
    for key in ("windows-0.9.4", "windows-0.9.4.1-upgrade"):
        entry = windows[key]
        require(entry["zip_bytes"] > 0 and re.fullmatch(r"[0-9a-f]{64}", entry["zip_sha256"]), f"{key}: artifact")
        require(re.fullmatch(r"[0-9a-f]{64}", entry["manifest"]["files_sha256"]), f"{key}: SHA256SUMS digest")
    embedded = windows["embedded-linux-0.9.4"]
    headless = linux["kestrel-sim-0.9.4-linux-headless"]
    require(
        embedded["bytes"] == headless["bytes"] and embedded["sha256"] == headless["sha256"],
        "Windows embedded Linux tarball differs from Linux 0.9.4 headless archive",
    )
    require(load(ROOT / "logs/linux-summary.json")["artifacts"] == linux, "Linux summary differs from results")
    require(load(ROOT / "logs/windows-summary.json")["packages"] == windows, "Windows summary differs from results")

    commit = results["git_commit"]
    require(re.fullmatch(r"[0-9a-f]{40}", commit), "bad git_commit")
    for key, (version, kind, count, sentinels) in EXPECTED_MANIFESTS.items():
        path = ROOT / "manifests" / f"{key}.json"
        manifest = load(path)
        files = manifest["files"]
        require(manifest["version"] == version and manifest["kind"] == kind, f"{key}: version/kind")
        require(manifest["git_commit"] == commit, f"{key}: git_commit")
        if count is not None:
            require(len(files) == count, f"{key}: expected {count} files, got {len(files)}")
        summary = results["manifests"][key]
        require(summary["file_count"] == len(files), f"{key}: summary file count")
        require(summary["manifest_sha256"] == sha(path), f"{key}: manifest digest")
        require(
            not any("terrain_albedo" in rel for rel in files),
            f"{key}: terrain_albedo imagery must not be packaged",
        )
        jpgs = [rel for rel in files if rel.startswith("assets/terrain/sentinel/") and rel.endswith(".jpg")]
        require(len(jpgs) == sentinels, f"{key}: expected {sentinels} sentinel tiles, got {len(jpgs)}")
        for lic in LICENSES:
            require(lic in files, f"{key}: missing {lic}")
        if kind == "linux-headless":
            require("bin/kestrel_headless" in files and "kestrel" in files and "install.sh" in files, f"{key}: layout")
            require("bin/kestrel-studio" not in files, f"{key}: desktop binary in headless bundle")
        elif kind == "linux-desktop":
            require(
                all(rel in files for rel in ("bin/kestrel_headless", "bin/kestrel-studio", "bin/kestrel-sim", "kestrel-studio.sh")),
                f"{key}: desktop binaries",
            )
        else:
            require(
                all(
                    rel in files
                    for rel in (
                        "bin/kestrel_headless.exe",
                        "bin/kestrel-studio.exe",
                        "bin/kestrel-sim.exe",
                        "Start-KestrelSim-Portable.cmd",
                        "Start-WSL-SITL.cmd",
                        "install.ps1",
                        "wsl/run.sh",
                        f"wsl/kestrel-sim-{version}-linux-headless.tar.gz",
                    )
                ),
                f"{key}: Windows layout",
            )
    win094 = results["manifests"]["kestrel-sim-0.9.4-windows-portable"]
    win0941 = results["manifests"]["kestrel-sim-0.9.4.1-windows-portable"]
    require(win094["file_count"] == win0941["file_count"], "Windows upgrade package file set changed")
    require(win094["sentinel_jpgs"] == win0941["sentinel_jpgs"] == 81, "Windows sentinel tile count")
    print(
        "Artifacts and manifests verified: "
        + ", ".join(f"{key}={results['manifests'][key]['file_count']}" for key in EXPECTED_MANIFESTS)
    )


def check_linux_logs(results: dict) -> None:
    checks = results["checks"]["linux"]
    require(checks["terrain_albedo_in_packages"] is False, "Linux terrain_albedo check")
    require(checks["terrain_albedo_excluded_from_manifests"] is True, "Linux manifest terrain_albedo check")
    require(checks["desktop_sentinel_tiles"] == 81, "Linux desktop sentinel tile count")
    require(checks["licenses_included"] is True, "Linux licenses check")
    for flag in (
        "read_only_prefix_doctor_ok",
        "read_only_prefix_headless_ok",
        "relocated_doctor_ok",
        "relocated_headless_ok",
        "upgrade_preserved_user_files",
        "installed_bundle_verified_094",
        "installed_bundle_verified_0941",
        "desktop_studio_links_resolved",
    ):
        require(checks[flag] is True, f"Linux check failed: {flag}")
    require(checks["desktop_studio_invalid_exit"] == 2, "Linux desktop invalid-config exit code")

    require("Installed KestrelSim to" in read_log("linux/install-094.log"), "Linux install log")
    require("User data preserved at" in read_log("linux/install-094.log"), "Linux install user data log")
    require("OK x500" in read_log("linux/doctor-x500-094.log"), "Linux doctor x500")
    require("OK kestrel-e" in read_log("linux/doctor-kestrel-e-094.log"), "Linux doctor kestrel-e")
    require("finished at sim_time=5.000s, tick=1250" in read_log("linux/headless-5s-094.log"), "Linux headless 5 s")
    require("OK x500" in read_log("linux/relocated-doctor-094.log"), "Linux relocated doctor")
    require("finished at sim_time=5.000s, tick=1250" in read_log("linux/relocated-headless-094.log"), "Linux relocated headless")
    require("OK kestrel-e" in read_log("linux/readonly-doctor-0941.log"), "Linux read-only doctor")
    require("finished at sim_time=2.000s, tick=500" in read_log("linux/readonly-headless-0941.log"), "Linux read-only headless")
    require("OK x500" in read_log("linux/desktop-relocated-doctor.log"), "Linux desktop relocated doctor")
    require("kestrel-studio exit=2" in read_log("linux/desktop-studio-invalid.log"), "Linux desktop invalid config exit")
    require("libudev.so.1" in read_log("linux/desktop-ldd.log"), "Linux desktop libudev link")
    require("libasound.so.2" in read_log("linux/desktop-ldd.log"), "Linux desktop libasound link")
    require("not found" not in read_log("linux/desktop-ldd.log"), "Linux desktop unresolved shared library")
    require("headless files: 37 desktop files: 138 upgrade files: 37" in read_log("linux/layout-check.log"), "Linux layout log")
    require("desktop sentinel tiles: 81; terrain_albedo excluded; licenses included" in read_log("linux/layout-check.log"), "Linux assets log")
    require("upgraded manifest version: 0.9.4.1 files: 37" in read_log("linux/upgrade-0941-manifest.log"), "Linux upgrade manifest")
    for rel in ("linux/upgrade-0941-user-preserved.log", "linux/readonly-user-preserved.log"):
        lines = [line for line in read_log(rel).splitlines() if line.strip()]
        require(len(lines) == 3 and all(line.endswith(": OK") for line in lines), f"Linux preserved files: {rel}")
    for rel in (
        "linux/verify-installed-094.log",
        "linux/verify-installed-0941.log",
        "linux/verify-kestrel-sim-0.9.4-linux-headless.log",
        "linux/verify-kestrel-sim-0.9.4-linux-desktop.log",
        "linux/verify-kestrel-sim-0.9.4.1-linux-headless.log",
    ):
        require("files OK" in read_log(rel), f"Linux bundle verify log: {rel}")
    for rel in (
        "linux/sha256-kestrel-sim-0.9.4-linux-headless.log",
        "linux/sha256-kestrel-sim-0.9.4-linux-desktop.log",
        "linux/sha256-kestrel-sim-0.9.4.1-linux-headless.log",
    ):
        lines = [line for line in read_log(rel).splitlines() if line.strip()]
        require(lines and all(line.endswith(": OK") for line in lines), f"Linux checksum log: {rel}")
    print("Linux clean-environment, relocation, read-only, desktop and upgrade evidence verified")


def check_windows_and_wsl(results: dict) -> None:
    windows = results["checks"]["windows"]
    for flag in (
        "zip_and_install_verified",
        "headless_help_ok",
        "install_ps1_upgrade_preserved_user_files",
        "installed_bundle_verified_094",
        "installed_bundle_verified_0941",
    ):
        require(windows[flag] is True, f"Windows check failed: {flag}")
    require(windows["install_ps1_seeded_configs"] == 6, "Windows seeded config count")
    require(windows["invalid_config_exit"] not in (0, None), "Windows invalid config exit")

    wsl = results["checks"]["wsl"]
    require(wsl["first_run_installed"] is True and wsl["first_run_version"] == "0.9.4", "WSL first install")
    require(wsl["repeat_run_no_reinstall"] is True, "WSL repeat run")
    require(wsl["env_forwarded_wsl_home_user_log"] is True, "WSLENV forwarding")
    require(wsl["wslpath_with_spaces_ok"] is True, "WSL wslpath with spaces")
    require(wsl["upgrade_version"] == "0.9.4.1" and wsl["upgrade_preserved_user_files"] is True, "WSL upgrade")
    require(wsl["repeat_after_upgrade_no_reinstall"] is True, "WSL repeat after upgrade")

    require("Installed KestrelSim" in read_log("windows/install-ps1-094.log"), "install.ps1 log")
    require("Verified bundle" in read_log("windows/verify-windows-094.log"), "Windows verify log")
    require("Verified bundle" in read_log("windows/verify-installed-094.log"), "Windows installed verify log")
    require("missing-config.json" in read_log("windows/start-portable-invalid-config.log"), "Portable invalid config log")
    require("kestrel_headless" in read_log("windows/windows-kestrel-headless-help.log"), "Windows headless help log")
    require("0.9.4.1" in read_log("windows/install-ps1-upgrade-0941.log") or "Installed KestrelSim" in read_log("windows/install-ps1-upgrade-0941.log"), "install.ps1 upgrade log")

    first = read_log("windows/wsl-cmd-first-094.log")
    repeat = read_log("windows/wsl-cmd-repeat-094.log")
    upgrade = read_log("windows/wsl-cmd-upgrade-0941.log")
    repeat2 = read_log("windows/wsl-cmd-repeat-0941.log")
    require("Installed KestrelSim" in first and "OK x500" in first, "WSL first run log")
    require("installed" in first.lower() and "Diagnostics" in first, "WSL first run diagnostics/log-dir evidence")
    require("OK x500" in repeat and "Installed KestrelSim" not in repeat, "WSL repeat run log")
    require("Installed KestrelSim" in upgrade and "OK x500" in upgrade, "WSL upgrade run log")
    require("OK x500" in repeat2 and "Installed KestrelSim" not in repeat2, "WSL repeat after upgrade log")
    state_first = read_log("windows/wsl-state-first.log")
    require('"forwarded_log_dir": true' in state_first, "WSL forwarded KESTREL_LOG_DIR state")
    state_upgraded = read_log("windows/wsl-state-upgraded.log")
    require('"prefix_version": "0.9.4.1"' in state_upgraded, "WSL upgraded state")
    print("Windows portable and WSL2 embedded-runtime evidence verified")


def check_workspace_tests(results: dict) -> None:
    log = read_log("linux/ubuntu-cargo-test.log")
    suites = []
    for line in log.splitlines():
        match = re.match(r"test result: (\w+)\. (\d+) passed; (\d+) failed; (\d+) ignored;", line.strip())
        if match:
            suites.append((match.group(1), int(match.group(2)), int(match.group(3)), int(match.group(4))))
    require(len(suites) >= 5, "Ubuntu cargo test suites missing")
    require(all(status == "ok" and failed == 0 for status, _, failed, _ in suites), "Ubuntu cargo test failure")
    passed = sum(p for _, p, _, _ in suites)
    ignored = sum(i for _, _, _, i in suites)
    require(passed == 113 and ignored == 5, f"Ubuntu cargo test totals: {passed} passed, {ignored} ignored")
    record = results["checks"]["workspace"]["ubuntu_cargo_test"]
    require(record["passed"] == passed and record["failed"] == 0 and record["ok"] is True, "Ubuntu cargo test record")

    pytest_log = read_log("linux/python-package-release-tests.log")
    require("Ran 2 tests" in pytest_log and "\nOK\n" in ("\n" + pytest_log.replace("\r\n", "\n")), "Python package tests log")
    py_record = results["checks"]["workspace"]["python_package_release_tests"]
    require(py_record["tests"] == 2 and py_record["ok"] is True, "Python package tests record")
    print(f"Workspace tests verified: Ubuntu cargo test {passed} passed / {ignored} ignored, Python package tests 2 passed")


def main() -> None:
    index = load(ROOT / "media.json")
    check_files(index)
    results = load(ROOT / "results.json")
    check_artifacts_and_manifests(results)
    check_linux_logs(results)
    check_windows_and_wsl(results)
    check_workspace_tests(results)


if __name__ == "__main__":
    main()
