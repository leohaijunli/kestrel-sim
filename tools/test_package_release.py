"""Unit tests for tools/package_release.py (relocated install, checksums, and upgrade preservation)."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import package_release as pr  # noqa: E402


class PackageReleaseTests(unittest.TestCase):
    def test_build_verify_and_windows_bundle_layout(self):
        with tempfile.TemporaryDirectory() as td:
            base = Path(td)
            fake_target = base / "target"
            fake_target.mkdir()
            for name in ("kestrel_headless.exe", "kestrel-studio.exe", "kestrel-sim.exe"):
                (fake_target / name).write_bytes(b"MZ-stub-" + name.encode())
            fake_linux = base / "linux-target"
            fake_linux.mkdir()
            (fake_linux / "kestrel_headless").write_bytes(b"\x7fELF-stub")
            (fake_linux / "libkestrel_wing_hil.so").write_bytes(b"\x7fELF-so")
            out = base / "dist"
            pr.build_bundle("linux-headless", "0.9.4", fake_linux, out, archive=True)
            wsl_tarball = out / "kestrel-sim-0.9.4-linux-headless.tar.gz"
            self.assertTrue(wsl_tarball.is_file())
            bundle = pr.build_bundle(
                "windows-portable", "0.9.4", fake_target, out, archive=True, wsl_tarball=wsl_tarball
            )
            pr.verify_bundle(bundle)
            for rel in ("python/quad_replay.py", "tools/open_loop.py", "tools/replay_inputs.py",
                        "tools/replay_report.py", "tools/replay_plot.js"):
                self.assertTrue((bundle / rel).is_file(), rel)
            subprocess.run([sys.executable, "-E", "-B", "tools/kestrel.py", "config-gui",
                            "--check", "config/box60.json"], cwd=bundle, check=True, stdout=subprocess.PIPE)
            subprocess.run([sys.executable, "-E", "-B", "tools/kestrel.py", "open-loop", "--help"],
                           cwd=bundle, check=True, stdout=subprocess.PIPE)
            self.assertTrue((out / "kestrel-sim-0.9.4-windows-portable.zip").is_file())
            self.assertTrue((bundle / "Start-KestrelSim-Portable.cmd").is_file())
            self.assertTrue((bundle / "Start-WSL-SITL.cmd").is_file())
            self.assertTrue((bundle / "install.ps1").is_file())
            self.assertTrue((bundle / "wsl/run.sh").is_file())
            self.assertTrue((bundle / "wsl" / wsl_tarball.name).is_file())
            manifest = json.loads((bundle / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["version"], "0.9.4")
            self.assertIn("bin/kestrel_headless.exe", manifest["files"])
            self.assertIn("tools/kestrel.py", manifest["files"])
            for file in ("tools/quickstart.py", "tools/repeat_flights.py", "tools/flight_report.py",
                         "python/fw_aero.py", "tools/x500_perf/continuous_orbit.py"):
                self.assertIn(file, manifest["files"])
            self.assertIn("quickstart", (bundle / "Start-WSL-SITL.cmd").read_text())
            self.assertIn("wsl/run.sh", manifest["files"])
            self.assertIn(f"wsl/{wsl_tarball.name}", manifest["files"])
            self.assertIn("THIRD_PARTY_LICENSES.md", manifest["files"])
            self.assertIn("assets/terrain/sentinel/0_0.jpg", manifest["files"])
            self.assertFalse(any("terrain_albedo" in name for name in manifest["files"]))
            install_ps1 = (bundle / "install.ps1").read_text(encoding="utf-8")
            self.assertIn('"wsl"', install_ps1)
            self.assertIn('"install.ps1"', install_ps1)

            # Windows bundle without the embedded Linux runtime must be rejected
            with self.assertRaises(ValueError):
                pr.build_bundle("windows-portable", "0.9.4", fake_target, out, archive=False)

            # Reject stale/incomplete embedded runtimes before changing an existing bundle.
            wsl_tarball.write_bytes(b"not a package")
            with self.assertRaises(ValueError):
                pr.build_bundle("windows-portable", "0.9.4", fake_target, out, archive=False,
                                wsl_tarball=wsl_tarball)
            pr.verify_bundle(bundle)
            self.assertIn("quickstart --check", (bundle / "Start-WSL-SITL.cmd").read_text())

            # Tampering must fail verification
            (bundle / "config/box60.json").write_text("{}", encoding="utf-8")
            with self.assertRaises(ValueError):
                pr.verify_bundle(bundle)

    def test_linux_headless_bundle_layout_and_verify(self):
        with tempfile.TemporaryDirectory() as td:
            base = Path(td)
            fake_target = base / "target"
            fake_target.mkdir()
            (fake_target / "kestrel_headless").write_bytes(b"\x7fELF-stub")
            (fake_target / "libkestrel_wing_hil.so").write_bytes(b"\x7fELF-so")
            out = base / "dist"
            bundle = pr.build_bundle("linux-headless", "0.9.4", fake_target, out, archive=True)
            pr.verify_bundle(bundle)
            self.assertTrue((out / "kestrel-sim-0.9.4-linux-headless.tar.gz").is_file())
            self.assertTrue((bundle / "kestrel").is_file())
            self.assertTrue((bundle / "install.sh").is_file())
            self.assertIn("install.sh manifest.json", (bundle / "install.sh").read_text(encoding="utf-8"))
            self.assertTrue((bundle / "lib/libkestrel_wing_hil.so").is_file())


if __name__ == "__main__":
    unittest.main()
