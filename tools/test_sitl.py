import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from sitl import box_plan, check, main, read_home


class DoctorTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        build = root / "build/px4_sitl_default"
        for file in ("etc/init.d-posix/px4-rc.mavlinksim",
                     "etc/init.d-posix/airframes/4001_gz_x500",
                     "src/lib/version/build_git_version.h",
                     "bin/px4", "bin/px4-simulator_mavlink", "sim"):
            path = build / file
            path.parent.mkdir(exist_ok=True, parents=True)
            path.touch(mode=0o755)
        self.args = SimpleNamespace(px4=root, model="x500", qgc=None, sim=build / "sim")
        self.build = build

    @patch("sitl.socket.socket")
    def test_source_directory_and_busy_port(self, sock):
        with patch("sitl.subprocess.run", return_value=SimpleNamespace(stdout="")):
            check(self.args)
            self.assertEqual(self.args.px4, self.build)
            sock.return_value.__enter__.return_value.bind.side_effect = OSError("busy")
            with self.assertRaisesRegex(ValueError, "4560"):
                check(self.args)

    @patch("sitl.subprocess.run")
    def test_missing_library(self, run):
        run.return_value.stdout = "libgz-utils2.so.2 => not found"
        with self.assertRaisesRegex(ValueError, "libgz-utils2"):
            check(self.args)

    def test_wrong_airframe(self):
        self.args.model = "kestrel-e"
        with self.assertRaisesRegex(ValueError, "1032"):
            check(self.args)

    def test_no_launch_on_doctor(self):
        with patch("sitl.check", return_value=[]), patch("sitl.x500") as launch:
            self.assertEqual(main("doctor", ["x500", "--px4", str(self.build)]), 0)
            launch.assert_not_called()

class HomeTests(unittest.TestCase):
    def test_shifted_plan(self):
        home = dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11)
        plan = box_plan(home)["mission"]
        self.assertEqual(plan["plannedHomePosition"][:2], [48.55614, -123.38194])
        self.assertAlmostEqual(plan["plannedHomePosition"][2], 19.35)
        items = plan["items"]
        self.assertEqual(len(items), 31)
        self.assertEqual(items[0]["params"][4:], [48.55614, -123.38194, 60])
        self.assertGreater(items[26]["params"][4], 48.557)
        self.assertLess(items[27]["params"][5], -123.382)
        self.assertEqual(items[-1]["command"], 20)

    def test_invalid_home(self):
        with tempfile.TemporaryDirectory() as d:
            cfg = Path(d) / "invalid.json"
            cfg.write_text('{"home":{"lat_deg":91,"lon_deg":0,"alt_msl":0}}')
            with self.assertRaises(ValueError):
                read_home(cfg)
