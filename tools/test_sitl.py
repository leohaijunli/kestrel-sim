import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from sitl import check, main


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
