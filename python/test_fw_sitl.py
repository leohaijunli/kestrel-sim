import unittest
import numpy as np
from fw_metrics import crossing
from fw_sitl import coords, decode, Flight, qgc_plan
from types import SimpleNamespace
import io
import json
from rail import ROOT


class IntegrationTests(unittest.TestCase):
    def test_mapping(self):
        self.assertEqual(
            decode([0, 0, -0.2, 0, 0.7, -0.3, 0.5, 0.1]), [0.7, 0.4, 0.1, -0.2]
        )
        for x in (float("nan"), -1, 1.2):
            with self.assertRaises(ValueError):
                decode([0] * 4 + [x, 0, 0, 0])

    def test_unwrapped_turns(self):
        yaw = np.unwrap(np.deg2rad([89, 180, 270, 2, 88, 92, 180, 270, 1, 95]))
        a = np.rad2deg(yaw - yaw[0])
        np.testing.assert_allclose(
            crossing(a, np.column_stack((a, a)), 360), [360, 360]
        )
        np.testing.assert_allclose(
            crossing(a, np.column_stack((a, a)), 720), [720, 720]
        )

    def test_qgc_plan_uses_local_coordinates_and_home_relative_height(self):
        cfg = json.loads((ROOT / "config/powered.json").read_text())
        items = qgc_plan(cfg, "local")["mission"]["items"]
        self.assertEqual([item["command"] for item in items], [22, 16, 17])
        for item in items:
            self.assertEqual(item["frame"], 6)
            self.assertAlmostEqual(item["params"][-1], 58.95)
        self.assertEqual(items[-1]["params"][2], 90)
        self.assertEqual(items[-1]["params"][4:6],
                         [n / 1e7 for n in coords(cfg["home"], -90, 600)])

    def test_stop_on_stale_or_disarmed(self):
        cfg = json.loads((ROOT / "config/powered.json").read_text())
        link = SimpleNamespace(
            armed=True,
            qgc=False,
            k=1,
            reply=996000,
            commands=[0.5, 0, 0, 0],
            seq=0,
            control=io.StringIO(),
            tick=lambda *args: None,
        )
        flight = Flight(cfg["powered"], link)
        state = [0.0] * 9
        with self.assertRaisesRegex(RuntimeError, "timestamp"):
            flight.observe(0, state, 0, None)
        link.reply = 1000000
        flight.observe(0, state, 0, None)
        self.assertEqual(flight.external, link.commands)
        link.armed = False
        with self.assertRaisesRegex(RuntimeError, "disarmed"):
            flight.observe(0, state, 0, None)


if __name__ == "__main__":
    unittest.main()
