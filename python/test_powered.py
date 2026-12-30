import csv
import json
import tempfile
import math
import unittest
from pathlib import Path
from rail import simulate, ROOT
from powered import validate, aircraft, Pilot


class PoweredTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ROOT / "config/powered.json").read_text())
        self.p = self.cfg["powered"]

    def test_bad_aircraft_and_stall(self):
        for invalid in [
            dict(ixx=22),
            dict(cm_alpha=1),
            dict(speed_mps=10),
            dict(efficiency=1.3),
            dict(motor_tau_s=0),
        ]:
            with self.assertRaises(ValueError):
                validate({**self.p, **invalid})

    def test_motor_and_surface_response(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = aircraft(tmp, self.p)
            f["ic/h-agl-ft"] = 200
            f["ic/u-fps"] = 60
            f["ic/phi-deg"] = 10
            f["ic/theta-deg"] = -3
            self.assertTrue(f.run_ic())
            pilot = Pilot(self.p)
            pilot.step(f, 0, 0.004)
            self.assertGreater(pilot.data[0], 0)
            self.assertLess(pilot.data[0], self.p["max_thrust_n"])
            self.assertLess(pilot.act[1], 0)
            self.assertGreater(pilot.act[2], 0)
            self.assertGreater(pilot.act[3], 0)
            self.assertLess(f["external_reactions/mx/magnitude-lbsft"], 0)
            self.assertGreater(f["external_reactions/my/magnitude-lbsft"], 0)
            self.assertGreater(f["external_reactions/mz/magnitude-lbsft"], 0)

    def test_held_targets_and_elapsed_time(self):
        for steps in (1, 2, 4, 8):
            with tempfile.TemporaryDirectory() as tmp:
                f = aircraft(tmp, self.p)
                f["ic/h-agl-ft"] = 200
                f["ic/u-fps"] = 60
                self.assertTrue(f.run_ic())
                pilot = Pilot(self.p)
                pilot.external = [0.5, 0.2, 0, 0]
                pilot.advance(f, 0, 0.004, steps)
                self.assertAlmostEqual(f.get_sim_time(), 0.004)
                for i, tau in enumerate(("motor_tau_s", "servo_tau_s")):
                    self.assertAlmostEqual(
                        pilot.act[i],
                        pilot.external[i] * (1 - math.exp(-0.004 / self.p[tau])),
                    )
                for bad in (0, True, 3, 2.0):
                    with self.assertRaises(ValueError):
                        pilot.advance(f, 0, 0.004, bad)

    def test_nonlinear_mission(self):
        self.cfg.update(fw_substeps=4, fw_aero="nonlinear")
        self.check_mission()

    def test_full_mission(self):
        self.check_mission()

    def check_mission(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "flight.csv"
            report = simulate(self.cfg, path)
            with path.open() as fh:
                rows = list(csv.DictReader(fh))
        self.assertEqual(
            list(dict.fromkeys(row["mode"] for row in rows)),
            ["LOCKED", "RAIL", "CLIMB", "CRUISE", "ORBIT"],
        )
        self.assertGreaterEqual(report["turn_deg"], 360)
        self.assertLess(report["turn_deg"], 360.1)
        self.assertAlmostEqual(report["orbit_s"] - report["cruise_s"], 12, delta=0.0041)
        for i, r in enumerate(rows):
            self.assertAlmostEqual(float(r["time_s"]), i * 0.004)
            self.assertTrue(all(abs(float(r["act" + str(j)])) <= 1 for j in range(4)))
            if r["mode"] in ["LOCKED", "RAIL"]:
                self.assertEqual(float(r["thrust_n"]), 0)
            if r["mode"] in ["CRUISE", "ORBIT"]:
                self.assertLess(abs(float(r["alt_rel_m"]) - 60), 1)
                speed = math.hypot(
                    *(float(r[k]) for k in ("vn_mps", "ve_mps", "vd_mps"))
                )
                self.assertLess(abs(speed - 19), 1)


if __name__ == "__main__":
    unittest.main()
