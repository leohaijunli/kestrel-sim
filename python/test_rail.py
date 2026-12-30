import csv
import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from rail import ROOT, G, Rail, simulate


class RailTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ROOT / "config/rail.json").read_text())
        self.r = Rail(**self.cfg["rail"])

    def test_hold_and_stall(self):
        _, state = self.r.solve(5)
        self.assertEqual(state(1.0), (0.0, 0.0, 0.0))
        self.assertEqual(state(self.r.release_s)[1], 0.0)
        for kw in (
            {"drive_n": 1},
            {"drag_kg_m": -1},
            {"length_m": 0},
            {"friction": float("nan")},
        ):
            with self.assertRaises(ValueError):
                replace(self.r, **kw).solve(5.0)

    def test_energy_and_exit(self):
        for drag in [0.0, self.r.drag_kg_m]:
            rail = replace(self.r, drag_kg_m=drag)
            end, state = rail.solve(5)
            s, v, _ = state(end)
            self.assertAlmostEqual(s, rail.length_m)
            mass = 5 + rail.cart_kg
            theta = math.radians(rail.elevation_deg)
            work = (
                rail.drive_n
                - mass * G * (math.sin(theta) + rail.friction * math.cos(theta))
            ) * s
            dt = (end - rail.release_s) / 1000
            loss = (
                drag
                * dt
                * sum(
                    state(rail.release_s + (i + 0.5) * dt)[1] ** 3 for i in range(1000)
                )
            )
            self.assertAlmostEqual(work - loss, mass * v * v / 2, places=4)

    def test_release_boundary_and_free_flight(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "track.csv"
            summary = simulate(self.cfg, path)
            with path.open() as f:
                rows = list(csv.DictReader(f))
        for key in [
            "position_error_m",
            "velocity_error_mps",
            "attitude_error_deg",
            "rate_error_rad_s",
        ]:
            self.assertLess(summary[key], 1e-5)
        exit_s = summary["exit_s"]
        for i, row in enumerate(rows):
            t = float(row["time_s"])
            self.assertAlmostEqual(t, i * self.cfg["dt"])
            if t < exit_s:
                self.assertEqual(
                    row["mode"], "LOCKED" if t < self.r.release_s else "RAIL"
                )
                self.assertEqual(float(row["pos_n_m"]), 0)
                self.assertAlmostEqual(
                    -float(row["pos_d_m"]),
                    self.r.cg_height_m
                    + float(row["pos_e_m"])
                    * math.tan(math.radians(self.r.elevation_deg)),
                )
            else:
                self.assertEqual(row["mode"], "GLIDE")
                self.assertEqual(float(row["rail_accel_mps2"]), 0)
        self.assertGreater(summary["peak_m"], summary["exit_height_m"])
        self.assertGreater(float(rows[-1]["vd_mps"]), 0)


if __name__ == "__main__":
    unittest.main()
