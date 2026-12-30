import json
import math
import unittest
from rail import ROOT
from fw_aero import coefficients, level_trim


class PolarTest(unittest.TestCase):
    def setUp(self):
        self.p = json.loads((ROOT / "config/powered.json").read_text())["powered"]

    def test_level_balance(self):
        for rho in (1.1, 1.215733, 1.25):
            for model in ("linear", "nonlinear"):
                p = self.p
                a, cmd = level_trim(p, rho, 9.81, model)
                self.assertTrue(all(abs(x) <= 1 for x in cmd))
                self.assertGreater(cmd[0], 0)
                v = p["speed_mps"]
                cl, cd, cm = coefficients(
                    p, model, a, math.radians(cmd[2] * p["throw_deg"])
                )
                thrust = cmd[0] * min(
                    p["max_thrust_n"] * rho / 1.225, p["power_w"] * p["efficiency"] / v
                )
                qs = 0.5 * rho * v * v * p["area_m2"]
                self.assertAlmostEqual(thrust * math.cos(a), qs * cd)
                self.assertAlmostEqual(
                    qs * cl + thrust * math.sin(a), p["mass_kg"] * 9.81
                )
                self.assertAlmostEqual(cm, 0)

    def test_infeasible(self):
        for params in (dict(speed_mps=9), dict(max_thrust_n=0.1), dict(throw_deg=0.1)):
            with self.assertRaises(ValueError):
                level_trim({**self.p, **params}, 1.2, 9.81)

    def test_static_stall(self):
        def at(deg):
            return coefficients(self.p, "nonlinear", math.radians(deg), 0)

        self.assertLess(at(20)[0], at(9)[0])
        self.assertGreater(at(20)[1], at(9)[1])
        self.assertGreater(at(23)[2], math.radians(23) * self.p["cm_alpha"])
        for i in range(-900, 901):
            c = at(i / 10)
            self.assertTrue(all(map(math.isfinite, c)))
            self.assertGreater(c[1], 0)
            self.assertLess(
                max(abs(x - y) for x, y in zip(c, at(i / 10 + 0.00001))), 0.00001
            )
