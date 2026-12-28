import json
from pathlib import Path
import subprocess
import sys
import unittest
import random
from python.jsbsim_bridge import Vehicle


class WeatherTests(unittest.TestCase):
    def test_catalog(self):
        spec = dict(model="F450", control="quad_x", weather=dict(
            pressure_hpa=1013.25, temperature_c=15., humidity_pct=45.))
        req = dict(dt=.004, vehicles=[spec], catalog=True)
        out = subprocess.run([sys.executable, str(Path(__file__).with_name("jsbsim_bridge.py"))],
                             input=json.dumps(req)+"\n", capture_output=True, text=True, timeout=30)
        data = json.loads(out.stdout)
        self.assertTrue(data.get("ok"), data.get("error"))
        self.assertGreater(len(data["catalog"]), 50)

    def test_humidity_after_initialization(self):
        import jsbsim
        weather = dict(pressure_hpa=1000., temperature_c=20., humidity_pct=65.)
        vehicle = Vehicle(jsbsim, dict(model="F450", weather=weather), .004)
        self.assertTrue(vehicle.fdm.run())
        self.assertAlmostEqual(vehicle.fdm["atmosphere/RH"], 65., places=4)

    def test_wind(self):
        def run(seed, turbulence):
            v = Vehicle.__new__(Vehicle)
            v.weather = {"turbulence_mps": turbulence}
            v.rng = random.Random(seed)
            v.dt = .004
            v.weather_time = 0.
            v.noise = [0.] * 3
            values = []
            v.set = lambda _, x: values.append(x)
            for _ in range(20):
                v.apply_wind([0., 0., 0.])
            return values
        self.assertEqual(run(0, 0), [0.] * 60)
        self.assertEqual(run(42, 1), run(42, 1))
        self.assertNotEqual(run(42, 1), run(43, 1))
