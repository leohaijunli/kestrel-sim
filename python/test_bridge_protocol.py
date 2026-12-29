"""Exercise the actual JSBSim subprocess binary protocol, including RESETS."""
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import unittest


class BridgeProtocol(unittest.TestCase):
    def test_batch_step_reset_shutdown(self):
        # Differing heights make a swapped vehicle or overwritten record visible.
        specs = [dict(model="X500", alt_msl_m=h) for h in (3, 9)]
        hello = json.dumps(dict(dt=.004, vehicles=specs)).encode() + b"\n"
        step = struct.pack("<B12d", 1, .004, 0, 0, 0, *([0] * 8))
        wire = hello + step * 10 + bytes([2]) + step + bytes([3])
        result = subprocess.run([sys.executable, str(Path(__file__).with_name("jsbsim_bridge.py"))],
                                input=wire, capture_output=True, check=True, timeout=20)
        header, data = result.stdout.split(b"\n", 1)
        self.assertTrue(json.loads(header)["ok"])
        rows = list(struct.iter_unpack("<B70d", data))
        self.assertEqual(len(rows), 13)
        for status, *values in rows:
            self.assertEqual(status, 0)
            self.assertTrue(all(map(math.isfinite, values)))
            self.assertAlmostEqual(values[37] - values[2], 6., delta=.01)
        self.assertLess(rows[10][3], rows[0][3])
        self.assertAlmostEqual(rows[11][3], rows[0][3], places=5)
        self.assertAlmostEqual(rows[12][3], rows[1][3], places=5)


if __name__ == "__main__":
    unittest.main()
