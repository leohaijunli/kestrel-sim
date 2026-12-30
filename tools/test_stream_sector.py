"""Offline tests of the four-layer sector pipeline."""

import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from shapely.geometry import box
import stream_sector as s


class SectorTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        change = patch.object(s, "CACHE", Path(tmp.name))
        change.start()
        self.addCleanup(change.stop)

    @patch.object(s, "get")
    def test_imagery_levels_share_footprint_and_separate_cache(self, get):
        raw = io.BytesIO()
        s.Image.new("RGB", (256, 256), (60, 95, 37)).save(raw, "PNG")
        get.return_value = raw.getvalue()
        for zoom, size in [(18, 2048), (19, 4096)]:
            get.reset_mock()
            im = s.imagery(600, -1800, zoom)
            self.assertEqual(im.size, (size, size))
            self.assertEqual(im.getextrema(), ((60, 60), (95, 95), (37, 37)))
            for call in get.call_args_list:
                url, key = call.args
                self.assertIn(f"/tile/{zoom}/", url)
                self.assertTrue(key.startswith(f"z{zoom}-"))

    def test_edge_ownership(self):
        for e in (299, 300, 301):
            self.assertEqual(sum(s.inside(x, -1800, e, -1600) for x in (0, 600)), 1)
        self.assertTrue(s.inside(600, -1800, 300, -2100))

    @patch.object(s, "urlopen")
    def test_outside_grid(self, fetch):
        for p in [(0, 0), (1200, 1200), (4800, 0), (1799, 0)]:
            with self.assertRaises(ValueError):
                s.build(*p)
        fetch.assert_not_called()

    @patch.object(s, "footprints", return_value=[])
    def test_no_fill_and_no_duplicate(self, _):
        ground = np.zeros((2 * s.R + 1,) * 2)
        relative = ground.copy()
        relative[s.R - 2 : s.R + 3, s.R - 2 : s.R + 3] = 10
        relative[s.R, s.R] = 16
        data = s.features(600, -1800, ground, relative, None)
        self.assertEqual(data["trees"], [[600, 1800, 0, 16]])
        relative[s.R + 1, s.R] = np.nan
        self.assertEqual(s.features(600, -1800, ground, relative, None)["trees"], [])
        ground[s.R, s.R] = np.nan
        data = s.features(600, -1800, ground, relative, None)
        self.assertEqual(data["fallback_vertices"], 1)
        self.assertEqual(data["trees"], [])
        ground[:] = np.nan
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            s.features(600, -1800, ground, relative, None)

    @patch.object(s, "footprints", return_value=[(box(595, -1805, 605, -1795), 9)])
    def test_roof_is_not_a_tree(self, _):
        a = np.zeros((2 * s.R + 1,) * 2)
        h = a.copy()
        h[s.R - 6 : s.R + 7, s.R - 6 : s.R + 7] = 8
        h[s.R, s.R] = 16
        data = s.features(600, -1800, a, h, None)
        self.assertEqual(data["trees"], [])
        self.assertEqual(data["buildings"][0]["height"], 8)

    @patch.object(s, "urlopen")
    @patch.object(s.time, "sleep")
    def test_range_must_match(self, _, fetch):
        def wrong(*a, **kw):
            f = io.BytesIO(b"abc")
            f.status = 206
            f.headers = {"Content-Range": "bytes 0-2/8"}
            return f

        fetch.side_effect = wrong
        with self.assertRaisesRegex(ValueError, "Bad COG range"):
            s.get(s.BASE + "dtm.tif", "test", 3, 3)
        self.assertFalse((s.CACHE / "test").exists())


if __name__ == "__main__":
    unittest.main()
