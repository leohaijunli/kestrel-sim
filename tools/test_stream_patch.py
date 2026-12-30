"""Exercise the imagery cache without connecting to an imagery provider."""
import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from PIL import Image

import stream_patch


def tile(color):
    buf = io.BytesIO()
    Image.new("RGB", (256, 256), color).save(buf, "PNG")
    return buf.getvalue()


class CacheTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        change = patch.object(stream_patch, "ROOT", self.root)
        change.start()
        self.addCleanup(change.stop)

    @patch("urllib.request.urlopen")
    def test_cache_hit(self, fetch):
        pixels = tile("#51703d")
        fetch.side_effect = lambda *a, **kw: io.BytesIO(pixels)
        stream_patch.patch(1000, 0)
        self.assertTrue(fetch.called)
        with Image.open(self.root / "saanich19_1000_0.jpg") as im:
            self.assertEqual(im.size, (2048, 2048))
            im.load()
        fetch.reset_mock()
        stream_patch.patch(1000, 0)
        fetch.assert_not_called()

    @patch("urllib.request.urlopen")
    def test_off_grid(self, fetch):
        for x, z in [(0, 1600), (-1600, 0), (15, 0)]:
            with self.assertRaises(ValueError):
                stream_patch.patch(x, z)
        fetch.assert_not_called()

    @patch("urllib.request.urlopen")
    def test_missing_or_interrupted(self, fetch):
        pixels = tile("white")
        fetch.side_effect = lambda *a, **kw: io.BytesIO(pixels)
        with self.assertRaisesRegex(ValueError, "Missing coverage"):
            stream_patch.patch(0, 0)
        fetch.side_effect = TimeoutError
        with self.assertRaises(TimeoutError):
            stream_patch.patch(0, 0)
        self.assertEqual(list(self.root.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
