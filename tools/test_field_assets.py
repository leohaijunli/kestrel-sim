"""Optional validation of local, licensed imports. Run after import_field.py."""
import json
import struct
import unittest

from import_megascans import ROOT


@unittest.skipUnless((ROOT / "meadow.png").exists(), "local Quixel pack absent")
class FieldAssets(unittest.TestCase):
    def test_pbr_channels(self):
        from PIL import Image
        for pack in ("meadow", "soil"):
            for suffix, mode in (("", "RGB"), ("_detail", "RGBA")):
                with Image.open(ROOT / f"{pack}{suffix}.png") as texture:
                    self.assertEqual(texture.size, (2048, 2048))
                    self.assertEqual(texture.mode, mode)
                    self.assertTrue(all(lo < hi for lo, hi in texture.getextrema()))
                    texture.load()

    def test_aspen_geometry(self):
        for name in ("aspenA", "aspenB"):
            data = (ROOT / (name + ".glb")).read_bytes()
            signature, version, size, length, kind = struct.unpack_from("<4sIII4s", data)
            self.assertEqual((signature, version, size, kind), (b"glTF", 2, len(data), b"JSON"))
            doc = json.loads(data[20:20+length])
            primitive = doc["meshes"][0]["primitives"][0]
            attrs = primitive["attributes"]
            positions = doc["accessors"][attrs["POSITION"]]
            self.assertTrue(9 < positions["max"][1] < 17)
            self.assertAlmostEqual(positions["min"][1], 0, delta=.1)
            self.assertIn("COLOR_0", attrs)
            self.assertIn("NORMAL", attrs)
            self.assertTrue(doc["materials"][primitive["material"]]["doubleSided"])

    def test_willow_variants(self):
        path = ROOT / "willow"
        doc = json.loads((path / "scene.gltf").read_text())
        self.assertEqual(len(doc["scenes"]), 3)
        for scene in doc["scenes"]:
            self.assertEqual(len(scene["nodes"]), 1)
            self.assertNotIn("LOD3", doc["nodes"][scene["nodes"][0]]["name"])
        for ref in doc["images"] + doc["buffers"]:
            self.assertTrue((path / ref["uri"]).is_file())


if __name__ == "__main__":
    unittest.main()
