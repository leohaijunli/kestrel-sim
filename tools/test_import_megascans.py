"""Synthetic fixtures only. Run with python tools/test_import_megascans.py."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

import import_megascans as packs


class LocalPacks(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        target = patch.object(packs, "ROOT", self.root)
        target.start()
        self.addCleanup(target.stop)

    def test_grass_variants(self):
        archive = self.root / "grass.zip"
        data = dict(
            nodes=[dict(name="SM_rbptq_Var" + v + level)
                   for v in "ABC" for level in ("", "_LOD1", "_LOD2")],
            materials=[{}],
            buffers=[dict(uri="../rbptq_tier_2.bin")],
            images=[dict(uri="../Textures/T_rbptq_2K_B-O.png")],
        )
        with ZipFile(archive, "w") as z:
            z.writestr("standard/rbptq_tier_2_nonUE.gltf", json.dumps(data))
            z.writestr("rbptq_tier_2.bin", b"mesh")
            z.writestr("Textures/T_rbptq_2K_B-O.png", b"texture")
        packs.install(archive, True)
        scene = json.loads((self.root / "grass/scene.gltf").read_text())
        self.assertEqual([s["nodes"] for s in scene["scenes"]],
                         [[0], [3], [6], [1], [4], [7]])
        self.assertEqual(scene["materials"][0]["alphaMode"], "MASK")
        for ref in scene["buffers"] + scene["images"]:
            self.assertTrue((self.root / "grass" / ref["uri"]).is_file())

    def test_reject_escape(self):
        archive = self.root / "moss.zip"
        with ZipFile(archive, "w") as z:
            z.writestr("vi2ldcomw_tier_2.gltf", json.dumps(
                dict(buffers=[], images=[dict(uri="../../unexpected")])
            ))
        with self.assertRaises(ValueError):
            packs.install(archive, False)
        self.assertFalse((self.root / "moss/scene.gltf").exists())


if __name__ == "__main__":
    unittest.main()
