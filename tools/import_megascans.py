"""Install licensed Fab medium glTF archives locally. Python 3.9+, no dependencies."""
import argparse
import json
import re
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1] / "assets" / "megascans"


def install(archive, grass):
    ident = "rbptq" if grass else "vi2ldcomw"
    source = "standard/rbptq_tier_2_nonUE.gltf" if grass else "vi2ldcomw_tier_2.gltf"
    destination = ROOT / ("grass" if grass else "moss")
    with ZipFile(archive) as z:
        data = json.loads(z.read(source))
        if grass:
            # The default scene overlays three LODs of all three variants.
            nodes = {n["name"]: i for i, n in enumerate(data["nodes"])}
            data["scenes"] = [
                {"name": v, "nodes": [nodes["SM_rbptq_Var" + v]]}
                for v in ("A", "B", "C", "A_LOD1", "B_LOD1", "C_LOD1")
            ]
            data["materials"][0].update(alphaMode="MASK", alphaCutoff=0.4)
        refs = data["buffers"] + data["images"]
        for item in refs:
            uri = item["uri"].removeprefix("../")
            if uri != ident + "_tier_2.bin" and not re.fullmatch(
                rf"Textures/T_{ident}_2K_[A-Za-z_-]+\.png", uri
            ):
                raise ValueError(f"Unexpected asset path {uri!r}")
            if z.getinfo(uri).file_size > 64 * 1024 * 1024:
                raise ValueError("Unexpected medium asset size")
            item["uri"] = uri
        for item in refs:
            path = destination / item["uri"]
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(z.read(item["uri"]))
        scene = destination / "scene.gltf"
        scene.write_text(json.dumps(data), encoding="utf8")
        print(scene)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grass", type=Path)
    parser.add_argument("--moss", type=Path)
    args = parser.parse_args()
    if not (args.grass or args.moss):
        parser.error("Specify --grass and/or --moss")
    if args.grass:
        install(args.grass, True)
    if args.moss:
        install(args.moss, False)
