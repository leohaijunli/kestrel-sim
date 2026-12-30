"""Generate the farm's satellite texture from two Sentinel-2 L2A TCI COGs."""
import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np
from PIL import Image
import rasterio as rio
from rasterio.warp import reproject, Resampling

from build_horizon import FARM_CRS

HASHES = {
    "DU": "e82d310f8b625a4c807891b2067faee98e58d68d978177c63fb067e34d6c8dfe",
    "DV": "8282b489c0ef93ac2195d425d51f9bfb6e6b4d985e1691e56e7ffa8b96bccb23",
}
SIDE = 4096
EXTENT = 54000


def build(paths, tiles=False):
    side = 5400 if tiles else SIDE
    # DEM grid samples are vertices. Texture coordinates span the same outer
    # bounds but raster pixel centres are half a texel inside each edge.
    pixel = EXTENT / side
    transform = rio.transform.from_origin(-EXTENT / 2, EXTENT / 2, pixel, pixel)
    rgb = np.zeros((3, side, side), dtype=np.uint8)
    for tile, path in zip(HASHES, paths):
        digest = sha256()
        with path.open("rb") as src:
            for block in iter(lambda: src.read(1024*1024), b""):
                digest.update(block)
        if digest.hexdigest() != HASHES[tile]:
            raise ValueError(f"Expected S2A_10U{tile}_20240906_0_L2A TCI.tif")
        layer = np.zeros_like(rgb)
        with rio.open(path) as src:
            reproject(rio.band(src, [1, 2, 3]), layer, dst_crs=FARM_CRS,
                      dst_transform=transform, src_nodata=0, dst_nodata=0,
                      resampling=Resampling.bilinear)
        missing = ~rgb.any(axis=0)
        rgb[:, missing] = layer[:, missing]
    if not rgb.any(axis=0).all():
        raise ValueError("Missing Sentinel-2 coverage")
    out = Path(__file__).resolve().parents[1] / "assets/terrain/farm_satellite.jpg"
    if not tiles:
        Image.fromarray(rgb.transpose(1, 2, 0)).save(out, quality=94, subsampling=0)
        return
    # Keep the original overview for fallback and the near-field transition.
    # A tile is 600 native pixels plus 8 shared texels all around (JPEG block aligned).
    target = out.parent / "sentinel"
    target.mkdir(exist_ok=True)
    padded = np.pad(rgb.transpose(1, 2, 0), ((8, 8), (8, 8), (0, 0)), mode="edge")
    v = np.arange(256, dtype=np.float32)[:, None]
    lift = np.rint(v + np.minimum((255 - v) / 166, 1) * [46, 48, 48]).astype("uint8")
    for j in range(9):
        for i in range(9):
            x, y = i * 600, j * 600
            raw = padded[y:y+616, x:x+616]
            tile = lift[raw, np.arange(3)]
            Image.fromarray(tile).save(target / f"{i}_{j}.jpg", quality=96, subsampling=0)
    print(target, rgb.shape)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("du", type=Path)
    parser.add_argument("dv", type=Path)
    parser.add_argument("--tiles", action="store_true")
    args = parser.parse_args()
    build([args.du, args.dv], args.tiles)
