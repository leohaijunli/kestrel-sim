"""Estimate tree placements from co-registered 1 m NRCan surface and ground PNGs."""
import argparse
import json
import math
import random
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import maximum_filter, gaussian_filter


def build(dsm, terrain, radius):
    meta = json.loads((terrain / "terrain_meta.json").read_text())
    ground = np.array(Image.open(terrain / "terrain_surface.png"), float)
    top = np.array(Image.open(dsm), float)
    if ground.shape != top.shape or ground.shape != (3001, 3001) or meta["patch_m"] != 3000:
        raise ValueError("Expected matching 3001 x 3001 heights over 3 km")
    heights = (top - ground) / 65.535
    smooth = gaussian_filter(heights, 0.8)
    peaks = (smooth == maximum_filter(smooth, 9)) & (heights > 4)
    rng = random.Random(16)
    children = []
    for row, col in zip(*np.where(peaks)):
        x, y = int(col - 1500), int(1500 - row)
        if not 90 < math.hypot(x, y) < radius:
            continue
        h = heights[row, col]
        patch = heights[row-4:row+5, col-4:col+5]
        # Reject isolated returns and flat roofs.
        if (patch > h * 0.4).sum() < 5 or patch.std() < 0.6:
            continue
        z = ground[row, col] / 65.535 - 500 - meta["pad_height_m"]
        a = rng.uniform(0, math.tau)
        width = min(h, 22) * rng.uniform(.93, 1.28)
        c, s = width * math.cos(a), width * math.sin(a)
        variant = rng.randrange(2) + (2 if rng.random() < (.76 if h < 16 else .35) else 0)
        transform = [c,s,0,0,-s,c,0,0,0,0,h,0,x,y,z,1]
        children.append(dict(transform=[round(t, 5) for t in transform],
                             boundingVolume=dict(sphere=[0,0,.5,.85]),
                             geometricError=0, content=dict(uri=f"tree{variant}.glb")))
    return dict(asset=dict(version="1.1"), extras=meta["site"], geometricError=100,
                root=dict(boundingVolume=dict(sphere=[0,0,0,radius+100]), refine="ADD",
                          geometricError=100, children=children))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dsm", type=Path)
    parser.add_argument("--radius", type=int, default=600, choices=range(100, 1401), metavar="M")
    args = parser.parse_args()
    result = build(args.dsm, Path("assets/terrain"), args.radius)
    print(len(result["root"]["children"]), "candidate trees")
    Path("assets/tiles/tileset.json").write_text(json.dumps(result, separators=(",", ":")))
