"""Crop the N48 W124 Copernicus GLO-30 tile to a metric grid around the farm."""
import argparse
from pathlib import Path

import numpy as np
import rasterio as rio
from rasterio.warp import reproject, Resampling

FARM_CRS = "+proj=aeqd +lat_0=48.55614 +lon_0=-123.38194 +datum=WGS84 +units=m"


def build(tile):
    # 60 m grid aligned with the +/-1500 m boundary. Pixel centres are vertices.
    out = np.full((901, 901), np.nan, dtype="float32")
    with rio.open(tile) as src:
        reproject(rio.band(src, 1), out, dst_crs=FARM_CRS, dst_nodata=np.nan,
                  dst_transform=rio.transform.from_origin(-27030, 27030, 60, 60),
                  resampling=Resampling.bilinear)
    if not np.isfinite(out).all():
        raise ValueError("The DEM must cover the complete farm horizon")
    dest = Path(__file__).resolve().parents[1] / "assets/terrain/farm_horizon.png"
    with rio.open(dest, "w", driver="PNG", width=901, height=901, count=1, dtype="uint16") as f:
        f.write(np.rint(out.clip(0, 6553)*10).astype("uint16"), 1)
    print(dest, out.min(), out.max())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile")
    build(parser.parse_args().tile)
