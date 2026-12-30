"""Project a LiDAR DTM onto the local north-up imagery grid used by Bevy.

Requires a rasterio-readable DTM in metres. For missing samples fall back to the existing Copernicus height map.
The generated patch is for rendering, not collision or navigation.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import rasterio
from rasterio.warp import reproject, transform, Resampling
from rasterio.transform import from_origin
from PIL import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dtm")
    parser.add_argument("--source", required=True)
    parser.add_argument("--licence", required=True)
    parser.add_argument("--terrain", type=Path, default=Path("assets/terrain"))
    parser.add_argument("--size", type=int, default=3001)
    args = parser.parse_args()
    meta = json.loads((args.terrain / "terrain_meta.json").read_text())
    lat, lon = (meta["site"][k] for k in ("lat_deg", "lon_deg"))
    # Match the local metres-per-pixel convention in fetch_scene.build_albedo.
    x, y = transform("EPSG:4326", "EPSG:3857", [lon], [lat])
    n = args.size
    if not 3 <= n <= 8193:
        parser.error("--size must be between 3 and 8193")
    step = meta["patch_m"] / (n - 1) / np.cos(np.deg2rad(lat))
    grid = from_origin(x[0] - n * step / 2, y[0] + n * step / 2, step, step)

    def read(path):
        out = np.empty((n, n), dtype=np.float32)
        with rasterio.open(path) as src:
            reproject(rasterio.band(src, 1), out, dst_crs="EPSG:3857",
                      dst_transform=grid, dst_nodata=np.nan,
                      resampling=Resampling.bilinear)
        return out

    surface = read(args.dtm)
    coverage = float(np.isfinite(surface).mean())
    if not np.isfinite(surface[n // 2, n // 2]):
        parser.error("The DTM does not cover the home point")
    print(f"DTM coverage {np.isfinite(surface).mean():.2%}, home {surface[n//2,n//2]:.2f} m")
    fallback = np.asarray(Image.open(args.terrain / "terrain_height.png").convert("F")
                          .resize((n, n), Image.Resampling.BILINEAR))
    # Use the same georeferenced grid as the streamed sectors. The older
    # 300 px fallback can place inland heights on offshore no-data pixels.
    horizon = args.terrain / "farm_horizon.png"
    if (lat,lon)==(48.55614,-123.38194) and meta["patch_m"]==3000 and horizon.is_file():
        from scipy.ndimage import map_coordinates
        dem = np.asarray(Image.open(horizon), dtype=float)
        if dem.shape != (901,901):
            raise ValueError("Unexpected Saanich horizon grid")
        i,j=np.where(~np.isfinite(surface))
        def index(k):
            return 450+(k/(n-1)-0.5)*50
        fallback=fallback.copy()
        fallback[i,j]=(500+0.1*map_coordinates(dem,[index(i),index(j)],order=1))*65.535
    encoded = np.where(np.isfinite(surface), (surface + 500) * 65.535, fallback)
    Image.fromarray(encoded.clip(0, 65535).round().astype(np.uint16)).save(
        args.terrain / "terrain_surface.png")
    meta["surface"] = dict(file="terrain_surface.png", px=[n, n], source=args.source,
                           licence=args.licence, coverage=round(coverage, 4))
    (args.terrain / "terrain_meta.json").write_text(json.dumps(meta, indent=2) + "\n")


if __name__ == "__main__":
    main()
