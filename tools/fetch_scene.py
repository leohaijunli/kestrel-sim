"""Generate the KestrelSim terrain assets for an ARBITRARY home position.

Fetches:
  * elevation  - Copernicus GLO-30 DEM (ESA/Copernicus open data, 30 m/px),
                 windowed around the requested lat/lon and written as a
                 16-bit PNG heightmap (metres = value/65535*1000 - 500).
  * albedo     - Esri World Imagery tiles (Web Mercator) covering the same
                 patch, downsampled to the render texture size.
  * meta       - terrain_meta.json describing the site / patch / sources.

Licence notes (also in THIRD_PARTY_LICENSES.md):
  * Copernicus GLO-30 DEM          - ESA/Copernicus open data, redistributable.
  * Esri World Imagery             - (c) Esri and its licensors. May be USED
    locally but must NOT be redistributed as a dataset: terrain_albedo.png and
    the raw tile cache are gitignored and must not be committed.

Usage:
  python tools/fetch_scene.py --lat 48.55614 --lon -123.38194
  python tools/fetch_scene.py --config config/kestrel_sim.json
  python tools/fetch_scene.py --lat ... --lon ... --patch-m 3000 \
      --height-px 300 --albedo-px 2048 --zoom 18 --out assets/terrain

Everything is deterministic: the same inputs produce the same files, and the
raw tile/DEM downloads are cached under assets/_cache so reruns are cheap.
"""
import argparse
import json
import math
import urllib.request
import urllib.error
from pathlib import Path

import numpy as np
import rasterio
from rasterio.windows import Window
from PIL import Image

# --- defaults ---------------------------------------------------------------
DEFAULT_PATCH_M = 3000.0
DEFAULT_HEIGHT_PX = 300        # DEM patch written at this resolution
DEFAULT_ALBEDO_PX = 2048       # albedo texture resolution
DEFAULT_ZOOM = 18              # Esri zoom (Web Mercator)
TILE_PX = 256

DEM_TILE_M = 30.0              # Copernicus GLO-30 native pixel size
DEM_BASE = "https://copernicus-dem-30m.s3.amazonaws.com"
ESRI_URL = ("https://server.arcgisonline.com/ArcGIS/rest/services/"
            "World_Imagery/MapServer/tile/{z}/{y}/{x}")
UA = {"User-Agent": "KestrelSim (fetch_scene)"}


def metres_per_pixel(zoom: int, lat: float) -> float:
    return 156543.03392 * math.cos(math.radians(lat)) / (2 ** zoom)


def lonlat_to_pixel(lon: float, lat: float, zoom: int) -> tuple[float, float]:
    n = 2 ** zoom
    x = (lon + 180.0) / 360.0 * n * TILE_PX
    r = math.radians(lat)
    y = (1.0 - math.log(math.tan(r) + 1.0 / math.cos(r)) / math.pi) / 2.0 * n * TILE_PX
    return x, y


def dem_tile_name(lat: float, lon: float) -> str:
    """1x1 degree Copernicus COG tile whose south-west corner band contains the point.

    Convention: `Copernicus_DSM_COG_10_{N|S}{lat_lo:02d}_00_{E|W}{lon_lo:03d}_00_DEM`.
    lat_lo/lon_lo are the magnitude of the tile's SW corner: floor for N/E
    (e.g. lat=48.55 -> N48, spans 48..49), ceil for S/W (lon=-123.38 -> W124,
    spans -124..-123; lat=-48.5 -> S49, spans -49..-48).
    """
    ns = "N" if lat >= 0.0 else "S"
    ew = "E" if lon >= 0.0 else "W"
    lat_lo = int(math.floor(abs(lat))) if lat >= 0.0 else int(math.ceil(abs(lat)))
    lon_lo = int(math.floor(abs(lon))) if lon >= 0.0 else int(math.ceil(abs(lon)))
    return f"Copernicus_DSM_COG_10_{ns}{lat_lo:02d}_00_{ew}{lon_lo:03d}_00_DEM"


def fetch(url: str, timeout: int = 1800) -> bytes:
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def dem_tile_url(tile: str) -> str:
    return f"{DEM_BASE}/{tile}/{tile}.tif"


def find_dem_tile(lat: float, lon: float, cache: Path) -> Path:
    """Locate and download the DEM tile covering the point.

    Tries the tile containing the point first, then the 8 surrounding tiles,
    because DEM tiles at 1x1 degree can be missing along coasts/ice edges and
    the 30 m COG cells extend slightly beyond the named tile.
    """
    cache.mkdir(parents=True, exist_ok=True)
    # Order: the tile containing (lat, lon) is the first candidate.
    offsets = [(0, 0), (-1, -1), (-1, 0), (-1, 1),
               (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    for dlat, dlon in offsets:
        tile = dem_tile_name(lat + dlat, lon + dlon)
        path = cache / f"{tile}.tif"
        if path.exists() and path.stat().st_size > 0:
            return path
        url = dem_tile_url(tile)
        try:
            data = fetch(url, timeout=900)
        except (urllib.error.URLError, urllib.error.HTTPError, OSError):
            continue
        if len(data) < 1000:
            continue
        path.write_bytes(data)
        print(f"  DEM tile: {tile} ({len(data) // 1_000_000} MB)")
        return path
    raise RuntimeError("could not locate a Copernicus GLO-30 DEM tile for "
                       f"lat={lat:.4f} lon={lon:.4f}")


def read_dem_patch(path: Path, lat: float, lon: float, patch_m: float,
                   out_px: int) -> np.ndarray:
    """Window-read the DEM tile centred on (lon, lat), resampled to out_px."""
    with rasterio.open(path) as ds:
        t = ds.transform
        px, py = ~t * (lon, lat)
        half = int((patch_m / DEM_TILE_M) / 2)
        size = half * 2
        win = Window(int(px) - half, int(py) - half, size, size)
        arr = ds.read(1, window=win).astype(np.float32)
    arr[~np.isfinite(arr)] = 0.0
    arr[arr < -1000] = 0.0
    arr = np.clip(arr, -500.0, 500.0)
    img = Image.fromarray(arr, mode="F")
    img = img.resize((out_px, out_px), Image.BILINEAR)
    dem = np.asarray(img, dtype=np.float32)
    # Mild 3x3 box blur so the heightfield has no staircase artefacts.
    pad = np.pad(dem, 1, mode="edge")
    dem = (pad[0:-2, 0:-2] + pad[0:-2, 1:-1] + pad[0:-2, 2:]
           + pad[1:-1, 0:-2] + pad[1:-1, 1:-1] + pad[1:-1, 2:]
           + pad[2:, 0:-2] + pad[2:, 1:-1] + pad[2:, 2:]) / 9.0
    return dem


def fetch_esri_tile(zoom: int, x: int, y: int, cache: Path) -> Image.Image:
    path = cache / f"esri_z{zoom}_{x}_{y}.png"
    if not path.exists():
        url = ESRI_URL.format(z=zoom, y=y, x=x)
        data = fetch(url, timeout=120)
        path.write_bytes(data)
    return Image.open(path).convert("RGB")


def build_albedo(lat: float, lon: float, patch_m: float, zoom: int,
                 out_px: int, cache: Path) -> Image.Image:
    """Mosaic Esri tiles covering the patch, downsampled to out_px."""
    mpp = metres_per_pixel(zoom, lat)
    cx, cy = lonlat_to_pixel(lon, lat, zoom)
    half = int((patch_m / 2) / mpp)
    size = half * 2
    x0, y0 = int(cx) - half, int(cy) - half
    mosaic = Image.new("RGB", (size, size))
    tx0, tx1 = x0 // TILE_PX, (x0 + size) // TILE_PX
    ty0, ty1 = y0 // TILE_PX, (y0 + size) // TILE_PX
    total = (tx1 - tx0 + 1) * (ty1 - ty0 + 1)
    done = 0
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            mosaic.paste(fetch_esri_tile(zoom, tx, ty, cache),
                         (tx * TILE_PX - x0, ty * TILE_PX - y0))
            done += 1
            if done % 50 == 0:
                print(f"  tiles {done}/{total}")
    print(f"  albedo: {size}x{size} px from {done} tiles ({mpp:.3f} m/px)")
    return mosaic.resize((out_px, out_px), Image.LANCZOS)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lat", type=float, help="home latitude (degrees)")
    ap.add_argument("--lon", type=float, help="home longitude (degrees)")
    ap.add_argument("--config", type=Path,
                    help="simulator config JSON whose `home` is used (overrides --lat/--lon)")
    ap.add_argument("--patch-m", type=float, default=DEFAULT_PATCH_M)
    ap.add_argument("--height-px", type=int, default=DEFAULT_HEIGHT_PX)
    ap.add_argument("--albedo-px", type=int, default=DEFAULT_ALBEDO_PX)
    ap.add_argument("--zoom", type=int, default=DEFAULT_ZOOM)
    ap.add_argument("--out", type=Path,
                    default=Path(__file__).resolve().parent.parent / "assets" / "terrain")
    ap.add_argument("--imagery-only", action="store_true",
                    help="Reuse the existing site's coordinates and terrain")
    args = ap.parse_args()
    meta_path = args.out / "terrain_meta.json"
    old = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    if args.imagery_only:
        if not old or args.config or args.lat is not None or args.lon is not None:
            ap.error("--imagery-only requires existing metadata and no site overrides")
        args.lat = old["site"]["lat_deg"]
        args.lon = old["site"]["lon_deg"]
        args.patch_m = old["patch_m"]

    lat, lon = args.lat, args.lon
    if args.config is not None:
        cfg = json.loads(args.config.read_text())
        home = cfg["home"]
        lat = home["lat_deg"]
        lon = home["lon_deg"]
    if lat is None or lon is None or not (-90 <= lat <= 90) or not (-180 <= lon <= 180):
        ap.error("need --lat/--lon (or --config with home) in valid ranges")

    patch_m = float(args.patch_m)
    height_px = int(args.height_px)
    albedo_px = int(args.albedo_px)
    zoom = int(args.zoom)
    out: Path = args.out
    cache: Path = out.parent / "_cache"
    cache.mkdir(parents=True, exist_ok=True)

    out.mkdir(parents=True, exist_ok=True)
    print(f"site {lat:.6f}, {lon:.6f}  patch {patch_m:.0f} m  "
          f"height {height_px}px  albedo {albedo_px}px  zoom {zoom}")

    # ---- 1. DEM heightmap --------------------------------------------------
    if args.imagery_only:
        pad_height = old["pad_height_m"]
        dmin, dmax = old["height"]["range_m"]
    else:
        print("elevation: locating Copernicus GLO-30 tile ...")
        dem_path = find_dem_tile(lat, lon, cache)
        dem = read_dem_patch(dem_path, lat, lon, patch_m, height_px)
        dmin, dmax = float(dem.min()), float(dem.max())
        norm = np.clip((dem + 500.0) / 1000.0, 0.0, 1.0)
        Image.fromarray((norm * 65535).astype(np.uint16)).save(out / "terrain_height.png")
        print(f"  terrain_height.png {height_px}x{height_px}  min {dmin:.1f} max {dmax:.1f} m")

        # Pad elevation = median of the central ~80 m (the flattened landing pad).
        half = height_px // 2
        pad_height = float(np.median(dem[half - 8:half + 8, half - 8:half + 8]))
        print(f"  pad (home ground) elevation ~{pad_height:.1f} m MSL")

    # ---- 2. Esri albedo ----------------------------------------------------
    print("albedo: fetching Esri World Imagery tiles ...")
    albedo = build_albedo(lat, lon, patch_m, zoom, albedo_px, cache)
    albedo.save(out / "terrain_albedo.png")
    print(f"  terrain_albedo.png {albedo_px}x{albedo_px} "
          f"({(out / 'terrain_albedo.png').stat().st_size // 1024} kB)")
    print("  NOTE: gitignored / do not commit or redistribute (Esri licence).")

    # ---- 3. Metadata -------------------------------------------------------
    meta = {
        "site": {
            "lat_deg": lat,
            "lon_deg": lon,
            "description": "auto-generated from simulator config home",
        },
        "patch_m": patch_m,
        "pad_radius_m": 60.0,
        "pad_height_m": round(pad_height, 2),
        "height": {
            "file": "terrain_height.png",
            "px": [height_px, height_px],
            "encoding": "uint16 linear: metres = value/65535*1000 - 500",
            "range_m": [round(dmin, 1), round(dmax, 1)],
            "source": "Copernicus GLO-30 DEM (30 m/px, windowed)",
            "licence": "ESA/Copernicus open data",
        },
        "albedo": {
            "file": "terrain_albedo.png",
            "px": [albedo_px, albedo_px],
            "metres_per_pixel": patch_m / albedo_px,
            "source_zoom": zoom,
            "source_metres_per_pixel": round(metres_per_pixel(zoom, lat), 3),
            "source": "Esri World Imagery (ArcGIS Online tile service)",
            "licence": "(c) Esri and its licensors - use permitted, redistribution NOT permitted",
            "gitignored": True,
        },
        "generator": "tools/fetch_scene.py",
    }
    if args.imagery_only:
        meta = {**old, "albedo": meta["albedo"]}
    elif ("surface" in old and old["patch_m"] == patch_m
          and old["site"]["lat_deg"] == lat and old["site"]["lon_deg"] == lon):
        meta["surface"] = old["surface"]
    meta_path.write_text(json.dumps(meta, indent=2) + "\n")
    print(f"terrain_meta.json written; pad height {pad_height:.1f} m")


if __name__ == "__main__":
    main()
