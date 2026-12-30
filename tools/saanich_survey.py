"""Extend only the outer Saanich survey. Inputs are NRCan DSM, DTM and Microsoft GeoJSONL.gz."""

import gzip, json, math, sys
from pathlib import Path
import numpy as np
import rasterio
from rasterio.transform import from_origin
from rasterio.warp import transform, reproject, Resampling
from rasterio.features import rasterize, shapes
from scipy.ndimage import gaussian_filter, maximum_filter, binary_dilation
from shapely.geometry import Polygon, shape
import mapbox_earcut
from PIL import Image

ROOT = Path(__file__).resolve().parents[1] / "assets"
LAT, LON = 48.55614, -123.38194
scale = math.cos(math.radians(LAT))
(x0,), (y0,) = transform("EPSG:4326", "EPSG:3857", [LON], [LAT])
grid = from_origin(x0 - 1500.5 / scale, y0 + 1500.5 / scale, 1 / scale, 1 / scale)


def read(path):
    out = np.full((3001, 3001), np.nan, np.float32)
    with rasterio.open(path) as src:
        reproject(
            rasterio.band(src, 1),
            out,
            dst_crs="EPSG:3857",
            dst_transform=grid,
            dst_nodata=np.nan,
            resampling=Resampling.bilinear,
        )
    return out


def footprints(path, center=(0, 0), radius=1400):
    (lon0,), (lat0,) = transform(
        "EPSG:3857", "EPSG:4326", [x0 + center[0] / scale], [y0 - center[1] / scale]
    )
    with gzip.open(path, "rt") as stream:
        for row in stream:
            data = json.loads(row)
            ring = data["geometry"]["coordinates"][0]
            lon, lat = ring[0]
            if (
                abs(lat - lat0) > (radius + 300) / 110000
                or abs(lon - lon0) > (radius + 300) / 72000
            ):
                continue
            xx, yy = transform("EPSG:4326", "EPSG:3857", *zip(*ring))
            poly = Polygon(
                [((x - x0) * scale, (y0 - y) * scale) for x, y in zip(xx, yy)]
            )
            if not poly.is_valid or poly.area < 15 or poly.area > 15000:
                continue
            if (
                math.hypot(poly.centroid.x - center[0], poly.centroid.y - center[1])
                > radius
            ):
                continue
            yield poly, data["properties"].get("height", -1)


def build(dsm, dtm, source):
    model = read(dsm) - read(dtm)
    heights = np.where(np.isfinite(model), model, 0.0)
    ground = (
        np.asarray(Image.open(ROOT / "terrain/terrain_surface.png"), float) / 65.535
        - 500
        - 19.11
    )
    houses = []
    polys = []
    for poly, est in footprints(source):
        polys.append(poly)
        # Existing western farm buildings are modelled separately.
        if -452 < poly.centroid.x < -300 and -475 < poly.centroid.y < -185:
            continue
        a, b, c, d = map(math.floor, poly.bounds)
        mask = rasterize(
            [(poly, 1)],
            out_shape=(d - b + 1, c - a + 1),
            transform=rasterio.Affine.translation(a - 0.5, b - 0.5),
        ).astype(bool)
        samples = heights[b + 1500 : d + 1501, a + 1500 : c + 1501][mask]
        if not samples.size:
            continue
        h = np.percentile(samples, 65)
        measured = 2.3 <= h <= 17
        if not measured:
            if not est or not 2.3 <= est <= 17:
                continue
            h = est
        verts = np.round(np.array(poly.exterior.coords)[:-1], 2)
        tris = mapbox_earcut.triangulate_float64(
            verts, np.array([len(verts)], dtype=np.uint32)
        )
        if len(tris) < 3:
            continue
        base = np.median(ground[b + 1500 : d + 1501, a + 1500 : c + 1501][mask])
        houses.append(
            dict(
                ring=verts.tolist(),
                triangles=tris.tolist(),
                height=round(float(h), 2),
                base=round(float(base), 2),
                lidar=bool(measured),
            )
        )
    mask = rasterize(
        [(p, 1) for p in polys],
        out_shape=ground.shape,
        transform=rasterio.Affine.translation(-1500.5, -1500.5),
    )
    roof = binary_dilation(mask, iterations=3)
    smooth = gaussian_filter(heights, 0.8)
    peaks = (
        (smooth == maximum_filter(smooth, 9)) & (heights > 4) & (heights < 55) & ~roof
    )
    trees = []
    for i, j in zip(*np.where(peaks)):
        x, y = int(j - 1500), int(1500 - i)
        if not 600 <= math.hypot(x, y) < 1400:
            continue
        patch = model[i - 4 : i + 5, j - 4 : j + 5]
        h = heights[i, j]
        if (
            not np.isfinite(patch).all()
            or (patch > h * 0.4).sum() < 6
            or patch.std() < 0.7
        ):
            continue
        trees.append([x, y, round(float(ground[i, j]), 3), round(float(h), 2)])
    print(
        len(trees),
        "extra crowns",
        len(houses),
        "buildings",
        sum(h["lidar"] for h in houses),
        "lidar heights",
    )
    print(sum(math.hypot(x - 600, y + 90) < 150 for x, y, *_ in trees), "near center")
    # Actual joint DSM/DTM coverage clipped to our 1.4 km processing radius.
    row, col = np.ogrid[-1500:1501, -1500:1501]
    valid = np.isfinite(model) & (row**2 + col**2 < 1400**2)
    lines = []
    for g, _ in shapes(
        valid.astype("uint8"),
        mask=valid,
        transform=rasterio.Affine.translation(-1500.5, -1500.5),
    ):
        outline = shape(g).simplify(1.5)
        for ring in [outline.exterior, *outline.interiors]:
            lines.append(list(ring.coords))
    print(
        "coverage m2",
        valid.sum(),
        "lines",
        len(lines),
        "vertices",
        sum(map(len, lines)),
    )
    meta = dict(lat_deg=LAT, lon_deg=LON, trees=trees, buildings=houses, coverage=lines)
    (ROOT / "tiles/saanich.json").write_text(
        json.dumps(meta, separators=(",", ":")) + "\n"
    )


if __name__ == "__main__":
    build(*sys.argv[1:])
