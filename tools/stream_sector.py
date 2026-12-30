"""600 m Saanich sectors. Only georeferenced observations may place new trees."""

import concurrent.futures as futures
import hashlib, io, json, math, os, struct, sys, tempfile, time
from pathlib import Path
from urllib.request import Request, urlopen
import numpy as np
from PIL import Image
import rasterio as rio
from rasterio.warp import transform_bounds, reproject, Resampling
from rasterio.features import rasterize
from scipy.ndimage import gaussian_filter, maximum_filter, binary_dilation
import mapbox_earcut
from saanich_survey import LAT, LON, x0, y0, scale, footprints, ROOT

CACHE = ROOT / "_cache" / "sector1"
BASE = "https://canelevation-dem.s3.ca-central-1.amazonaws.com/hrdem-lidar/BC-Vancouver_Island_Sunshine_Coast_2018-1m-"
MS = "https://minedbuildings.z5.web.core.windows.net/global-buildings/2026-02-03/global-buildings.geojsonl/RegionName=Canada/quadkey=021230000/part-00123-4feead82-d499-422b-94cb-c036c212127a.c000.csv.gz"
SHA = "1edbb5991a77d807b165659817993331fdca97cecce6ff07580ac03fe0db992c"
ESRI = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{}/{}/{}"
R = 372


def get(url, key, start=0, n=None):
    p = CACHE / key
    if p.exists():
        return p.read_bytes()
    for attempt in range(3):
        try:
            headers = {"Range": f"bytes={start}-{start+n-1}"} if n else {}
            with urlopen(Request(url, headers=headers), timeout=15) as r:
                if n and (
                    r.status != 206
                    or not r.headers.get("Content-Range", "").startswith(
                        f"bytes {start}-{start+n-1}/"
                    )
                ):
                    raise ValueError("Bad COG range")
                data = r.read((n or (16000000 if url == MS else 1000000)) + 1)
            if n and len(data) != n:
                raise ValueError("Short range")
            if url == MS and hashlib.sha256(data).hexdigest() != SHA:
                raise ValueError("Footprint checksum")
            if url.startswith(ESRI.split("{")[0]):
                im = Image.open(io.BytesIO(data))
                if im.size != (256, 256) or im.convert("L").getextrema()[0] >= 195:
                    raise ValueError("Missing imagery")
            with tempfile.NamedTemporaryFile(dir=CACHE, delete=False) as tmp:
                tmp.write(data)
            os.replace(tmp.name, p)
            return data
        except (OSError, ValueError):
            if attempt == 2:
                raise
            time.sleep(1 + attempt)


def elevation(layer, x, z, work):
    # Pinned NRCan BigTIFF. Read only the source tile rows intersecting this window.
    url = BASE + layer + ".tif"
    head = get(url, layer + ".index", 0, 8100000)
    offset = struct.unpack_from("<Q", head, 8)[0]
    count = struct.unpack_from("<Q", head, offset)[0]
    tags = {
        t: o
        for t, _, _, o in (
            struct.unpack_from("<HHQQ", head, offset + 8 + 20 * i) for i in range(count)
        )
    }
    if tags[322] != 512 or tags[323] != 512:
        raise ValueError("Unexpected HRDEM grid")
    path = work / (layer + ".tif")
    path.write_bytes(head)
    grid = rio.transform.from_origin(
        x0 + (x - R - 0.5) / scale, y0 - (z - R - 0.5) / scale, 1 / scale, 1 / scale
    )
    side = 2 * R + 1
    with rio.open(path) as src:
        bounds = transform_bounds(
            3857, src.crs, *rio.transform.array_bounds(side, side, grid)
        )
        left, bottom, right, top = bounds
        row, col = src.index(left, top)
        end, last = src.index(right, bottom)

    def blocks(j):
        k = j * ((tags[256] + 511) // 512)
        a = k + (col - 4) // 512
        b = k + (last + 4) // 512
        start = struct.unpack_from("<Q", head, tags[324] + 8 * a)[0]
        stop = (
            struct.unpack_from("<Q", head, tags[324] + 8 * b)[0]
            + struct.unpack_from("<I", head, tags[325] + 4 * b)[0]
        )
        if not 0 < stop - start < 16000000:
            raise ValueError("Invalid HRDEM row")
        return a, b, start, get(url, f"{layer}-{a}-{b}", start, stop - start)

    with futures.ThreadPoolExecutor(3) as pool, path.open("r+b") as f:
        # Remap offsets into a compact temporary file even on non-sparse volumes.
        f.seek(0, 2)
        index = bytearray(head)
        for a, b, pos, data in pool.map(
            blocks, range((row - 4) // 512, (end + 4) // 512 + 1)
        ):
            for tile in range(a, b + 1):
                ptr = tags[324] + 8 * tile
                old = struct.unpack_from("<Q", head, ptr)[0]
                struct.pack_into("<Q", index, ptr, f.tell() + old - pos)
            f.write(data)
        f.seek(0)
        f.write(index)
    out = np.full((side, side), np.nan, np.float32)
    with rio.open(path) as src:
        win = rio.windows.Window(col - 4, row - 4, last - col + 9, end - row + 9)
        reproject(
            src.read(1, window=win),
            out,
            src_transform=src.window_transform(win),
            src_crs=src.crs,
            src_nodata=src.nodata,
            dst_transform=grid,
            dst_crs=3857,
            dst_nodata=np.nan,
            resampling=Resampling.bilinear,
        )
    print(layer, x, z, np.nanmin(out), np.nanmax(out), flush=True)
    return out


def imagery(x, z, zoom=18):
    size = 256 * 2**zoom
    mpp = math.tau * 6378137 * scale / size
    col = round(size * (180 + LON) / 360 + (x - 300) / mpp)
    row = round(
        size * (1 - math.asinh(math.tan(math.radians(LAT))) / math.pi) / 2
        + (z - 300) / mpp
    )
    n = round(600 / mpp)
    canvas = Image.new("RGB", (n, n))

    def tile(ij):
        i, j = ij
        data = get(ESRI.format(zoom, j, i), f"z{zoom}-{i}-{j}")
        return Image.open(io.BytesIO(data)).convert("RGB"), (
            256 * i - col,
            256 * j - row,
        )

    with futures.ThreadPoolExecutor(4) as pool:
        for image, pos in pool.map(
            tile,
            [
                (i, j)
                for i in range(col // 256, (col + n - 1) // 256 + 1)
                for j in range(row // 256, (row + n - 1) // 256 + 1)
            ],
        ):
            canvas.paste(image, pos)
    target = 4096 if zoom == 19 else 2048
    return canvas.resize((target, target), Image.Resampling.LANCZOS)


def inside(x, z, e, s):
    return x - 300 <= e < x + 300 and z - 300 <= s < z + 300


def build(x, z):
    if x % 600 or z % 600 or not 1800 <= max(abs(x), abs(z)) <= 4200:
        raise ValueError("Outside Saanich sector grid")
    CACHE.mkdir(exist_ok=True, parents=True)
    out = CACHE / f"{x}_{z}"
    if out.is_dir():
        return
    with tempfile.TemporaryDirectory(dir=CACHE) as folder, futures.ThreadPoolExecutor(
        2
    ) as pool:
        work = Path(folder)
        photo = pool.submit(imagery, x, z)
        buildings = pool.submit(get, MS, "canada.gz")
        ground = elevation("dtm", x, z, work)
        model = elevation("dsm", x, z, work) - ground
        buildings.result()
        data = features(x, z, ground - 19.11, model, CACHE / "canada.gz")
        dest = work / "ready"
        dest.mkdir()
        photo.result().save(dest / "rgb.jpg", quality=95, subsampling=0)
        (dest / "survey.json").write_text(
            json.dumps(data, allow_nan=False, separators=(",", ":"))
        )
        dest.rename(out)
        print(
            "sector",
            x,
            z,
            len(data["trees"]),
            "trees",
            len(data["buildings"]),
            "buildings",
            flush=True,
        )


def features(x, z, ground, model, source):
    h = np.nan_to_num(model, nan=0.0)
    polys = []
    houses = []
    for poly, est in footprints(source, (x, z), 620):
        polys.append(poly)
        if not inside(x, z, poly.centroid.x, poly.centroid.y):
            continue
        a, b, c, d = map(math.floor, poly.bounds)
        if min(a - x, b - z) < -R or max(c - x, d - z) > R:
            continue
        mask = rasterize(
            [(poly, 1)],
            out_shape=(d - b + 1, c - a + 1),
            transform=rio.Affine.translation(a - 0.5, b - 0.5),
        ).astype(bool)
        win = np.s_[b - z + R : d - z + R + 1, a - x + R : c - x + R + 1]
        if not mask.any():
            continue
        high = np.percentile(h[win][mask], 65)
        if not 2.3 <= high <= 17:
            high = est
        base = np.median(ground[win][mask])
        if not high or not 2.3 <= high <= 17 or not np.isfinite(base):
            continue
        ring = np.round(np.array(poly.exterior.coords)[:-1], 2)
        tris = mapbox_earcut.triangulate_float64(ring, np.array([len(ring)], np.uint32))
        if len(tris) >= 3:
            houses.append(
                dict(
                    ring=ring.tolist(),
                    triangles=tris.tolist(),
                    height=round(float(high), 2),
                    base=round(float(base), 2),
                )
            )
    roof = np.zeros_like(h, dtype=bool)
    if polys:
        roof = binary_dilation(
            rasterize(
                [(p, 1) for p in polys],
                out_shape=h.shape,
                transform=rio.Affine.translation(x - R - 0.5, z - R - 0.5),
            ),
            iterations=3,
        )
    smooth = gaussian_filter(h, 0.8)
    trees = []
    for i, j in zip(
        *np.where((smooth == maximum_filter(smooth, 9)) & (h > 4) & (h < 55) & ~roof)
    ):
        e, s = int(x + j - R), int(z + i - R)
        if not inside(x, z, e, s):
            continue
        patch = model[i - 4 : i + 5, j - 4 : j + 5]
        if (
            np.isfinite(patch).all()
            and (patch > h[i, j] * 0.4).sum() >= 6
            and patch.std() >= 0.7
        ):
            trees.append(
                [e, -s, round(float(ground[i, j]), 3), round(float(h[i, j]), 2)]
            )
    dem = ground[R - 300 : R + 301 : 4, R - 300 : R + 301 : 4]
    missing = ~np.isfinite(dem)
    if missing.any():
        if missing.all():
            raise ValueError("Incomplete terrain")
        # Replace only missing surface vertices, never invent vegetation.
        from scipy.ndimage import map_coordinates

        horizon = (
            np.asarray(Image.open(ROOT / "terrain/farm_horizon.png"), dtype=float) * 0.1
            - 19.11
        )
        i, j = np.where(missing)
        dem = dem.copy()
        dem[missing] = map_coordinates(
            horizon,
            [450 + (z - 300 + i * 4) / 60, 450 + (x - 300 + j * 4) / 60],
            order=1,
        )
        print("Copernicus fallback vertices", x, z, len(i), flush=True)
    return dict(
        lat_deg=LAT,
        lon_deg=LON,
        trees=trees,
        buildings=houses,
        coverage=[],
        fallback_vertices=int(missing.sum()),
        elevation=np.round(dem.astype(float), 2).flatten().tolist(),
        center=[x, z],
    )


if __name__ == "__main__":
    x, z = map(int, sys.argv[1:])
    build(x, z)
    if os.getenv("KESTREL_SECTOR_Z19") == "1":
        target = CACHE / f"{x}_{z}" / "rgb19.jpg"
        if not target.is_file():
            with tempfile.TemporaryDirectory(dir=CACHE) as tmp:
                jpg = Path(tmp) / "rgb19.jpg"
                imagery(x, z, 19).save(jpg, quality=96, subsampling=0)
                os.replace(jpg, target)
                print("sector Z19", x, z, flush=True)
