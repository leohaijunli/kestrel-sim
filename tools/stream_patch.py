"""Fixed Saanich Z19 cache. Fetch a 400 m square, reject missing Esri tiles."""

import concurrent.futures
import io
import math
import os
from pathlib import Path
import sys
import tempfile
import urllib.request
from PIL import Image, ImageFilter

ROOT = Path(__file__).resolve().parents[1] / "assets" / "_cache"
URL = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/19/{}/{}"


def patch(x, z):
    if max(abs(x), abs(z)) > 1400 or x % 200 or z % 200:
        raise ValueError("Outside the supported Saanich cache grid")
    ROOT.mkdir(exist_ok=True)
    target = ROOT / f"saanich19_{x}_{z}.jpg"
    if target.exists():
        with Image.open(target) as im:
            if im.size == (2048, 2048):
                im.verify()
                return
    size = 256 * 2**19
    lat = math.radians(48.55614)
    mpp = math.tau * 6378137 * math.cos(lat) / size
    col = round(size * (180 - 123.38194) / 360 + (x - 200) / mpp)
    row = round(size * (1 - math.asinh(math.tan(lat)) / math.pi) / 2 + (z - 200) / mpp)
    n = round(400 / mpp)
    canvas = Image.new("RGB", (n, n))

    def get(ij):
        i, j = ij
        existing = ROOT / f"esri_z19_{i}_{j}.png"
        if existing.is_file():
            data = existing.read_bytes()
        else:
            with urllib.request.urlopen(URL.format(j, i), timeout=6) as response:
                data = response.read(1024 * 1024)
        im = Image.open(io.BytesIO(data)).convert("RGB")
        if im.size != (256, 256) or im.convert("L").getextrema()[0] >= 195:
            raise ValueError("Missing coverage")
        return im, (256 * i - col, 256 * j - row)

    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        for im, pos in pool.map(
            get,
            [
                (i, j)
                for i in range(col // 256, (col + n - 1) // 256 + 1)
                for j in range(row // 256, (row + n - 1) // 256 + 1)
            ],
        ):
            canvas.paste(im, pos)
    with tempfile.NamedTemporaryFile(dir=ROOT, delete=False) as dst:
        canvas.resize((2048, 2048), Image.Resampling.LANCZOS).filter(
            ImageFilter.UnsharpMask(radius=1.6, percent=90, threshold=3)
        ).save(dst, "JPEG", quality=96, subsampling=0)
    os.replace(dst.name, target)


if __name__ == "__main__":
    patch(*map(int, sys.argv[1:]))
