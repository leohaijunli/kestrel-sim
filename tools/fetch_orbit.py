"""Local-only Esri inset for the Saanich east field. Never redistribute imagery."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from time import sleep
from PIL import Image, ImageFilter
from fetch_scene import metres_per_pixel, lonlat_to_pixel, fetch_esri_tile


def main():
    root = Path(__file__).resolve().parents[1] / "assets"
    cache = root / "_cache"
    cache.mkdir(exist_ok=True)
    lat, lon = 48.55614, -123.38194
    scale = metres_per_pixel(19, lat)
    x, y = lonlat_to_pixel(lon, lat, 19)
    x0, y0 = round(x + 200 / scale), round(y - 310 / scale)
    size = round(800 / scale)
    canvas = Image.new("RGB", (size, size))

    def fetch(pair):
        i, j = pair
        for attempt in range(3):
            try:
                tile = fetch_esri_tile(19, i, j, cache)
                if tile.convert("L").getextrema()[0] >= 195:
                    raise ValueError(f"Unavailable tile {pair}")
                return tile, (256 * i - x0, 256 * j - y0)
            except OSError:
                if attempt == 2:
                    raise
                sleep(1)

    with ThreadPoolExecutor(6) as pool:
        for im, pos in pool.map(
            fetch,
            [
                (i, j)
                for i in range(x0 // 256, (x0 + size - 1) // 256 + 1)
                for j in range(y0 // 256, (y0 + size - 1) // 256 + 1)
            ],
        ):
            canvas.paste(im, pos)
    canvas.resize((4096, 4096), Image.Resampling.LANCZOS).filter(
        ImageFilter.UnsharpMask(radius=1.6, percent=90, threshold=3)
    ).save(root / "terrain/saanich_orbit.jpg", quality=96, subsampling=0)


if __name__ == "__main__":
    main()
