"""Check an actual Kestrel-E north-route CSV against the streaming sector and DSM."""

import csv, json, tempfile, sys
from pathlib import Path
import numpy as np
from stream_sector import CACHE, build, elevation, R


def analyze(path):
    build(600, -1800)
    sector = json.loads((CACHE / "600_-1800/survey.json").read_text())
    with path.open() as f:
        rows = list(csv.DictReader(f))
    a = np.array(
        [
            [float(r[k]) for k in ["time_s", "pos_n_m", "pos_e_m", "alt_rel_m"]]
            for r in rows
        ]
    )
    if not np.allclose(np.diff(a[:, 0]), 0.004):
        raise ValueError("Missing 250 Hz ticks")
    out = a[a[:, 1] >= 1500]
    if not len(out) or np.any(out[:, 1] > 2100) or np.any(abs(out[:, 2] - 600) > 300):
        raise ValueError("Expected north orbit in sector (600,-1800)")
    t, n, e, h = out.T
    with tempfile.TemporaryDirectory() as tmp:
        dsm = elevation("dsm", 600, -1800, Path(tmp))
    surface = (
        dsm[np.rint(R + 1800 - n).astype(int), np.rint(R + e - 600).astype(int)] - 19.11
    )
    dem = np.asarray(sector["elevation"]).reshape(151, 151)
    terrain = dem[
        np.rint((2100 - n) / 4).astype(int), np.rint((e - 300) / 4).astype(int)
    ]
    clearance = h - surface
    low = np.nanargmin(clearance)
    np.savetxt(
        path.with_name("profile.csv"),
        np.column_stack([out, terrain, surface, clearance]),
        delimiter=",",
        header="time_s,north_m,east_m,height_m,terrain_m,surface_m,clearance_m",
        comments="",
        fmt="%.4f",
    )
    print(
        json.dumps(
            dict(
                crossing_s=t[0],
                max_north_m=max(n),
                samples=len(t),
                min_agl_m=min(h - terrain),
                max_agl_m=max(h - terrain),
                min_dsm_gap_m=clearance[low],
                at_s=t[low],
                missing=int(np.isnan(surface).sum()),
                below_surface_ticks=int((clearance < 0).sum()),
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    analyze(Path(sys.argv[1]))
