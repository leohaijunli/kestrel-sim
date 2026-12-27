"""Convert CrazyS tarot650.stl to a lightweight 650 mm visual approximation.

Run with Python, numpy and fast-simplification==0.2.0. See THIRD_PARTY_LICENSES.md.
"""
import hashlib
from pathlib import Path
import sys

import fast_simplification
import numpy as np


def convert(source, output):
    data = source.read_bytes()
    if hashlib.sha256(data).hexdigest() != "44351c64931f82cf9a0ceabcc5b9db668288434c20085b638317b6159e7134e0":
        raise ValueError("Unexpected upstream mesh, check hub coordinates before converting")
    layout = np.dtype([("normal", "(3,)<f4"), ("points", "(3,3)<f4"), ("attr", "<u2")])
    tris = np.frombuffer(data, dtype=layout, offset=84)
    # Source in mm. Recenter on the four shafts and place skids at -0.15 m.
    xyz = tris["points"].reshape(-1, 3).astype(float)
    xyz -= [14.208, -15.146, xyz[:, 2].min()]
    scale = 0.650 / np.hypot(423.96, 439.498)
    xyz *= scale
    xyz[:, 2] -= 0.15
    points, faces = np.unique(xyz, axis=0, return_inverse=True)
    points, faces = fast_simplification.simplify(
        points, faces.reshape(-1, 3).astype(np.int32), target_count=60000
    )
    triangles = points[faces]
    a, b, c = triangles.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    keep = lengths > 1e-12
    result = np.zeros(keep.sum(), dtype=layout)
    result["points"] = triangles[keep]
    result["normal"] = normals[keep] / lengths[keep, None]
    assert np.isfinite(result["points"]).all()
    output.write_bytes(b"CrazyS Tarot 650 - modified KestrelSim visual, metres FLU".ljust(80)
                       + len(result).to_bytes(4, "little") + result.tobytes())
    print(len(result), "triangles, hub offsets (m)", np.array([211.98, 219.749, 270.265]) * scale - [0, 0, 0.15])


if __name__ == "__main__":
    convert(Path(sys.argv[1]), Path(__file__).resolve().parents[1] / "assets/aircraft/tarot650.stl")
