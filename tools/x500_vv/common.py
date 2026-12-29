"""Shared trace contract for collection and offline analysis."""

import csv
import hashlib
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
COMMAND = [f"u{i}" for i in range(4)]
MOTORS = [f"w{i}" for i in range(4)] + [f"t{i}" for i in range(4)]
STATE = ["h", "vn", "ve", "vd", "roll", "pitch", "yaw", "p", "q", "r"]
WRENCH = ["fx", "fy", "thrust", "reaction", "mx", "my", "mz"]
TIME = ["step", "time_s"]
PLAN_SHA256 = "32ef37026b4d993d4a059fa0686a12460be7738a2d4024bfbea33131307a39dc"
PREVIOUS_SHA256 = "7bade18401d10b13bd57cdb9299afee6d665db0e9c122ce8ac3dfb9b7b1350a7"
LEGACY_SHA256 = "9dee39c0cdd124842129c5bd603ba7178e6831dc3d3848c9dbdacbbef57c0528"
MODEL_HASHES = {
    "models/x500_base/model.sdf": "e807dca3406f7cd5cb3d545898601c3ec17e0e5242e25cf467a69df1812cf436",
    "models/x500/model.sdf": "cb76a4afd439f253a8c516b1fcd3528f80347619cfa46bebb620557054fbf125",
    "worlds/default.sdf": "457a363a22c437b788a4aaf1e2335aa149efce4e5b988cdc108065663cd879b2",
}


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def load_plan(path):
    # Keep the acceptance criteria fixed even if both the local plan and a
    # new collection's manifest change. Allow a Git checkout with CRLF.
    text = path.read_text(encoding="utf-8")
    if hashlib.sha256(text.encode("utf-8")).hexdigest() not in (PLAN_SHA256, PREVIOUS_SHA256, LEGACY_SHA256):
        raise ValueError("Inputs or acceptance criteria differ from the frozen V&V 0.2.x plan")
    return json.loads(text)


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
                    encoding="utf-8")


def write_rows(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def commands(case):
    if not case["segments"] or case["segments"][0] != [20, 0, 0, 0, 0]:
        raise ValueError("Expected a 20-tick unpowered initialization")
    for n, *u in case["segments"]:
        if not isinstance(n, int) or n <= 0 or len(u) != 4 or not all(0 <= x <= 1000 for x in u):
            raise ValueError(f"Invalid motor segment: {n}, {u}")
    return np.concatenate([np.tile(u, (n, 1)) for n, *u in case["segments"]])


def trace(path, fields, n):
    data = np.genfromtxt(path, delimiter=",", names=True, ndmin=1, encoding="utf-8")
    if list(data.dtype.names) != fields or len(data) != n:
        raise ValueError(f"{path}: expected {n} rows with header {fields}")
    if not np.array_equal(data["step"], np.arange(1, n + 1)):
        raise ValueError(f"{path}: missing, duplicate or reordered step")
    if not all(np.isfinite(data[key]).all() for key in fields):
        raise ValueError(f"{path}: nonfinite data")
    return {key: data[key] for key in fields}


def pair(folder, plan, case):
    """Accept only same-clock, same-input data, including the instrumented replay."""
    expected = commands(case)
    n = len(expected)
    inputs = trace(folder / "commands.csv", ["step", *COMMAND], n)
    primary = TIME + COMMAND + MOTORS + STATE
    k = trace(folder / "kestrel.csv", primary, n)
    j = trace(folder / "jsbsim.csv", primary + WRENCH, n)
    g = trace(folder / "gazebo.csv", primary + WRENCH, n)
    for source, data in (("commands", inputs), ("Kestrel", k), ("JSBSim", j), ("Gazebo", g)):
        if not np.allclose(np.column_stack([data[s] for s in COMMAND]), expected, rtol=0, atol=1e-10):
            raise ValueError(f"{folder}: {source} input mismatch")
        if "time_s" in data and not np.allclose(data["time_s"], inputs["step"] * plan["dt_s"],
                                                rtol=0, atol=1e-10):
            raise ValueError(f"{folder}: {source} simulation clock mismatch")
    delta = {key: float(np.max(np.abs(k[key] - j[key]))) for key in STATE + MOTORS}
    if max(delta.values()) > 1e-8:
        raise ValueError(f"{folder}: JSBSim force replay diverged {delta}")
    k.update({key: j[key] for key in WRENCH})
    for name, d in (("Kestrel", k), ("Gazebo", g)):
        if not np.allclose(d["thrust"], sum(d[f"t{i}"] for i in range(4)), atol=1e-8, rtol=1e-8):
            raise ValueError(f"{folder}: {name} motor thrust sum mismatch")
        # All cases start with 80 ms of unpowered motion. Detect a dropped
        # velocity initial condition, ENU/FLU sign errors or a stuck body.
        for axis in ("vn", "ve"):
            if np.max(abs(d[axis][:20] - case.get(axis, 0))) > 0.001:
                raise ValueError(f"{folder}: {name} {axis} initialization mismatch")
        if min(d["h"]) < 1 or abs(d["h"][0] - plan["height_m"]) > .001:
            raise ValueError(f"{folder}: {name} CG height / clearance mismatch")
        if any(np.max(abs(d[s][:20])) > 1e-5 for s in STATE[4:] + MOTORS):
            raise ValueError(f"{folder}: {name} unexpected attitude, rate or motor initialization")
        if case.get("fixed"):
            if (np.max(abs(d["h"] - plan["height_m"])) > 1e-5
                    or any(np.max(abs(d[s])) > 1e-5 for s in STATE[1:])):
                raise ValueError(f"{folder}: {name} bench moved")
        elif not 9.7 < d["vd"][19] / (20 * plan["dt_s"]) < 9.9:
            raise ValueError(f"{folder}: {name} missing free fall")
        if min(np.max(d[f"w{i}"]) for i in range(4)) < 100:
            raise ValueError(f"{folder}: {name} inactive rotor")
    return k, g, delta
