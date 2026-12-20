"""CSV parsing and generic flight-data statistics for KestrelSim logs.

Used by ``monitor_gui.py`` (HTML dashboard / report) and available to any
other analysis script.  The simulator CSV schema is the one written by
``src/sim.rs``: one row per vehicle per log tick.
"""
import csv
import math

VEHICLE_KEYS = ("vehicle",)


def _number(row, key):
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return float("nan")


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def load_csv(path):
    """Read a KestrelSim CSV and return finite-position samples as dicts."""
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    data = []
    for row in rows:
        sample = {
            "t": _number(row, "time_s"),
            "n": _number(row, "pos_n_m"),
            "e": _number(row, "pos_e_m"),
            "alt": _number(row, "alt_rel_m"),
            "ground": _number(row, "on_ground"),
            "armed": _number(row, "armed"),
            "vehicle": (row.get("vehicle") or "vehicle").strip(),
            "mode": (row.get("mode") or "").strip(),
            "speed": math.hypot(_number(row, "vn_mps"), _number(row, "ve_mps")),
            "vspeed": -_number(row, "vd_mps"),
            "throttle": _number(row, "throttle"),
            "roll": _number(row, "roll_deg"),
            "pitch": _number(row, "pitch_deg"),
            "yaw": _number(row, "yaw_deg"),
        }
        if all(math.isfinite(sample[k]) for k in ("t", "n", "e", "alt")):
            if not math.isfinite(sample["speed"]):
                sample["speed"] = 0.0
            if not math.isfinite(sample["vspeed"]):
                sample["vspeed"] = 0.0
            data.append(sample)
    return data


def _is_airborne(sample):
    if math.isfinite(sample.get("ground", float("nan"))):
        return sample["ground"] < 0.5
    return sample["alt"] > 1.0


def analyze(data):
    """Compute generic flight statistics (no mission-specific assumptions)."""
    if not data:
        raise ValueError("CSV has no finite time/position/altitude rows")

    max_alt = max(data, key=lambda d: d["alt"])
    min_alt = min(data, key=lambda d: d["alt"])
    to_seconds = data[-1]["t"] - data[0]["t"]

    air = [d for d in data if _is_airborne(d)]
    ground = [d for d in data if d not in air]
    air_seconds = 0.0
    armed_seconds = 0.0
    for a, b in zip(data, data[1:]):
        dt = max(0.0, b["t"] - a["t"])
        if _is_airborne(b):
            air_seconds += dt
        if math.isfinite(b.get("armed", float("nan"))) and b["armed"] >= 0.5:
            armed_seconds += dt

    # Horizontal path length per vehicle so interleaved vehicles never add
    # artificial jumps between rows.
    length = 0.0
    last_by_vehicle = {}
    for d in data:
        key = d.get("vehicle", "")
        prev = last_by_vehicle.get(key)
        if prev is not None:
            length += math.hypot(d["n"] - prev["n"], d["e"] - prev["e"])
        last_by_vehicle[key] = d

    max_speed = max(data, key=lambda d: d["speed"])
    max_climb = max(data, key=lambda d: d["vspeed"])
    max_sink = min(data, key=lambda d: d["vspeed"])
    throttles = [d["throttle"] for d in data if math.isfinite(d.get("throttle", float("nan")))]

    modes = {}
    for d in data:
        mode = d.get("mode") or "-"
        modes[mode] = modes.get(mode, 0) + 1

    n_vals = [d["n"] for d in data]
    e_vals = [d["e"] for d in data]
    cells = sorted({(int(math.floor(d["n"] / 10.0)), int(math.floor(d["e"] / 10.0)))
                    for d in data})
    vehicles = sorted({d.get("vehicle", "") for d in data if d.get("vehicle")})

    return {
        "rows": len(data),
        "vehicles": vehicles,
        "duration_s": to_seconds,
        "t_start": data[0]["t"],
        "t_end": data[-1]["t"],
        "max_alt": max_alt,
        "min_alt": min_alt,
        "airborne_samples": len(air),
        "ground_samples": len(ground),
        "air_seconds": air_seconds,
        "armed_seconds": armed_seconds,
        "path_length": length,
        "max_speed": max_speed,
        "max_climb": max_climb,
        "max_sink": max_sink,
        "throttle_avg": (sum(throttles) / len(throttles)) if throttles else None,
        "modes": modes,
        "cells": cells,
        "bounds": {
            "n_min": min(n_vals), "n_max": max(n_vals),
            "e_min": min(e_vals), "e_max": max(e_vals),
        },
        "last": data[-1],
        "air": air,
    }
