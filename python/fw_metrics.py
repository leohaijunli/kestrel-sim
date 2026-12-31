"""Compare entry, repeatability and absolute tracking in the 90 m SITL trial."""

import json
import sys
from pathlib import Path
import numpy as np
from pyulog import ULog


def crossing(angle, xy, target):
    hits = np.flatnonzero(angle >= target)
    if not len(hits) or hits[0] == 0:
        raise ValueError(f"No crossing of {target} degrees")
    i = hits[0]
    return xy[i - 1] + (xy[i] - xy[i - 1]) * (target - angle[i - 1]) / (
        angle[i] - angle[i - 1]
    )


def orbit_crossings(angle, pos, meta):
    first = crossing(angle, pos, 360)
    laps = meta.get("planned_laps", 2 if meta["turn_deg"] >= 720 else 1)
    if laps not in (1, 2) or not 360 * laps <= meta["turn_deg"] < 360 * laps + 1:
        raise ValueError("Incomplete orbit")
    second = crossing(angle, pos, 720) if laps == 2 else None
    return first, second, laps


def measure(root):
    read = lambda name: np.genfromtxt(root / name, delimiter=",", names=True)
    track = read("flight.csv")
    controls = read("controls.csv")
    meta = json.loads((root / "release.json").read_text())
    if not np.array_equal(track["time_s"], controls["time_s"]):
        raise ValueError("control log mismatch")
    t = track["time_s"]
    i = np.searchsorted(t, meta["orbit_s"]) - 1
    pos = np.column_stack((track["pos_e_m"], track["pos_n_m"]))
    yaw = np.unwrap(np.deg2rad(track["yaw_deg"][i:]))
    angle = np.rad2deg(yaw - yaw[0])
    first, second, laps = orbit_crossings(angle, pos[i:], meta)
    home = meta.get("home", dict(lat_deg=48.55614, lon_deg=-123.38194))
    distance = lambda x, y: float(np.linalg.norm(x - y))
    paths = list(root.glob("*.ulg")) or list((root / "log").rglob("*.ulg"))
    if len(paths) != 1:
        raise ValueError("Expected one PX4 log")
    log = ULog(
        str(paths[0]),
        [
            "vehicle_status",
            "tecs_status",
            "fixed_wing_lateral_guidance_status",
            "launch_detection_status",
            "position_setpoint_triplet",
        ],
    )
    status = log.get_dataset("vehicle_status").data
    timestamp = controls["sensor_us"][0]
    armed = status["timestamp"] >= timestamp + 1250000

    if not armed.any() or not np.allclose(np.diff(t), 0.004):
        raise ValueError("Missing PX4 status or nonuniform timebase")

    def stats(a):
        return dict(
            mean=float(a.mean()),
            min=float(a.min()),
            max=float(a.max()),
            rms=float(np.sqrt(np.mean(a * a))),
            peak=float(abs(a).max()),
        )

    nav = log.get_dataset("position_setpoint_triplet").data
    idx = np.flatnonzero(nav["current.type"] == 2)[-1]
    lat = float(nav["current.lat"][idx])
    lon = float(nav["current.lon"][idx])
    center = [
        (lon - home["lon_deg"]) * 111320 * np.cos(np.deg2rad(home["lat_deg"])),
        (lat - home["lat_deg"]) * 111200,
    ]
    radius = abs(float(nav["current.loiter_radius"][idx]))
    radial = np.linalg.norm(pos - center, axis=1) - radius
    results = dict(
        entry_gap_m=distance(first, pos[i]),
        repeat_gap_m=distance(first, second) if second is not None else None,
        center_en_m=center,
        radius_m=radius,
        entry_position=pos[i].tolist(),
        turn1=first.tolist(),
        turn2=second.tolist() if second is not None else None,
        nav_states=np.unique(status["nav_state"][armed]).tolist(),
        failsafe_samples=int(status["failsafe"][armed].sum()),
        gcs_lost=int(status["gcs_connection_lost"][armed].sum()),
        reply_time_mismatch=int((controls["sensor_us"] != controls["reply_us"]).sum()),
        samples=len(t),
    )
    # Use the north ray of the actual commanded circle as a second,
    # heading-independent gate. Eastbound crossings only.
    east = pos[:, 0] - center[0]
    gates = np.flatnonzero(
        (east[1:] >= 0) & (east[:-1] < 0) & (pos[:-1, 1] > center[1])
    )
    hits = [
        pos[j] + (pos[j + 1] - pos[j]) * (-east[j] / (east[j + 1] - east[j]))
        for j in gates
    ]
    results["north_ray_crossing_s"] = [
        float(t[j] - east[j] * (t[j + 1] - t[j]) / (east[j + 1] - east[j]))
        for j in gates
    ]
    results["north_ray_gap_m"] = (
        distance(hits[-1], hits[-2]) if len(hits) >= 2 else None
    )
    results["ulog_dropouts"] = len(log.dropouts)
    results["px4_orbit_setpoint_s"] = (float(nav["timestamp"][idx]) - timestamp) / 1e6
    results["first_turn_s"] = float(crossing(angle, t[i:], 360))
    results["second_turn_s"] = float(crossing(angle, t[i:], 720)) if laps == 2 else None
    for name in (
        "tecs_status",
        "fixed_wing_lateral_guidance_status",
        "launch_detection_status",
    ):
        d = log.get_dataset(name).data
        mask = d["timestamp"] >= timestamp
        results[name] = int(mask.sum())
        if name == "tecs_status":
            results["cruise_airspeed_sp"] = stats(
                d["equivalent_airspeed_sp"][
                    mask & (d["timestamp"] >= timestamp + meta["cruise_s"] * 1e6)
                ]
            )
        if name == "launch_detection_status":
            results["launch_states"] = np.unique(
                d["launch_detection_state"][mask]
            ).tolist()
        if name == "fixed_wing_lateral_guidance_status":
            results["npfg_period"] = stats(
                d["adapted_period"][
                    mask & (d["timestamp"] >= timestamp + meta["orbit_s"] * 1e6)
                ]
            )
    for name, mask in [
        ("cruise", (t >= meta["cruise_s"]) & (t < meta["orbit_s"])),
        ("entry_lap", (t >= meta["orbit_s"]) & (t < t[i + np.argmax(angle >= 360)])),
        ("repeat_lap", t >= t[i + np.argmax(angle >= 360)]),
    ]:
        if name == "repeat_lap" and laps == 1:
            results[name] = None
            continue
        results[name] = dict(
            height_error=stats(-track["pos_d_m"][mask] - meta.get("target_m", 60)),
            speed=stats(
                np.sqrt(
                    sum(track[k][mask] ** 2 for k in ["vn_mps", "ve_mps", "vd_mps"])
                )
            ),
            radial_error=stats(radial[mask]),
        )
    del results["cruise"]["radial_error"]
    return results


if __name__ == "__main__":
    root = Path(sys.argv[1])
    print(json.dumps(measure(root), indent=2, allow_nan=False))
