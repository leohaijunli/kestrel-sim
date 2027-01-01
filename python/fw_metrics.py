"""Reconcile Kestrel-E SITL orbit and recovery with PX4's ULog."""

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
    # A timed loiter can continue beyond one turn to leave on a tangent.
    landing = "landing" in meta
    limit = 720 if landing else 360 * laps + 1
    if (laps not in (1, 2) or (landing and laps != 1)
            or not 360 * laps <= meta["turn_deg"] < limit
            or not np.isclose(angle[-1], meta["turn_deg"], rtol=0, atol=1e-5)):
        raise ValueError("Incomplete orbit")
    second = crossing(angle, pos, 720) if laps == 2 else None
    return first, second, laps


def recovery(track, controls, log, meta):
    """Independently time contact, sustained rest and disarm on the CSV clock."""
    t = track["time_s"]
    zero = controls["sensor_us"][0]
    seq = controls["seq"]
    if not np.array_equal(seq[np.r_[True, np.diff(seq) != 0]], np.arange(8)):
        raise ValueError("Incomplete recovery sequence")

    def first(mask, name):
        hits = np.flatnonzero(mask)
        if not len(hits):
            raise ValueError(f"Missing {name}")
        return hits[0]

    def elapsed(topic):
        return (topic["timestamp"].astype(float) - zero) / 1e6

    def event(topic, mask, name):
        return float(elapsed(topic)[first(mask, name)])

    ground = track["on_ground"] == 1
    v = np.sqrt(sum(track[key] ** 2 for key in ("vn_mps", "ve_mps", "vd_mps")))
    td = first(ground, "belly contact")
    disarm = first(track["armed"] == 0, "disarm")
    if td == 0 or not (seq[td] == 7 and track["ve_mps"][td] < 0 and v[td] <= 22
                       and track["vd_mps"][td - 1] <= 2 and abs(track["roll_deg"][td]) <= 8
                       and abs(track["pitch_deg"][td]) <= 18):
        raise ValueError("Invalid touchdown")
    north, east = track["pos_n_m"], track["pos_e_m"]
    if not np.all((abs(north[td:] + 80) <= 30) & (east[td:] >= 0) & (east[td:] <= 250)):
        raise ValueError("Outside recovery strip")
    stop = np.flatnonzero(~(ground & (v < .1)))[-1] + 1
    if (stop >= disarm or t[disarm] - t[stop] < .5 or t[-1] - t[disarm] < 4 - 1e-6
            or not np.all(track["armed"][:disarm] == 1) or np.any(track["armed"][disarm:])):
        raise ValueError("Missing stable stop or automatic disarm")
    times = dict(orbit_exit_s=float(t[first(seq == 3, "orbit exit")]),
                 approach_s=float(t[first(seq == 7, "approach")]), touchdown_s=float(t[td]),
                 stopped_s=float(t[stop]), disarm_s=float(t[disarm]))
    if any(abs(meta[k] - value) > 1e-6 for k, value in times.items()) or meta["aim_ne_m"] != [-80, 185]:
        raise ValueError("Recovery summary disagrees with trajectory")

    flare = log.get_dataset("position_controller_landing_status").data
    land = log.get_dataset("vehicle_land_detected").data
    mission = log.get_dataset("mission_result").data
    status = log.get_dataset("vehicle_status").data
    flare_s = event(flare, flare["flaring"] == 1, "PX4 flare")
    airborne = event(land, (elapsed(land) >= 0) & (land["landed"] == 0), "PX4 takeoff")
    landed_s = event(land, (elapsed(land) > airborne) & (land["landed"] == 1), "PX4 landing")
    finished_s = event(mission, (elapsed(mission) >= 0) & (mission["seq_total"] == 8)
                       & (mission["seq_current"] == 7) & (mission["valid"] == 1)
                       & (mission["finished"] == 1) & (mission["failure"] == 0), "mission finish")
    off = first((elapsed(status) >= 0) & (status["arming_state"] == 1), "PX4 disarm")
    disarm_s = float(elapsed(status)[off])
    reason = int(status["latest_disarming_reason"][off])
    if not (airborne < times["approach_s"] <= flare_s < t[td] <= landed_s <= finished_s <= disarm_s
            and reason == 6 and abs(disarm_s - t[disarm]) <= .008):
        raise ValueError("PX4 landing events disagree with trajectory")
    return dict(**times, flare_s=flare_s, px4_landed_s=landed_s, mission_finished_s=finished_s,
                px4_disarm_s=disarm_s, disarm_reason=reason,
                touchdown_ne_m=[float(north[td]), float(east[td])],
                sink_before_contact_mps=float(track["vd_mps"][td - 1]),
                touchdown_ground_speed_mps=float(np.hypot(track["vn_mps"][td], track["ve_mps"][td])),
                final_ne_m=[float(north[-1]), float(east[-1])],
                rollout_m=float(np.hypot(np.diff(north[td:stop+1]), np.diff(east[td:stop+1])).sum()),
                max_centerline_error_m=float(abs(north[td:] + 80).max()),
                beyond_aim_m=float(185 - east[td]),
                bounces=int(np.count_nonzero(np.diff(ground[td:].astype(int)) < 0)))


def measure(root):
    read = lambda name: np.genfromtxt(root / name, delimiter=",", names=True)
    track = read("flight.csv")
    controls = read("controls.csv")
    meta = json.loads((root / "release.json").read_text())
    if (not np.array_equal(track["time_s"], controls["time_s"])
            or not np.all(np.diff(controls["sensor_us"]) == 4000)):
        raise ValueError("control log mismatch")
    t = track["time_s"]
    orbit = np.flatnonzero(controls["seq"] == 2)
    if (not len(orbit) or orbit[0] == 0 or not np.all(np.diff(orbit) == 1)
            or not np.isclose(t[orbit[0]], meta["orbit_s"])):
        raise ValueError("Invalid orbit interval")
    i, end = orbit[0] - 1, orbit[-1] + 1
    pos = np.column_stack((track["pos_e_m"], track["pos_n_m"]))
    yaw = np.unwrap(np.deg2rad(track["yaw_deg"][i:end]))
    angle = np.rad2deg(yaw - yaw[0])
    first, second, laps = orbit_crossings(angle, pos[i:end], meta)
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
            "position_controller_landing_status",
            "vehicle_land_detected",
            "mission_result",
        ],
    )
    status = log.get_dataset("vehicle_status").data
    timestamp = controls["sensor_us"][0]
    armed = (status["timestamp"] >= timestamp + 1250000) & (status["arming_state"] == 2)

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
    orbit_last_us = controls["sensor_us"][end - 1]
    idx = np.flatnonzero((nav["current.type"] == 2) & (nav["timestamp"] >= timestamp)
                         & (nav["timestamp"] <= orbit_last_us))[-1]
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
    gates = gates[(gates >= i) & (gates + 1 < end)]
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
    results["first_turn_s"] = float(crossing(angle, t[i:end], 360))
    results["second_turn_s"] = float(crossing(angle, t[i:end], 720)) if laps == 2 else None
    for name in (
        "tecs_status",
        "fixed_wing_lateral_guidance_status",
        "launch_detection_status",
    ):
        d = log.get_dataset(name).data
        mask = (d["timestamp"] >= timestamp) & (d["timestamp"] <= orbit_last_us)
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
        ("repeat_lap", (t >= t[i + np.argmax(angle >= 360)]) & (t <= t[end - 1])),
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
    if "landing" in meta:
        results["landing"] = recovery(track, controls, log, meta["landing"])
    return results


if __name__ == "__main__":
    root = Path(sys.argv[1])
    print(json.dumps(measure(root), indent=2, allow_nan=False))
