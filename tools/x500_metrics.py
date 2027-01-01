"""Compare X500 world truth with a fixed Box60 path. Requires pyulog and numpy."""

from pathlib import Path
import json
import re
import sys
import numpy as np
from pyulog import ULog
from prepare_px4_118 import REV, require


def rms(x):
    return float(np.mean(np.square(x)) ** 0.5)


def distances(pos, vertices):
    distances = []
    for p, q in zip(vertices, vertices[1:]):
        delta = q - p
        fraction = np.clip((pos - p) @ delta / (delta @ delta), 0, 1)
        distances.append(np.linalg.norm(pos - p - fraction[:, None] * delta, axis=1))
    return np.min(distances, axis=0)


def analyze(folder, export=False):
    (log,) = folder.glob("log/*/*.ulg")
    u = ULog(str(log), ["mission_result", "vehicle_status", "sensor_gps", "vehicle_local_position"])
    require(
        u.msg_info_dict["ver_sw"] == REV and u.initial_parameters["SYS_AUTOSTART"] == 4001,
        "Expected PX4 v1.18.0 and X500",
    )
    s = u.get_dataset("vehicle_status").data
    armed = s["arming_state"] == 2
    require(
        np.count_nonzero(np.diff(np.r_[False, armed].astype(int)) == 1) == 1, "Expected one arming"
    )
    pxlog = (folder / "pxlog").read_text(errors="replace")
    require("Landing detected" in pxlog and "Disarmed by landing" in pxlog, "Landing not confirmed")
    require(
        "heartbeat_type_gcs: True" in (folder / "telemetry.txt").read_text(),
        "Missing GCS heartbeat",
    )
    start = s["armed_time"][armed][0] * 1e-6
    end = (
        s["timestamp"][(s["timestamp"] > s["timestamp"][armed][-1]) & (s["arming_state"] == 1)][0]
        * 1e-6
    )
    require(not s["failsafe"][armed].any(), "Failsafe detected")
    m = u.get_dataset("mission_result").data
    mt = m["timestamp"] * 1e-6
    active = (mt >= start) & (mt <= end)
    seq = m["seq_current"][active]
    continuous_orbit = (folder / "orbit.csv").is_file()
    if continuous_orbit:
        seq_ok = {2, 26, 27, 28, 29, 30}.issubset(seq)
    else:
        seq_ok = set(range(2, 31)).issubset(seq)
    require(
        seq_ok
        and np.all(np.diff(seq.astype(int)) >= 0)
        and np.all(m["seq_total"][active] == 31)
        and not m["failure"][active].any()
        and m["valid"][active].all()
        and len(np.unique(m["mission_id"][active])) == 1,
        "Incomplete or changed Box60 mission",
    )
    circle, box, rtl = [mt[active][seq == i][0] for i in (2, 26, 30)]
    if continuous_orbit:
        st = s["timestamp"] * 1e-6
        orbit_hits = st[(st >= start) & (st <= end) & (s["nav_state"] == 21)]
        require(len(orbit_hits) > 0, "Continuous orbit nav_state 21 missing in ULog")
        circle = float(orbit_hits[0])
        mission_after_orbit = st[(st > circle) & (st <= end) & (s["nav_state"] == 3)]
        require(len(mission_after_orbit) > 0, "Mission resume nav_state 3 missing after orbit")
        box = float(mission_after_orbit[0])
    require(start < circle < box < rtl < end, "Wrong phase order")
    native = (folder / "truth.csv").exists()
    if native:
        t, n, e, z = np.loadtxt(folder / "truth.csv", delimiter=",", usecols=(0, 1, 2, 3)).T
    else:
        t, n, e, z = np.loadtxt(
            folder / "logs/x500_gps.csv", delimiter=",", skiprows=1, usecols=(0, 6, 7, 5)
        ).T
    require(t[0] < start and t[-1] >= end and np.all(np.diff(t) > 0), "Invalid truth coverage")
    require(np.max(np.diff(t[(t >= start) & (t < end)])) < 0.25, "Truth gap")
    # Common 50 Hz grid. Use the same nominal takeoff origin on both sides.
    times = np.arange(start, end, 0.02)
    xyz = np.array([np.interp(times, t, k) for k in (n, e, z)]).T
    xyz[:, 2] -= xyz[0, 2]
    xy = xyz[:, :2]
    require(abs(xyz[-1, 2]) < 1, "No return to ground level")
    rectangle = np.array([[0, 0], [120, 0], [120, -80], [0, -80], [0, 0]])
    cruise = (times >= circle) & (times < rtl)
    if continuous_orbit:
        circle_xy = xy[(times >= circle) & (times < box)]
        c = np.abs(np.hypot(circle_xy[:, 0], circle_xy[:, 1] - 30.0) - 30.0)
    else:
        a = np.arange(25) * np.pi / 12
        orbit = np.stack((30 * np.sin(a), 30 * (1 - np.cos(a))), axis=1)
        c = distances(xy[(times >= circle) & (times < box)], orbit)
    b = distances(xy[(times >= box) & (times < rtl)], rectangle)
    d = np.r_[c, b]
    if export:
        err = np.full(len(times), np.nan)
        err[cruise] = d
        np.savetxt(
            folder / "track.csv",
            np.column_stack((times - start, xyz, err)),
            delimiter=",",
            fmt="%.6f",
            header="elapsed_s,north_m,east_m,height_m,cross_track_m",
            comments="",
        )
    rates = {}
    text = (folder / "rates.txt").read_text()
    for topic in ("sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro", "sensor_gps"):
        rates[topic] = int(re.search(topic + r"\s+0\s+\d+\s+(\d+)", text)[1])
    local = u.get_dataset("vehicle_local_position").data
    timestamps = local["timestamp_sample"] * 1e-6
    use = (timestamps >= start) & (timestamps < end)
    require(local["xy_valid"][use].all() and local["z_valid"][use].all(), "Invalid local estimate")
    estimated = np.stack([local["x"], local["y"], -local["z"]], axis=1)[use]
    truth = np.stack([np.interp(timestamps[use], t, k) for k in (n, e, z)], axis=1)
    diff = (estimated - estimated[0]) - (truth - truth[0])
    wall0, wall1 = [float((folder / name).read_text()) for name in ("arm_time", "end_time")]
    w, cpu, rss = np.loadtxt(folder / "resources.csv", delimiter=",", usecols=(0, 1, 2)).T
    require(w[0] < wall0 < wall1 < w[-1], "Missing resource measurements")
    duration = end - start
    window = (w >= wall0) & (w <= wall1)
    require(np.all(np.diff(cpu[window]) >= 0), "Process exited during armed interval")
    cpu_s = np.interp(wall1, w, cpu) - np.interp(wall0, w, cpu)
    return dict(
        backend="Gazebo" if native else "KestrelSim",
        mission_id=int(m["mission_id"][active][0]),
        duration_s=duration,
        truth_period_s=float(np.median(np.diff(t))),
        cruise_altitude_bias_m=float(np.mean(xyz[cruise, 2] - 60)),
        p95_track_m=float(np.percentile(d, 95)),
        phase_s=np.diff([start, circle, box, rtl, end]).tolist(),
        track_rmse_m=rms(d),
        circle_rmse_m=rms(c),
        box_rmse_m=rms(b),
        track_max_m=float(d.max()),
        altitude_rmse_m=rms(xyz[cruise, 2] - 60),
        peak_altitude_m=float(xyz[:, 2].max()),
        landing_m=float(np.linalg.norm(xy[-1])),
        sensor_rates_hz=rates,
        ekf_relative_horizontal_rmse_m=rms(np.linalg.norm(diff[:, :2], axis=1)),
        ekf_relative_vertical_rmse_m=rms(diff[:, 2]),
        ground_speed_cruise_mps=float(
            np.mean(np.linalg.norm(np.diff(xy[cruise], axis=0), axis=1)) / 0.02
        ),
        wall_s=wall1 - wall0,
        rtf=duration / (wall1 - wall0),
        cpu_s=float(cpu_s),
        cpu_s_per_sim_s=float(cpu_s / duration),
        peak_rss_mib=float(rss[window].max()),
    )


if __name__ == "__main__":

    def parameters(folder):
        raw = (Path(folder) / "params.txt").read_text()
        return dict(re.findall(r"\b(\w+) \[\d+,\d+\] : (\S+)", raw))

    left, right = map(parameters, sys.argv[1:])
    allowed = {"SIM_GZ_EN", "CAL_BARO0_ID", *(f"PWM_MAIN_FUNC{i}" for i in range(1, 5))}
    mismatch = {k for k in left.keys() & right.keys() if left[k] != right[k]} - allowed
    require(not mismatch, f"Unexpected PX4 differences: {mismatch}")
    for params in (left, right):
        require(
            params["SYS_AUTOSTART"] == "4001"
            and params["EKF2_MULTI_IMU"] == "0"
            and params["SENS_IMU_MODE"] == "1",
            "Unexpected IMU or airframe",
        )
    results = [analyze(Path(folder), export=True) for folder in sys.argv[1:]]
    require(
        len(results) == 2
        and len({r["backend"] for r in results}) == 2
        and len({r["mission_id"] for r in results}) == 1,
        "Expected same mission on both backends",
    )
    print(json.dumps(results, indent=2, allow_nan=False))
