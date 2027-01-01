"""Unified ULog + simulation truth alignment and report generator (v0.9.3).

Aligns PX4 ULog estimates, setpoints, and actuator outputs against simulation
ground truth on a single monotonic simulation timebase for:
  - X500 (KestrelSim / JSBSim, both Studio and CLI layouts, discrete or continuous Orbit)
  - X500 (Gazebo Harmonic native truth.csv, discrete or continuous Orbit)
  - Kestrel-E fixed-wing (landing 8-item, 1-lap QGC, and 2-lap script orbits)

Preserves multi-attempt arming history (refusal + recovery), post-disarm tail
verification, and explicit coordinate/origin/altitude-reference metadata.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import sys
from typing import Any

import numpy as np
from pyulog import ULog

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))


def require(ok: bool, message: str) -> None:
    if not ok:
        raise ValueError(message)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def consecutive(values) -> list[int]:
    out: list[int] = []
    for v in values:
        iv = int(v)
        if not out or out[-1] != iv:
            out.append(iv)
    return out


def rms(arr: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(arr)))) if len(arr) else 0.0


def summary_stats(arr: np.ndarray) -> dict[str, float]:
    if len(arr) == 0:
        return dict(n=0, mean=0.0, rms=0.0, p95=0.0, max_abs=0.0)
    a = np.asarray(arr, dtype=float)
    return dict(
        n=int(len(a)),
        mean=float(np.mean(a)),
        rms=rms(a),
        p95=float(np.percentile(np.abs(a), 95)),
        max_abs=float(np.max(np.abs(a))),
    )


def quat_to_euler_deg(w: np.ndarray, x: np.ndarray, y: np.ndarray, z: np.ndarray):
    """ZYX aerospace Euler angles (roll, pitch, yaw) in degrees from NED-to-FRD quaternion."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = np.degrees(np.arctan2(sinr_cosp, cosr_cosp))

    sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = np.degrees(np.arcsin(sinp))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = np.degrees(np.arctan2(siny_cosp, cosy_cosp))
    return roll, pitch, yaw


def angle_diff_deg(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return ((a - b + 180.0) % 360.0) - 180.0


def find_ulog(folder: Path) -> Path:
    candidates = sorted(folder.glob("*.ulg")) or sorted((folder / "log").rglob("*.ulg"))
    if not candidates and (folder / "flight").is_dir():
        candidates = sorted((folder / "flight").glob("*.ulg")) or sorted(
            (folder / "flight" / "log").rglob("*.ulg")
        )
    require(len(candidates) == 1, f"Expected exactly one ULog under {folder}, found {len(candidates)}")
    return candidates[0]


def detect_layout(folder: Path) -> dict[str, Any]:
    """Identify vehicle, backend, CSV path, and timebase anchor without mutating the folder."""
    folder = folder.resolve()
    flight_dir = folder / "flight" if (folder / "flight" / "controls.csv").is_file() else folder
    ulog_path = find_ulog(folder)

    # Check Kestrel-E fixed-wing (controls.csv + release.json)
    if (flight_dir / "controls.csv").is_file() and (flight_dir / "flight.csv").is_file():
        cfg_path = next(
            (p for p in (folder / "config.json", folder / "powered.json", flight_dir / "config.json") if p.is_file()),
            None,
        )
        return dict(
            vehicle="kestrel-e",
            backend="KestrelSim",
            work_dir=flight_dir,
            truth_csv=flight_dir / "flight.csv",
            controls_csv=flight_dir / "controls.csv",
            config_json=cfg_path,
            ulog=ulog_path,
            timebase="controls_csv_first_sensor_us",
        )

    # Check Gazebo X500 (truth.csv)
    if (folder / "truth.csv").is_file():
        return dict(
            vehicle="x500",
            backend="Gazebo",
            work_dir=folder,
            truth_csv=folder / "truth.csv",
            controls_csv=None,
            config_json=folder / "config.json" if (folder / "config.json").is_file() else None,
            ulog=ulog_path,
            timebase="gz_sim_time_s",
        )

    # Check KestrelSim X500 (Studio flight.csv or CLI logs/x500_gps.csv)
    for csv_path, cfg_name in [
        (folder / "flight.csv", "config.json"),
        (folder / "logs/x500_gps.csv", "x500.json"),
    ]:
        if csv_path.is_file():
            cfg_path = folder / cfg_name if (folder / cfg_name).is_file() else None
            if cfg_path is None and (folder / "config.json").is_file():
                cfg_path = folder / "config.json"
            return dict(
                vehicle="x500",
                backend="KestrelSim",
                work_dir=folder,
                truth_csv=csv_path,
                controls_csv=None,
                config_json=cfg_path,
                ulog=ulog_path,
                timebase="sim_start_s",
            )

    raise FileNotFoundError(f"Could not detect supported flight archive layout in {folder}")


def load_truth(layout: dict[str, Any]) -> dict[str, Any]:
    """Load simulation ground truth on the unified PX4 ULog microsecond clock (`t_us`)."""
    vehicle = layout["vehicle"]
    backend = layout["backend"]
    path = layout["truth_csv"]

    if vehicle == "kestrel-e":
        with layout["controls_csv"].open(newline="") as f:
            first_ctrl = next(csv.DictReader(f))
            zero_us = int(first_ctrl["sensor_us"])
        rows = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")
        t_s = np.asarray(rows["time_s"], dtype=float)
        t_us = zero_us + np.round(t_s * 1e6).astype(np.int64)
        return dict(
            t_us=t_us,
            zero_us=zero_us,
            pos_n=np.asarray(rows["pos_n_m"], dtype=float),
            pos_e=np.asarray(rows["pos_e_m"], dtype=float),
            pos_d=np.asarray(rows["pos_d_m"], dtype=float),
            alt_rel=np.asarray(rows["alt_rel_m"], dtype=float),
            vn=np.asarray(rows["vn_mps"], dtype=float),
            ve=np.asarray(rows["ve_mps"], dtype=float),
            vd=np.asarray(rows["vd_mps"], dtype=float),
            roll_deg=np.asarray(rows["roll_deg"], dtype=float),
            pitch_deg=np.asarray(rows["pitch_deg"], dtype=float),
            yaw_deg=np.asarray(rows["yaw_deg"], dtype=float),
            on_ground=np.asarray(rows["on_ground"], dtype=int),
            armed=np.asarray(rows["armed"], dtype=int),
        )

    if backend == "Gazebo":
        # truth.csv columns: sim_s, north_m, east_m, up_m, qw, qx, qy, qz, mono_s
        raw = np.loadtxt(path, delimiter=",", dtype=float)
        t_s = raw[:, 0]
        t_us = np.round(t_s * 1e6).astype(np.int64)
        pos_n, pos_e, up = raw[:, 1], raw[:, 2], raw[:, 3]
        pos_d = -up
        # Finite-difference velocity from Gazebo pose samples
        dt = np.gradient(t_s)
        vn = np.gradient(pos_n) / dt
        ve = np.gradient(pos_e) / dt
        vd = np.gradient(pos_d) / dt
        # Gazebo Pose_V is ENU/FLU: convert to NED/FRD Euler angles.
        # q_ned_frd = q_enu_to_ned * q_enu_flu * q_frd_to_flu
        # where R_enu_to_ned swaps x<->y and negates z, and R_frd_to_flu negates y and z.
        qw, qx, qy, qz = raw[:, 4], raw[:, 5], raw[:, 6], raw[:, 7]
        roll_enu, pitch_enu, yaw_enu = quat_to_euler_deg(qw, qx, qy, qz)
        roll_deg = roll_enu
        pitch_deg = -pitch_enu
        yaw_deg = ((90.0 - yaw_enu + 180.0) % 360.0) - 180.0
        return dict(
            t_us=t_us,
            zero_us=0,
            pos_n=pos_n,
            pos_e=pos_e,
            pos_d=pos_d,
            alt_rel=up,
            vn=vn,
            ve=ve,
            vd=vd,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            yaw_deg=yaw_deg,
            on_ground=None,
            armed=None,
        )

    # KestrelSim X500 CSV
    rows = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")
    t_s = np.asarray(rows["time_s"], dtype=float)
    t_us = np.round(t_s * 1e6).astype(np.int64)
    return dict(
        t_us=t_us,
        zero_us=0,
        pos_n=np.asarray(rows["pos_n_m"], dtype=float),
        pos_e=np.asarray(rows["pos_e_m"], dtype=float),
        pos_d=np.asarray(rows["pos_d_m"], dtype=float),
        alt_rel=np.asarray(rows["alt_rel_m"], dtype=float),
        vn=np.asarray(rows["vn_mps"], dtype=float),
        ve=np.asarray(rows["ve_mps"], dtype=float),
        vd=np.asarray(rows["vd_mps"], dtype=float),
        roll_deg=np.asarray(rows["roll_deg"], dtype=float),
        pitch_deg=np.asarray(rows["pitch_deg"], dtype=float),
        yaw_deg=np.asarray(rows["yaw_deg"], dtype=float),
        on_ground=np.asarray(rows["on_ground"], dtype=int),
        armed=np.asarray(rows["armed"], dtype=int),
    )


def extract_arming_history(u: ULog) -> dict[str, Any]:
    """Capture every ARM command, ACK (including denials/retries), and armed intervals."""
    status = u.get_dataset("vehicle_status").data
    arm_state = status["arming_state"]
    ts = status["timestamp"]
    transitions = np.diff(np.r_[0, (arm_state == 2).astype(int)])
    arm_starts = np.flatnonzero(transitions == 1)
    arm_ends = np.flatnonzero(transitions == -1)

    intervals = []
    for idx, i0 in enumerate(arm_starts):
        start_us = int(status["armed_time"][i0]) or int(ts[i0])
        if idx < len(arm_ends):
            i1 = arm_ends[idx]
            end_us = int(ts[i1])
            reason = int(status["latest_disarming_reason"][i1])
        else:
            i1 = len(ts) - 1
            end_us = int(ts[-1])
            reason = None
        sl = slice(i0, i1 + 1)
        intervals.append(
            dict(
                arm_us=start_us,
                disarm_us=end_us,
                duration_s=(end_us - start_us) / 1e6,
                disarm_reason=reason,
                failsafe_samples=int(np.count_nonzero(status["failsafe"][sl])),
                gcs_lost_samples=int(np.count_nonzero(status["gcs_connection_lost"][sl])),
                nav_states=consecutive(status["nav_state"][sl]),
            )
        )

    arm_cmds = []
    arm_acks = []
    try:
        vc = u.get_dataset("vehicle_command").data
        for i in np.flatnonzero(vc["command"] == 400):
            arm_cmds.append(
                dict(
                    timestamp_us=int(vc["timestamp"][i]),
                    param1=float(vc["param1"][i]),
                    param2=float(vc["param2"][i]),
                    source_system=int(vc["source_system"][i]),
                    source_component=int(vc["source_component"][i]),
                    confirmation=int(vc["confirmation"][i]),
                )
            )
    except (KeyError, ValueError):
        pass
    try:
        va = u.get_dataset("vehicle_command_ack").data
        for i in np.flatnonzero(va["command"] == 400):
            arm_acks.append(
                dict(
                    timestamp_us=int(va["timestamp"][i]),
                    result=int(va["result"][i]),
                    target_system=int(va["target_system"][i]),
                    target_component=int(va["target_component"][i]),
                )
            )
    except (KeyError, ValueError):
        pass

    return dict(
        intervals=intervals,
        arm_commands=arm_cmds,
        arm_acks=arm_acks,
        denied_attempts=sum(1 for a in arm_acks if a["result"] != 0),
        accepted_attempts=sum(1 for a in arm_acks if a["result"] == 0),
    )


def extract_phases(u: ULog, start_us: int, end_us: int, vehicle: str) -> list[dict[str, Any]]:
    """Build a unified, ordered list of flight phases on PX4 microsecond timestamps."""
    m = u.get_dataset("mission_result").data
    mt = m["timestamp"]
    active = (mt >= start_us) & (mt <= end_us)
    phases: list[dict[str, Any]] = []

    if vehicle == "x500":
        seq = m["seq_current"][active]
        times = mt[active]
        status = u.get_dataset("vehicle_status").data
        st = status["timestamp"]
        s_act = (st >= start_us) & (st <= end_us)
        nav = status["nav_state"][s_act]
        st_act = st[s_act]

        def first_seq(k: int):
            hits = np.flatnonzero(seq == k)
            return int(times[hits[0]]) if len(hits) else None

        circle_us = first_seq(2)
        orbit_nav = np.flatnonzero(nav == 21)
        continuous_orbit = len(orbit_nav) > 0
        if continuous_orbit:
            orbit_start = int(st_act[orbit_nav[0]])
        else:
            orbit_start = circle_us
        box_us = first_seq(26)
        if continuous_orbit and box_us is not None:
            # seq 26 may be queued during Orbit. Use the actual Mission re-entry.
            resumed = np.flatnonzero((nav == 3) & (st_act > orbit_start))
            box_us = int(st_act[resumed[0]]) if len(resumed) else None
        rtl_us = first_seq(30)
        land_hits = np.flatnonzero(nav == 5)
        rtl_nav_us = int(st_act[land_hits[0]]) if len(land_hits) else rtl_us

        edges = [
            ("takeoff_climb", start_us, orbit_start),
            ("orbit_continuous" if continuous_orbit else "orbit_discrete", orbit_start, box_us),
            ("box_pattern", box_us, rtl_us or rtl_nav_us),
            ("rtl_landing", rtl_us or rtl_nav_us, end_us),
        ]
        for name, a, b in edges:
            if a is not None and b is not None and b > a:
                phases.append(dict(name=name, start_us=int(a), end_us=int(b), duration_s=(b - a) / 1e6))
        return phases

    # Fixed-wing Kestrel-E phases from mission_result seq transitions
    seq = m["seq_current"][active]
    times = mt[active]
    labels = {
        0: "launch_climb",
        1: "cruise_out",
        2: "orbit",
        3: "return_leg_1",
        4: "return_leg_2",
        5: "base_leg",
        6: "final_align",
        7: "approach_landing",
    }
    seen = consecutive(seq)
    starts = {}
    for s_id in seen:
        hits = np.flatnonzero(seq == s_id)
        if len(hits):
            starts[s_id] = int(times[hits[0]])
    ordered = sorted(starts.items(), key=lambda kv: kv[1])
    for idx, (s_id, a) in enumerate(ordered):
        b = ordered[idx + 1][1] if idx + 1 < len(ordered) else end_us
        if b > a:
            phases.append(
                dict(
                    name=labels.get(s_id, f"seq_{s_id}"),
                    seq=int(s_id),
                    start_us=int(a),
                    end_us=int(b),
                    duration_s=(b - a) / 1e6,
                )
            )
    return phases


def align_signals(
    u: ULog,
    truth: dict[str, Any],
    start_us: int,
    end_us: int,
    vehicle: str,
) -> dict[str, Any]:
    """Compute estimator-vs-truth, setpoint-vs-truth, and actuator saturation metrics."""
    t_us = truth["t_us"].astype(float)

    def interp_truth(target_us: np.ndarray, key: str) -> np.ndarray:
        return np.interp(target_us, t_us, truth[key])

    # 1. Local position & velocity: EKF vs truth (relative to first armed sample)
    lp = u.get_dataset("vehicle_local_position").data
    lp_t = lp["timestamp_sample"].astype(float)
    mask = (lp_t >= start_us) & (lp_t < end_us) & (lp_t >= t_us[0]) & (lp_t <= t_us[-1])
    lp_t_u = lp_t[mask]
    est_n, est_e, est_d = lp["x"][mask], lp["y"][mask], lp["z"][mask]
    est_vn, est_ve, est_vd = lp["vx"][mask], lp["vy"][mask], lp["vz"][mask]

    tr_n = interp_truth(lp_t_u, "pos_n")
    tr_e = interp_truth(lp_t_u, "pos_e")
    tr_d = interp_truth(lp_t_u, "pos_d")
    tr_vn = interp_truth(lp_t_u, "vn")
    tr_ve = interp_truth(lp_t_u, "ve")
    tr_vd = interp_truth(lp_t_u, "vd")

    dn = (est_n - est_n[0]) - (tr_n - tr_n[0])
    de = (est_e - est_e[0]) - (tr_e - tr_e[0])
    dd = (est_d - est_d[0]) - (tr_d - tr_d[0])
    dxy = np.hypot(dn, de)
    dv = np.sqrt((est_vn - tr_vn) ** 2 + (est_ve - tr_ve) ** 2 + (est_vd - tr_vd) ** 2)

    estimator_pos = dict(
        samples=int(len(lp_t_u)),
        xy_valid_all=bool(lp["xy_valid"][mask].all()),
        z_valid_all=bool(lp["z_valid"][mask].all()),
        relative_xy_m=summary_stats(dxy),
        relative_z_m=summary_stats(dd),
        velocity_3d_mps=summary_stats(dv),
        vn_mps=summary_stats(est_vn - tr_vn),
        ve_mps=summary_stats(est_ve - tr_ve),
        vd_mps=summary_stats(est_vd - tr_vd),
    )

    # 2. Attitude: EKF vs truth
    att = u.get_dataset("vehicle_attitude").data
    att_t = att["timestamp_sample"].astype(float)
    am = (att_t >= start_us) & (att_t < end_us) & (att_t >= t_us[0]) & (att_t <= t_us[-1])
    att_t_u = att_t[am]
    er, ep, ey = quat_to_euler_deg(att["q[0]"][am], att["q[1]"][am], att["q[2]"][am], att["q[3]"][am])
    tr_r = interp_truth(att_t_u, "roll_deg")
    tr_p = interp_truth(att_t_u, "pitch_deg")
    # Unwrap truth yaw before linear interpolation to avoid +/-180 artifacts
    tr_y_unwrapped = np.rad2deg(np.unwrap(np.deg2rad(truth["yaw_deg"])))
    tr_y = np.interp(att_t_u, t_us, tr_y_unwrapped)
    estimator_att = dict(
        samples=int(len(att_t_u)),
        roll_deg=summary_stats(angle_diff_deg(er, tr_r)),
        pitch_deg=summary_stats(angle_diff_deg(ep, tr_p)),
        yaw_deg=summary_stats(angle_diff_deg(ey, tr_y)),
    )

    # 3. Attitude setpoint vs truth
    setpoint_att = None
    try:
        sp = u.get_dataset("vehicle_attitude_setpoint").data
        sp_t = sp["timestamp"].astype(float)
        sm = (sp_t >= start_us) & (sp_t < end_us) & (sp_t >= t_us[0]) & (sp_t <= t_us[-1])
        if np.any(sm):
            sp_t_u = sp_t[sm]
            sr, sp_p, sy = quat_to_euler_deg(
                sp["q_d[0]"][sm], sp["q_d[1]"][sm], sp["q_d[2]"][sm], sp["q_d[3]"][sm]
            )
            valid = np.isfinite(sr) & np.isfinite(sp_p) & np.isfinite(sy)
            if np.any(valid):
                sp_t_u = sp_t_u[valid]
                setpoint_att = dict(
                    samples=int(len(sp_t_u)),
                    roll_deg=summary_stats(angle_diff_deg(sr[valid], interp_truth(sp_t_u, "roll_deg"))),
                    pitch_deg=summary_stats(angle_diff_deg(sp_p[valid], interp_truth(sp_t_u, "pitch_deg"))),
                    yaw_deg=summary_stats(
                        angle_diff_deg(sy[valid], np.interp(sp_t_u, t_us, tr_y_unwrapped))
                    ),
                )
    except (KeyError, ValueError):
        pass

    # 4. Actuator saturation duration (motors and, for fixed-wing, servos)
    actuator = {}
    try:
        am_ds = u.get_dataset("actuator_motors").data
        mt = am_ds["timestamp"].astype(float)
        mm = (mt >= start_us) & (mt < end_us)
        if np.count_nonzero(mm) >= 2:
            mt_u = mt[mm]
            dt_s = np.diff(mt_u, append=end_us) / 1e6
            dt_s = np.clip(dt_s, 0.0, 0.1)
            n_ch = 4 if vehicle == "x500" else 1
            channels = []
            any_sat = np.zeros(len(mt_u), dtype=bool)
            for ch in range(n_ch):
                key = f"control[{ch}]"
                if key not in am_ds:
                    continue
                val = am_ds[key][mm]
                finite = np.isfinite(val)
                high = finite & (val >= 0.99)
                low = finite & (val <= 0.01)
                any_sat |= high
                channels.append(
                    dict(
                        channel=ch,
                        mean=float(np.nanmean(val[finite])) if np.any(finite) else 0.0,
                        max=float(np.nanmax(val[finite])) if np.any(finite) else 0.0,
                        saturated_high_s=float(dt_s[high].sum()),
                        saturated_low_s=float(dt_s[low].sum()),
                    )
                )
            actuator["motors"] = dict(
                samples=int(len(mt_u)),
                any_high_saturation_s=float(dt_s[any_sat].sum()),
                channels=channels,
            )
    except (KeyError, ValueError):
        pass

    if vehicle == "kestrel-e":
        try:
            sv = u.get_dataset("actuator_servos").data
            st = sv["timestamp"].astype(float)
            sm = (st >= start_us) & (st < end_us)
            if np.count_nonzero(sm) >= 2:
                st_u = st[sm]
                dt_s = np.clip(np.diff(st_u, append=end_us) / 1e6, 0.0, 0.1)
                channels = []
                any_sat = np.zeros(len(st_u), dtype=bool)
                for ch in range(4):
                    key = f"control[{ch}]"
                    if key not in sv:
                        continue
                    val = sv[key][sm]
                    finite = np.isfinite(val)
                    sat = finite & (np.abs(val) >= 0.98)
                    any_sat |= sat
                    channels.append(
                        dict(
                            channel=ch,
                            max_abs=float(np.nanmax(np.abs(val[finite]))) if np.any(finite) else 0.0,
                            saturated_s=float(dt_s[sat].sum()),
                        )
                    )
                actuator["servos"] = dict(
                    samples=int(len(st_u)),
                    any_saturation_s=float(dt_s[any_sat].sum()),
                    channels=channels,
                )
        except (KeyError, ValueError):
            pass

    return dict(
        estimator_vs_truth=dict(position_velocity=estimator_pos, attitude=estimator_att),
        setpoint_vs_truth=dict(attitude=setpoint_att),
        actuator_saturation=actuator,
    )


def summarize_hil_and_performance(folder: Path, start_us: int, end_us: int, backend: str) -> dict[str, Any]:
    """Summarize real-time factor, HIL RTT, holds, misses, or mark N/A for Gazebo."""
    if backend == "Gazebo":
        perf = dict(
            hil_rtt="not_applicable",
            hil_holds="not_applicable",
            hil_misses="not_applicable",
        )
        if (folder / "performance.json").is_file():
            p = json.loads((folder / "performance.json").read_text())
            perf["rtf"] = p["mission"]["rtf"]
            perf["cpu_s_per_sim_s"] = p["mission"]["cpu_s_per_sim_s"]
            perf["peak_rss_mib"] = p["mission"]["peak_rss_mib"]
            perf["sim_period_gt4"] = p["simulator"]["period"]["gt4"]
            perf["sim_period_gt24"] = p["simulator"]["period"]["gt24"]
        return perf

    out: dict[str, Any] = {}
    if (folder / "diagnostics.json").is_file():
        diag = json.loads((folder / "diagnostics.json").read_text())
        if diag.get("hil"):
            out["diagnostics_final_hil"] = diag["hil"]
    if (folder / "performance.json").is_file():
        p = json.loads((folder / "performance.json").read_text())
        out["rtf"] = p["mission"]["rtf"]
        out["cpu_s_per_sim_s"] = p["mission"]["cpu_s_per_sim_s"]
        out["peak_rss_mib"] = p["mission"]["peak_rss_mib"]
        if "hil" in p:
            h = p["hil"]
            out["hil_rtt_us"] = h["round_trip"]
            out["hil_holds"] = h["deadline_holds"]
            out["hil_misses"] = h["watchdog_misses"]
            out["hil_premature_steps"] = h["premature_steps"]
            out["hil_matched"] = h["matched"]
            out["hil_frames"] = h["frames"]
    elif (folder / "rust_hil.csv").is_file() or (folder / "wing_hil.csv").is_file():
        # Summarize raw HIL timing directly if performance.json wasn't pre-generated
        if (folder / "wing_hil.csv").is_file():
            rows = np.loadtxt(folder / "wing_hil.csv", delimiter=",", skiprows=1, dtype=np.int64)
            arm = rows[(rows[:, 1] >= start_us) & (rows[:, 1] < end_us)]
            if len(arm):
                send_ns = arm[:, 2]
                rtt_us = (arm[:, 3] - send_ns) / 1000.0
                dt_us = np.diff(send_ns) / 1000.0
                out["hil_frames"] = int(len(arm))
                out["hil_rtt_us"] = dict(
                    mean=float(rtt_us.mean()),
                    p50=float(np.median(rtt_us)),
                    p95=float(np.percentile(rtt_us, 95)),
                    p99=float(np.percentile(rtt_us, 99)),
                    max=float(rtt_us.max()),
                    over_4ms=int((rtt_us > 4000).sum()),
                    over_24ms=int((rtt_us > 24000).sum()),
                )
                out["send_interval_over_4ms"] = int((dt_us > 4000).sum())
                out["rtf_from_hil_clock"] = float((arm[-1, 1] - arm[0, 1]) * 1000.0 / (send_ns[-1] - send_ns[0]))
        elif (folder / "rust_hil.csv").is_file():
            sends = {}
            recvs = {}
            with (folder / "rust_hil.csv").open() as f:
                for line in f:
                    if not line.endswith(chr(10)):
                        continue
                    parts = line.strip().split(",")
                    if len(parts) != 5 or parts[1] != "0":
                        continue
                    stamp, ns = int(parts[2]), int(parts[4])
                    if start_us <= stamp < end_us:
                        if parts[0] == "S":
                            sends[stamp] = ns
                        elif parts[0] == "R":
                            recvs.setdefault(stamp, ns)
            common = sorted(sends.keys() & recvs.keys())
            if common:
                rtt_us = np.array([(recvs[k] - sends[k]) / 1000.0 for k in common])
                send_ns = np.array([sends[k] for k in common])
                out["hil_frames"] = int(len(common))
                out["hil_rtt_us"] = dict(
                    mean=float(rtt_us.mean()),
                    p50=float(np.median(rtt_us)),
                    p95=float(np.percentile(rtt_us, 95)),
                    p99=float(np.percentile(rtt_us, 99)),
                    max=float(rtt_us.max()),
                    over_4ms=int((rtt_us > 4000).sum()),
                    over_24ms=int((rtt_us > 24000).sum()),
                )
                out["rtf_from_hil_clock"] = float((common[-1] - common[0]) * 1000.0 / (send_ns[-1] - send_ns[0]))
    return out


def inspect_origin(u: ULog, layout: dict[str, Any], start_us: int) -> dict[str, Any]:
    """Record coordinate frame, geographic origin, and altitude reference."""
    frame_info: dict[str, Any] = dict(
        local_frame="NED",
        altitude_reference="relative_to_px4_home_and_site_ground",
        timebase=layout["timebase"],
    )
    if layout["config_json"] and layout["config_json"].is_file():
        cfg = json.loads(layout["config_json"].read_text(encoding="utf-8-sig"))
        if "home" in cfg:
            frame_info["config_home"] = cfg["home"]
    try:
        hp = u.get_dataset("home_position").data
        idx = int(np.searchsorted(hp["timestamp"], start_us, side="right")) - 1
        idx = max(0, min(idx, len(hp["timestamp"]) - 1))
        frame_info["px4_home"] = dict(
            lat_deg=float(hp["lat"][idx]),
            lon_deg=float(hp["lon"][idx]),
            alt_msl_m=float(hp["alt"][idx]),
        )
    except (KeyError, ValueError):
        pass
    return frame_info


def check_coverage(name, timestamps, start_us, end_us, *, lead_us=100_000):
    """Validate raw clocks before interpolation can hide missing flight samples."""
    t = np.asarray(timestamps, dtype=float)
    require(t.size >= 2 and np.isfinite(t).all() and np.all(np.diff(t) > 0),
            f"{name}: timestamps must be finite and strictly increasing")
    require(t[0] <= start_us + lead_us and t[-1] >= end_us - 100_000,
            f"{name}: missing coverage at flight boundary")
    left = max(0, int(t.searchsorted(start_us, side="right")) - 1)
    right = int(t.searchsorted(end_us)) + 1
    samples = t[left:right]
    require(samples.size >= 2, f"{name}: insufficient flight samples")
    gaps = np.diff(samples)
    k = int(gaps.argmax())
    require(gaps[k] <= 250_000,
            f"{name}: gap {gaps[k]/1e6:.3f}s at {samples[k]/1e6:.3f}s exceeds 0.250s")
    return dict(samples=int(samples.size), max_gap_ms=float(gaps[k] / 1000))


def logged_box_route(u, home, start_us, end_us):
    """Check flown discrete waypoints. Orbit skips 3..25 and requires separate readback."""
    if not home:
        return False
    try:
        data = u.get_dataset("navigator_mission_item").data
    except (KeyError, IndexError):
        return False
    from px4_box60 import route
    expected = list(route(home["lat_deg"], home["lon_deg"]))
    next_seq = 2
    for i in np.flatnonzero((data["timestamp"] >= start_us) & (data["timestamp"] <= end_us)):
        seq = int(data["sequence_current"][i])
        if seq < 2:
            continue
        if seq != next_seq or data["nav_cmd"][i] != expected[seq][4]:
            return False
        if seq == 30:
            return True
        x, y, z = expected[seq][-3:]
        # navigator_mission_item uses float32 degrees.
        if not (abs(data["latitude"][i] - x / 1e7) <= 5e-6
                and abs(data["longitude"][i] - y / 1e7) <= 1e-5
                and data["altitude_is_relative"][i] and abs(data["altitude"][i] - z) < .05):
            return False
        next_seq += 1
    return False


def align_run(folder: Path, export_csv: Path | None = None) -> dict[str, Any]:
    layout = detect_layout(folder)
    truth = load_truth(layout)
    topics = [
        "vehicle_status",
        "mission_result",
        "navigator_mission_item",
        "vehicle_local_position",
        "vehicle_attitude",
        "vehicle_attitude_setpoint",
        "vehicle_command",
        "vehicle_command_ack",
        "home_position",
        "actuator_motors",
        "actuator_servos",
        "vehicle_land_detected",
    ]
    u = ULog(str(layout["ulog"]), topics)
    arming = extract_arming_history(u)
    require(len(arming["intervals"]) >= 1, f"No armed interval found in {layout['ulog']}")
    # Use the primary flight interval (longest armed window if multiple exist)
    primary = max(arming["intervals"], key=lambda x: x["duration_s"])
    start_us, end_us = primary["arm_us"], primary["disarm_us"]

    # Fixed-wing truth starts on the first controller frame after arming.
    coverage = {"truth": check_coverage("truth", truth["t_us"], start_us, end_us,
                                        lead_us=300_000 if layout["vehicle"] == "kestrel-e" else 100_000)}
    for topic in ("vehicle_local_position", "vehicle_attitude"):
        coverage[topic] = check_coverage(topic, u.get_dataset(topic).data["timestamp_sample"],
                                         start_us, end_us)

    # Verify post-disarm tail coverage when truth has armed column
    post_disarm_tail_s = float((truth["t_us"][-1] - end_us) / 1e6)

    phases = extract_phases(u, start_us, end_us, layout["vehicle"])
    aligned = align_signals(u, truth, start_us, end_us, layout["vehicle"])
    perf = summarize_hil_and_performance(layout["work_dir"], start_us, end_us, layout["backend"])
    origin = inspect_origin(u, layout, start_us)
    mission = u.get_dataset("mission_result").data
    window = (mission["timestamp"] >= start_us) & (mission["timestamp"] <= end_us)
    # Include the last state before arming when the mission was uploaded earlier.
    prior = np.flatnonzero(mission["timestamp"] <= start_us)
    if len(prior):
        window[prior[-1]] = True
    mission_info = dict(
        ids=sorted({int(i) for i in mission["mission_id"][window] if i}),
        counts=sorted({int(i) for i in mission["seq_total"][window] if i}),
        finished=bool(np.any(mission["finished"][window])),
        failed=bool(np.any(mission["failure"][window])),
        valid=bool(np.any(mission["valid"][window])),
    )

    if layout["vehicle"] == "x500":
        mission_info["logged_box_route"] = logged_box_route(
            u, origin.get("config_home"), start_us, end_us)

    # Optional 50 Hz aligned CSV export for plotting / regression diffing
    if export_csv is not None:
        t_us = truth["t_us"].astype(float)
        grid = np.arange(max(start_us, int(t_us[0])), min(end_us, int(t_us[-1])), 20_000, dtype=float)
        lp = u.get_dataset("vehicle_local_position").data
        lp_t = lp["timestamp_sample"].astype(float)
        att = u.get_dataset("vehicle_attitude").data
        att_t = att["timestamp_sample"].astype(float)
        er, ep, ey = quat_to_euler_deg(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
        ey_u = np.rad2deg(np.unwrap(np.deg2rad(ey)))
        ty_u = np.rad2deg(np.unwrap(np.deg2rad(truth["yaw_deg"])))
        export_csv.parent.mkdir(parents=True, exist_ok=True)
        with export_csv.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "elapsed_s",
                    "sim_us",
                    "truth_n_m",
                    "truth_e_m",
                    "truth_d_m",
                    "ekf_n_m",
                    "ekf_e_m",
                    "ekf_d_m",
                    "truth_roll_deg",
                    "truth_pitch_deg",
                    "truth_yaw_deg",
                    "ekf_roll_deg",
                    "ekf_pitch_deg",
                    "ekf_yaw_deg",
                ]
            )
            tn = np.interp(grid, t_us, truth["pos_n"])
            te = np.interp(grid, t_us, truth["pos_e"])
            td = np.interp(grid, t_us, truth["pos_d"])
            en = np.interp(grid, lp_t, lp["x"])
            ee = np.interp(grid, lp_t, lp["y"])
            ed = np.interp(grid, lp_t, lp["z"])
            tr = np.interp(grid, t_us, truth["roll_deg"])
            tp = np.interp(grid, t_us, truth["pitch_deg"])
            ty = np.interp(grid, t_us, ty_u)
            ar = np.interp(grid, att_t, er)
            ap = np.interp(grid, att_t, ep)
            ay = np.interp(grid, att_t, ey_u)
            for i in range(len(grid)):
                w.writerow(
                    [
                        f"{(grid[i] - start_us) / 1e6:.6f}",
                        int(grid[i]),
                        f"{tn[i]:.6f}",
                        f"{te[i]:.6f}",
                        f"{td[i]:.6f}",
                        f"{en[i]:.6f}",
                        f"{ee[i]:.6f}",
                        f"{ed[i]:.6f}",
                        f"{tr[i]:.4f}",
                        f"{tp[i]:.4f}",
                        f"{ty[i]:.4f}",
                        f"{ar[i]:.4f}",
                        f"{ap[i]:.4f}",
                        f"{ay[i]:.4f}",
                    ]
                )

    result = dict(
        run=folder.resolve().name,
        vehicle=layout["vehicle"],
        backend=layout["backend"],
        px4_version=u.msg_info_dict.get("ver_sw"),
        airframe=int(u.initial_parameters.get("SYS_AUTOSTART", 0)),
        ulog_dropouts=len(u.dropouts),
        ulog_sha256=sha256_file(layout["ulog"]),
        truth_csv_sha256=sha256_file(layout["truth_csv"]),
        origin=origin,
        arming=arming,
        primary_window=primary,
        mission=mission_info,
        coverage=coverage,
        post_disarm_tail_s=post_disarm_tail_s,
        phases=phases,
        alignment=aligned,
        performance=perf,
    )

    # Attach existing fixed-wing metrics.json if present (Studio: in folder, CLI: parent of flight/)
    if layout["vehicle"] == "kestrel-e":
        for m_path in (layout["work_dir"] / "metrics.json", folder.resolve() / "metrics.json"):
            if m_path.is_file():
                result["fw_metrics"] = json.loads(m_path.read_text(encoding="utf-8"))
                break

    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="One or more flight archive directories")
    parser.add_argument("--out", type=Path, help="Write unified JSON report to this path")
    parser.add_argument("--export-csv", type=Path, help="Export 50 Hz aligned CSV (single run only)")
    args = parser.parse_args()
    if args.export_csv and len(args.runs) != 1:
        parser.error("--export-csv requires exactly one run directory")
    reports = [align_run(run, args.export_csv) for run in args.runs]
    payload = reports[0] if len(reports) == 1 else dict(runs=reports)
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + chr(10)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text, encoding="utf-8", newline=chr(10))
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
