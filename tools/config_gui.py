#!/usr/bin/env python3
"""Control panel for KestrelSim: local simulation run, environment setup and monitoring.

The web app served at ``/`` shows three main cards plus a 3D view card:

  * Simulation run - start/stop the local ``kestrel-sim`` binary with the
    current config, follow its console log and open the data report.
  * Environment setup - one-click checks and fixes for the JSBSim venv, the
    terrain scene and the Rust toolchain (shared logic in ``tools/setup_env.py``).
  * Data monitor - the live flight-data dashboard (``/monitor/``) that follows
    ``logs/kestrel_sim.csv``, identical to ``monitor/monitor_gui.py --live``.
  * 3D view - standalone popup (``/view/``) showing the latest simulator render.

The full configuration editor lives behind the "Configuration editor" button
(``/editor/``).

Usage:
    python tools/config_gui.py [config.json] [--host HOST] [--port PORT] [--no-open]
    python tools/config_gui.py [config.json] --check
"""
import argparse
import copy
import ipaddress
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

TEMPLATE = Path(__file__).with_name("config_gui_template.html")
CONTROL_TEMPLATE = Path(__file__).with_name("control_template.html")
VIEW_TEMPLATE = Path(__file__).with_name("view_template.html")
REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG_PATH = REPO_ROOT / "config" / "kestrel_sim.json"

MAX_BODY_BYTES = 4 * 1024 * 1024

# ---------------------------------------------------------------------------
# Defaults (mirroring serde defaults / Default impls in src/)
# ---------------------------------------------------------------------------

DEFAULT_HOME = {"lat_deg": 47.397742, "lon_deg": 8.545594, "alt_msl": 488.0}

AUTOPILOT_DEFAULTS = {
    # PX4 v1.18.0 multirotor defaults (MPC_THR_HOVER 0.5 -> 0.413 for F450).
    "mpc_xy_p": 0.95,
    "mpc_z_p": 1.0,
    "mpc_xy_vel_p_acc": 1.8,
    "mpc_z_vel_p_acc": 4.0,
    "mpc_xy_vel_i_acc": 0.4,
    "mpc_z_vel_i_acc": 2.0,
    "mpc_xy_vel_d_acc": 0.2,
    "mpc_z_vel_d_acc": 0.0,
    "mpc_xy_vel_max": 12.0,
    "mpc_z_vel_max_up": 3.0,
    "mpc_z_vel_max_dn": 1.5,
    "mpc_tiltmax_air_deg": 45.0,
    "mpc_tiltmax_lnd_deg": 12.0,
    "mpc_thr_min": 0.12,
    "mpc_thr_max": 1.0,
    "mpc_thr_xy_marg": 0.3,
    "mpc_acc_decouple": True,
    "mpc_thr_hover": 0.413,
    "mpc_xy_cruise": 5.0,
    "mpc_z_v_auto_up": 3.0,
    "mpc_z_v_auto_dn": 1.5,
    "mpc_acc_hor": 3.0,
    "mpc_acc_up_max": 4.0,
    "mpc_acc_down_max": 3.0,
    "mpc_jerk_auto": 4.0,
    "mpc_xy_traj_p": 0.5,
    "mpc_xy_err_max": 2.0,
    "mpc_z_err_max": 1.0,
    "mpc_tko_ramp_t": 3.0,
    "mpc_tko_speed": 1.5,
    "mpc_land_alt1": 10.0,
    "mpc_land_alt2": 5.0,
    "mpc_land_speed": 0.7,
    "com_spoolup_time": 1.0,
    "nav_mc_alt_rad": 0.8,
    "nav_acc_rad": 10.0,
    "mc_roll_p": 4.0,
    "mc_pitch_p": 4.0,
    "mc_yaw_p": 2.8,
    "mc_yaw_weight": 0.4,
    "mc_rollrate_max_deg": 220.0,
    "mc_pitchrate_max_deg": 220.0,
    "mc_yawrate_max_deg": 200.0,
    "mc_ref_w_n": 50.0,
    "mc_ref_ff": 0.0,
    "mc_ref_ff_max_deg": 100.0,
    "mc_rollrate_p": 0.15,
    "mc_rollrate_i": 0.2,
    "mc_rollrate_d": 0.003,
    "mc_rollrate_k": 1.0,
    "mc_pitchrate_p": 0.15,
    "mc_pitchrate_i": 0.2,
    "mc_pitchrate_d": 0.003,
    "mc_pitchrate_k": 1.0,
    "mc_yawrate_p": 0.2,
    "mc_yawrate_i": 0.1,
    "mc_yawrate_d": 0.0,
    "mc_yawrate_k": 1.0,
    "mc_rr_int_lim": 0.3,
    "mc_pr_int_lim": 0.3,
    "mc_yr_int_lim": 0.3,
    "mc_yaw_tq_cutoff": 2.0,
    "mc_airmode": 0,
    "mc_slew_rate_s": 0.0,
    "fw_cruise_airspeed_mps": 30.0,
    "fw_cruise_throttle": 0.55,
    "fw_k_airspeed": 0.05,
    "fw_k_heading": 1.2,
    "fw_max_bank_rad": math.radians(28.0),
    "fw_k_alt": 0.2,
    "fw_k_alt_i": 0.008,
    "fw_k_vz": 0.12,
    "fw_k_climb_throttle": 0.08,
    "fw_max_climb_rate_mps": 3.5,
    "fw_pitch_trim_rad": 0.05,
    "fw_max_pitch_rad": math.radians(16.0),
    "fw_k_roll_att": 3.0,
    "fw_k_roll_rate": 1.5,
    "fw_k_pitch_att": 3.0,
    "fw_k_pitch_rate": 1.5,
    "fw_k_yaw_rate": 2.5,
    "fw_loiter_radius_m": 200.0,
    "fw_loiter_right": True,
    "fw_wp_accept_radius": 45.0,
    "fw_min_airspeed": 16.0,
}

NUMERIC_AUTOPILOT_KEYS = [k for k, v in AUTOPILOT_DEFAULTS.items() if isinstance(v, float)]

CHANNEL_DEFAULTS = {
    "imu_acc": {"bias": 0.02, "scale": 0.0, "noise_sigma": 0.02, "drift_sigma_per_s": 0.0},
    "imu_gyro": {"bias": 0.0, "scale": 0.0, "noise_sigma": 0.002, "drift_sigma_per_s": 0.0},
    "baro": {"bias": 2.0, "scale": 0.0, "noise_sigma": 2.0, "drift_sigma_per_s": 0.0},
    "mag": {"bias": 0.0, "scale": 0.0, "noise_sigma": 0.001, "drift_sigma_per_s": 0.0},
}

GPS_DEFAULTS = {
    "pos_sigma_m": 0.0,
    "alt_sigma_m": 0.0,
    "vel_sigma_mps": 0.0,
    "drift_sigma_m_per_s": 0.0,
    "satellites": 10,
    "cog_sigma_deg": 0.0,
    "period_s": 0.2,
}

JSBSIM_DEFAULTS = {
    "model": "F450",
    "control": "quad_x",
    "root_dir": None,
    "aircraft_path": None,
    "engine_path": None,
    "systems_path": None,
    "start_engines": True,
    "init_properties": {},
    "ground_clearance_m": None,
}

_HSIZE = 4  # FdmKind::actuator_channels()


# ---------------------------------------------------------------------------
# Normalisation: fill missing serde defaults so the editor sees every field
# ---------------------------------------------------------------------------


def _fill_channel(raw):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        return raw
    return {
        "bias": raw.get("bias", 0.0),
        "scale": raw.get("scale", 0.0),
        "noise_sigma": raw.get("noise_sigma", 0.0),
        "drift_sigma_per_s": raw.get("drift_sigma_per_s", 0.0),
    }


def normalize_sensors(raw):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        return raw
    gps_raw = raw.get("gps", {})
    if gps_raw is None:
        gps_raw = {}
    if isinstance(gps_raw, dict):
        gps = {k: gps_raw.get(k, d) for k, d in GPS_DEFAULTS.items()}
    else:
        gps = gps_raw
    return {
        "enabled": raw.get("enabled", False),
        "imu_acc": _fill_channel(raw.get("imu_acc")),
        "imu_gyro": _fill_channel(raw.get("imu_gyro")),
        "baro": _fill_channel(raw.get("baro")),
        "mag": _fill_channel(raw.get("mag")),
        "gps": gps,
    }


def normalize_initial(raw):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        return raw
    return {
        "pos_ned": raw.get("pos_ned", [0.0, 0.0, 0.0]),
        "roll_deg": raw.get("roll_deg", 0.0),
        "pitch_deg": raw.get("pitch_deg", 0.0),
        "yaw_deg": raw.get("yaw_deg", 0.0),
        "airspeed_mps": raw.get("airspeed_mps", 0.0),
        "vel_ned": raw.get("vel_ned", None),
    }


def normalize_autopilot(raw):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        return raw
    return {k: raw.get(k, copy.deepcopy(d)) for k, d in AUTOPILOT_DEFAULTS.items()}


def normalize_fdm(raw):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        return raw
    if raw.get("type", "jsbsim") != "jsbsim":
        return raw
    out = {"type": "jsbsim"}
    for k, d in JSBSIM_DEFAULTS.items():
        out[k] = raw.get(k, copy.deepcopy(d))
    return out


def normalize_vehicle(raw):
    if not isinstance(raw, dict):
        return raw
    hil = raw.get("hil_tcp", None)
    if isinstance(hil, dict):
        hil = {"bind": hil.get("bind", "127.0.0.1:4560")}
    return {
        "name": raw.get("name", ""),
        "visual_model": raw.get("visual_model", "iris"),
        "sysid": raw.get("sysid", 1),
        "compid": raw.get("compid", 1),
        "udp_bind": raw.get("udp_bind", "127.0.0.1:14560"),
        "input_mode": raw.get("input_mode", "hil"),
        "demo_mission": raw.get("demo_mission", None),
        "hil_encoding": raw.get("hil_encoding", None),
        "hil_channels": raw.get("hil_channels", None),
        "hil_failsafe_timeout_s": raw.get("hil_failsafe_timeout_s", 2.0),
        "hil_tcp": hil,
        "initial": normalize_initial(raw.get("initial")),
        "autopilot": normalize_autopilot(raw.get("autopilot")),
        "sensors": normalize_sensors(raw.get("sensors")),
        "fdm": normalize_fdm(raw.get("fdm")),
    }


def normalize(raw):
    if not isinstance(raw, dict):
        raw = {}
    home_raw = raw.get("home", {})
    if not isinstance(home_raw, dict):
        home_raw = {}
    home = {k: home_raw.get(k, d) for k, d in DEFAULT_HOME.items()}
    vehicles_raw = raw.get("vehicles")
    if vehicles_raw is None:
        vehicles_raw = [{}]
    if isinstance(vehicles_raw, list):
        vehicles = [normalize_vehicle(v) for v in vehicles_raw]
    else:
        vehicles = vehicles_raw
    return {
        "dt": raw.get("dt", 0.004),
        "home": home,
        "wind_ned_mps": raw.get("wind_ned_mps", [0.0, 0.0, 0.0]),
        "log_csv": raw.get("log_csv", None),
        "snapshot_udp": raw.get("snapshot_udp", None),
        "vehicles": vehicles,
    }


def default_config():
    """Editor default matching the repository's shipped quad-X config."""
    return normalize({
        "dt": 0.004,
        "home": {"lat_deg": 48.55614, "lon_deg": -123.38194, "alt_msl": 19.0},
        "wind_ned_mps": [0.0, 0.0, 0.0],
        "log_csv": "logs/kestrel_sim.csv",
        "snapshot_udp": None,
        "vehicles": [{
            "name": "kestrel_quad",
            "sysid": 1,
            "compid": 1,
            "udp_bind": "127.0.0.1:14560",
            "input_mode": "direct",
            "demo_mission": "sweep",
            "hil_encoding": None,
            "hil_channels": None,
            "hil_failsafe_timeout_s": 2.0,
            "hil_tcp": None,
            "initial": {"pos_ned": [0.0, 0.0, 0.0], "roll_deg": 0.0, "pitch_deg": 0.0,
                        "yaw_deg": 0.0, "airspeed_mps": 0.0, "vel_ned": None},
            "autopilot": copy.deepcopy(AUTOPILOT_DEFAULTS),
            "sensors": {
                "enabled": False,
                "imu_acc": {"bias": 0.0, "scale": 0.0, "noise_sigma": 0.02, "drift_sigma_per_s": 0.0},
                "imu_gyro": {"bias": 0.0, "scale": 0.0, "noise_sigma": 0.002, "drift_sigma_per_s": 0.0},
                "baro": {"bias": 2.0, "scale": 0.0, "noise_sigma": 2.0, "drift_sigma_per_s": 0.0},
                "mag": {"bias": 0.0, "scale": 0.0, "noise_sigma": 0.001, "drift_sigma_per_s": 0.0},
                "gps": {"pos_sigma_m": 0.0, "alt_sigma_m": 0.0, "vel_sigma_mps": 0.0,
                        "drift_sigma_m_per_s": 0.0, "satellites": 12, "cog_sigma_deg": 0.0,
                        "period_s": 0.2},
            },
            "fdm": copy.deepcopy(JSBSIM_DEFAULTS),
        }],
    })


# ---------------------------------------------------------------------------
# Validation (mirrors crates/config/src/config.rs::validate)
# ---------------------------------------------------------------------------


def _is_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _is_int(value, lo=None, hi=None):
    if not isinstance(value, int) or isinstance(value, bool):
        return False
    if lo is not None and value < lo:
        return False
    if hi is not None and value > hi:
        return False
    return True


def parse_socket_addr(value):
    """Validate an IP:port literal like Rust's SocketAddr::from_str.

    Returns ``(version, normalised ip string, port)`` for duplicate checks.
    """
    if not isinstance(value, str) or not value or any(ch.isspace() for ch in value):
        raise ValueError("invalid socket address")
    if value.startswith("["):
        end = value.find("]")
        if end < 0 or end + 1 >= len(value) or value[end + 1] != ":":
            raise ValueError("invalid IPv6 socket address")
        host = value[1:end]
        port_s = value[end + 2:]
        ip = ipaddress.IPv6Address(host)
        version = 6
    else:
        if value.count(":") != 1:
            raise ValueError("invalid IPv4 socket address")
        host, port_s = value.split(":")
        ip = ipaddress.IPv4Address(host)
        version = 4
    if not (port_s.isascii() and port_s.isdigit()):
        raise ValueError("invalid port")
    port = int(port_s)
    if port > 65535:
        raise ValueError("port out of range")
    return (version, str(ip), port)


def validate(config):
    """Return a list of human-readable config errors (empty = valid)."""
    errors = []
    if not isinstance(config, dict):
        return ["config must be a JSON object"]

    dt = config.get("dt")
    if not _is_number(dt):
        errors.append("dt must be a finite number")
    elif not (0.0005 <= float(dt) <= 0.05):
        errors.append(f"dt={dt} is out of range (0.0005..0.05 s)")

    home = config.get("home")
    if not isinstance(home, dict):
        errors.append("home must be an object")
    else:
        lat = home.get("lat_deg")
        lon = home.get("lon_deg")
        alt = home.get("alt_msl")
        if (not (_is_number(lat) and _is_number(lon) and _is_number(alt))
                or abs(float(lat)) > 90.0 or abs(float(lon)) > 180.0):
            errors.append("home latitude/longitude/altitude out of range")

    wind = config.get("wind_ned_mps")
    if not isinstance(wind, list) or len(wind) != 3:
        errors.append("wind_ned_mps must be an array of 3 finite numbers")
    elif any(not _is_number(v) for v in wind):
        errors.append("wind_ned_mps must be finite")

    log_csv = config.get("log_csv")
    if log_csv is not None and not isinstance(log_csv, str):
        errors.append("log_csv must be a string or null")

    snap = config.get("snapshot_udp")
    if snap is not None:
        if not isinstance(snap, str):
            errors.append("snapshot_udp must be an IP:port literal or null")
        else:
            try:
                parse_socket_addr(snap)
            except ValueError:
                errors.append(
                    f"snapshot_udp '{snap}' must be an IP:port literal (e.g. 127.0.0.1:14600)")

    vehicles = config.get("vehicles")
    if not isinstance(vehicles, list):
        errors.append("vehicles must be an array")
        return errors
    if len(vehicles) < 1 or len(vehicles) > 16:
        errors.append(f"vehicles count {len(vehicles)} is out of range (1..=16)")

    names = set()
    sysids = set()
    binds = set()
    hil_binds = set()

    for idx, v in enumerate(vehicles):
        if not isinstance(v, dict):
            errors.append(f"vehicle[{idx}] must be an object")
            continue

        name = v.get("name")
        if not isinstance(name, str) or not name.strip():
            errors.append("vehicle name must not be empty")
            label = f"vehicle[{idx}]"
        else:
            label = f"vehicle '{name}'"
            if name in names:
                errors.append(f"duplicate vehicle name '{name}'")
            names.add(name)

        sysid = v.get("sysid")
        if not _is_int(sysid, 0, 255):
            errors.append(f"{label}: sysid must be an integer in 1..=254")
        elif sysid == 0 or sysid == 255:
            errors.append(f"{label}: sysid must be in 1..=254 (got {sysid})")
        elif sysid in sysids:
            errors.append(f"duplicate sysid {sysid} on '{name if isinstance(name, str) else idx}'")
        else:
            sysids.add(sysid)

        compid = v.get("compid")
        if not _is_int(compid, 0, 255):
            errors.append(f"{label}: compid must be an integer in 0..=255")
        elif compid == 0:
            errors.append(f"{label}: compid must be non-zero")

        if v.get("visual_model", "iris") not in ("iris", "tarot650"):
            errors.append(f"{label}: invalid visual_model")
        input_mode = v.get("input_mode")
        if input_mode not in ("hil", "direct"):
            errors.append(f"{label}: input_mode must be \"hil\" or \"direct\"")

        demo = v.get("demo_mission")
        if demo is not None:
            if input_mode != "direct":
                errors.append(f"{label}: demo_mission requires input_mode = \"direct\"")
            elif demo not in ("sweep", "orchard", "orchard100", "box60"):
                errors.append(f"{label}: demo_mission must be sweep, orchard, orchard100, box60 or null")

        hil_enc = v.get("hil_encoding")
        if hil_enc is not None and hil_enc not in ("unit", "signed", "centered"):
            errors.append(f"{label}: hil_encoding must be unit, signed, centered or null")

        udp_bind = v.get("udp_bind")
        if not isinstance(udp_bind, str):
            errors.append(f"{label}: udp_bind '{udp_bind}' must be an IP:port literal")
        else:
            try:
                key = parse_socket_addr(udp_bind)
                if key[2] != 0:
                    if key in binds:
                        errors.append(f"duplicate udp_bind {udp_bind} on '{name}'")
                    else:
                        binds.add(key)
            except ValueError:
                errors.append(f"{label}: udp_bind '{udp_bind}' must be an IP:port literal")

        failsafe = v.get("hil_failsafe_timeout_s")
        if not _is_number(failsafe) or float(failsafe) < 0.0:
            errors.append(f"{label}: hil_failsafe_timeout_s must be >= 0")

        hil = v.get("hil_tcp")
        if hil is not None:
            if input_mode != "hil":
                errors.append(f"{label}: hil_tcp requires input_mode = \"hil\"")
            if not isinstance(hil, dict) or not isinstance(hil.get("bind"), str):
                errors.append(f"{label}: hil_tcp.bind must be an IP:port literal")
            else:
                hil_bind = hil["bind"]
                try:
                    key = parse_socket_addr(hil_bind)
                    if key[2] != 0:
                        if key in hil_binds:
                            errors.append(f"duplicate HIL TCP bind {hil_bind} on '{name}'")
                        else:
                            hil_binds.add(key)
                except ValueError:
                    errors.append(f"{label}: hil_tcp.bind '{hil_bind}' must be an IP:port literal")

        init = v.get("initial")
        init_ok = isinstance(init, dict)
        if init_ok:
            pos = init.get("pos_ned")
            if not (isinstance(pos, list) and len(pos) == 3
                    and all(_is_number(x) for x in pos)):
                init_ok = False
            for k in ("roll_deg", "pitch_deg", "yaw_deg", "airspeed_mps"):
                if not _is_number(init.get(k)):
                    init_ok = False
            vel = init.get("vel_ned")
            if vel is not None and not (isinstance(vel, list) and len(vel) == 3
                                        and all(_is_number(x) for x in vel)):
                init_ok = False
        if not init_ok:
            errors.append(f"{label}: invalid initial state")

        fdm = v.get("fdm")
        if not isinstance(fdm, dict):
            errors.append(f"{label}: fdm must be an object")
        else:
            if fdm.get("type") != "jsbsim":
                errors.append(f"{label}: fdm.type must be \"jsbsim\"")
            if fdm.get("control") not in ("quad_x", "fixed_wing"):
                errors.append(f"{label}: fdm.control must be \"quad_x\" or \"fixed_wing\"")
            model = fdm.get("model")
            if not isinstance(model, str) or not model.strip():
                errors.append(f"{label}: jsbsim model must not be empty")
            for k in ("root_dir", "aircraft_path", "engine_path", "systems_path"):
                if fdm.get(k) is not None and not isinstance(fdm.get(k), str):
                    errors.append(f"{label}: fdm.{k} must be a string or null")
            if not isinstance(fdm.get("start_engines"), bool):
                errors.append(f"{label}: fdm.start_engines must be true or false")
            props = fdm.get("init_properties")
            if not isinstance(props, dict):
                errors.append(f"{label}: fdm.init_properties must be an object")
            else:
                for pk, pv in props.items():
                    if not _is_number(pv):
                        errors.append(
                            f"{label}: fdm.init_properties['{pk}'] must be a finite number")
            gc = fdm.get("ground_clearance_m")
            if gc is not None and (not _is_number(gc) or float(gc) <= 0.0):
                errors.append(f"{label}: ground_clearance_m must be > 0")

        channels = v.get("hil_channels")
        if channels is not None:
            if (not isinstance(channels, list)
                    or any(not _is_int(i, 0) for i in channels)):
                errors.append(f"{label}: hil_channels must be an array of non-negative integers")
            else:
                if len(channels) < _HSIZE:
                    errors.append(f"{label}: hil_channels needs at least {_HSIZE} entries")
                if any(i >= 16 for i in channels):
                    errors.append(f"{label}: hil_channels indices must be < 16")

        ap = v.get("autopilot")
        if not isinstance(ap, dict):
            errors.append(f"{label}: autopilot must be an object")
        else:
            ap_ok = True
            for k in NUMERIC_AUTOPILOT_KEYS:
                if not _is_number(ap.get(k)):
                    errors.append(f"{label}: autopilot.{k} must be finite")
                    ap_ok = False
            if not isinstance(ap.get("fw_loiter_right"), bool):
                errors.append(f"{label}: autopilot.fw_loiter_right must be true or false")
            if not isinstance(ap.get("mpc_acc_decouple"), bool):
                errors.append(f"{label}: autopilot.mpc_acc_decouple must be true or false")
            if ap.get("mc_airmode") not in (0, 1, 2):
                errors.append(f"{label}: autopilot.mc_airmode must be 0, 1 or 2")
            if ap_ok:
                if (ap["fw_cruise_airspeed_mps"] <= ap["fw_min_airspeed"]
                        or ap["fw_min_airspeed"] <= 0.0):
                    errors.append(
                        f"{label}: fw_cruise_airspeed_mps must exceed fw_min_airspeed > 0")
                if ap["fw_loiter_radius_m"] <= 0.0:
                    errors.append(f"{label}: fw_loiter_radius_m must be > 0")
                if (ap["mpc_xy_vel_max"] <= 0.0 or ap["mpc_z_vel_max_up"] <= 0.0
                        or ap["mpc_z_vel_max_dn"] <= 0.0 or ap["mpc_xy_cruise"] <= 0.0
                        or ap["mpc_acc_hor"] <= 0.0 or ap["mpc_jerk_auto"] <= 0.0
                        or ap["mpc_tiltmax_air_deg"] <= 0.0 or ap["mpc_tiltmax_air_deg"] >= 90.0
                        or ap["mpc_tiltmax_lnd_deg"] <= 0.0 or ap["mpc_tiltmax_lnd_deg"] >= 90.0
                        or ap["mpc_thr_hover"] <= 0.0 or ap["mpc_thr_hover"] >= 1.0
                        or ap["mc_roll_p"] <= 0.0 or ap["mc_pitch_p"] <= 0.0
                        or ap["mc_rollrate_p"] <= 0.0 or ap["mc_pitchrate_p"] <= 0.0
                        or ap["nav_acc_rad"] <= 0.0):
                    errors.append(f"{label}: multirotor autopilot limits/gains must be > 0")
                half_pi = math.pi / 2.0
                if (ap["fw_max_bank_rad"] <= 0.0 or ap["fw_max_bank_rad"] >= half_pi
                        or ap["fw_max_pitch_rad"] <= 0.0 or ap["fw_max_pitch_rad"] >= half_pi
                        or ap["fw_loiter_radius_m"] <= 0.0):
                    errors.append(f"{label}: fixed-wing autopilot limits are invalid")

        sensors = v.get("sensors")
        if not isinstance(sensors, dict):
            errors.append(f"{label}: sensors must be an object")
        else:
            if not isinstance(sensors.get("enabled"), bool):
                errors.append(f"{label}: sensors.enabled must be true or false")
            for ch in ("imu_acc", "imu_gyro", "baro", "mag"):
                chan = sensors.get(ch)
                if not isinstance(chan, dict):
                    errors.append(f"{label}: sensors.{ch} must be an object")
                    continue
                for k in ("bias", "scale", "noise_sigma", "drift_sigma_per_s"):
                    if not _is_number(chan.get(k)):
                        errors.append(f"{label}: sensors.{ch}.{k} must be a finite number")
            gps = sensors.get("gps")
            if not isinstance(gps, dict):
                errors.append(f"{label}: sensors.gps must be an object")
            else:
                for k in ("pos_sigma_m", "alt_sigma_m", "vel_sigma_mps",
                          "drift_sigma_m_per_s", "cog_sigma_deg", "period_s"):
                    if not _is_number(gps.get(k)):
                        errors.append(f"{label}: sensors.gps.{k} must be a finite number")
                if not _is_int(gps.get("satellites"), 0, 255):
                    errors.append(f"{label}: sensors.gps.satellites must be an integer in 0..=255")

    return errors


# ---------------------------------------------------------------------------
# Strict JSON helpers
# ---------------------------------------------------------------------------


def _reject_constant(value):
    raise ValueError(f"invalid JSON number: {value}")


def loads_strict(text):
    return json.loads(text, parse_constant=_reject_constant)


def dumps_pretty(data):
    return json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n"


def _utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


# ---------------------------------------------------------------------------
# Local simulator process support: start/stop kestrel-sim from the panel
# ---------------------------------------------------------------------------

RUN_META_FILE = "run_meta.json"
RUN_CONFIG_FILE = "run_config.json"
CONSOLE_LOG = "kestrel_sim_console.log"
CSV_NAME = "kestrel_sim.csv"
REPORT_NAME = "monitor_report.html"

_RUN_LOCK = threading.Lock()
_RUN_PROCESS = None
_RUN_LOG = None
_RUN_META = {}


def _default_run_dir():
    env = os.environ.get("KESTREL_RUN_DIR")
    if env:
        return Path(env)
    return REPO_ROOT


def _logs_dir(run_dir):
    return Path(run_dir) / "logs"


def _binary_candidates():
    exe = "kestrel-sim.exe" if os.name == "nt" else "kestrel-sim"
    env = os.environ.get("KESTREL_SIM_BIN")
    cands = [Path(env)] if env else []
    cands += [REPO_ROOT / "target" / "release" / exe,
              REPO_ROOT / "target" / "debug" / exe]
    return cands


def sim_binary():
    for path in _binary_candidates():
        if path.is_file():
            return path
    return None


def check_env(config_path=None):
    """Run setup_env.check(); import lazily so the editor works without it."""
    try:
        import setup_env
    except ImportError:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import setup_env
    return setup_env.check(config_path or self_config_path())


def self_config_path():
    return DEFAULT_CONFIG_PATH


def _process_state():
    global _RUN_PROCESS
    proc = _RUN_PROCESS
    if proc is None:
        return False, None, None
    code = proc.poll()
    if code is None:
        return True, proc.pid, None
    return False, proc.pid, code


def run_status(run_dir):
    binary = sim_binary()
    cands = _binary_candidates()
    running, pid, exit_code = _process_state()
    logs_dir = _logs_dir(run_dir)
    state = "running" if running else "stopped"
    if exit_code is not None:
        state = f"exited ({exit_code})"
    meta = dict(_RUN_META)
    meta_path = logs_dir / RUN_META_FILE
    if not meta and meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            meta = {}
    return {
        "ok": True,
        "available": binary is not None,
        "binary": str(binary or cands[0]),
        "binary_msg": str(binary) if binary else "not built (run: cargo build --release)",
        "running": running,
        "state": state,
        "pid": pid,
        "started_at": meta.get("started_at", ""),
        "dir": str(run_dir),
        "config_path": meta.get("config", ""),
        "csv_exists": (logs_dir / CSV_NAME).is_file(),
        "report_exists": (logs_dir / REPORT_NAME).is_file(),
    }


def stop_run(run_dir=None):
    global _RUN_PROCESS, _RUN_LOG
    with _RUN_LOCK:
        proc = _RUN_PROCESS
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=5)
            except Exception:
                try:
                    proc.kill()
                    proc.wait(timeout=5)
                except Exception:
                    pass
        _RUN_PROCESS = None
        if _RUN_LOG is not None:
            try:
                _RUN_LOG.close()
            except Exception:
                pass
            _RUN_LOG = None
    return {"ok": True, "state": "stopped"}


def start_run(cfg, run_dir):
    """Start the local kestrel-sim binary with ``cfg`` as its config."""
    global _RUN_PROCESS, _RUN_LOG, _RUN_META
    errors = validate(cfg)
    if errors:
        return {"ok": False, "errors": errors}
    binary = sim_binary()
    if binary is None:
        return {"ok": False, "errors": [
            "simulator binary not found; build it with `cargo build --release` "
            "(or set KESTREL_SIM_BIN)"]}
    stop_run(run_dir)
    run_dir = Path(run_dir)
    logs_dir = _logs_dir(run_dir)
    logs_dir.mkdir(parents=True, exist_ok=True)
    run_cfg = logs_dir / RUN_CONFIG_FILE
    run_cfg.write_text(dumps_pretty(cfg), encoding="utf-8")
    env = dict(os.environ)
    env["KESTREL_SIM_CONFIG"] = str(run_cfg)
    log_path = logs_dir / CONSOLE_LOG
    try:
        log_fh = open(log_path, "w", encoding="utf-8", errors="replace")
        proc = subprocess.Popen(
            [str(binary)], cwd=str(REPO_ROOT), env=env,
            stdout=log_fh, stderr=subprocess.STDOUT)
    except OSError as exc:
        return {"ok": False, "errors": [f"failed to start {binary}: {exc}"]}
    meta = {
        "binary": str(binary),
        "pid": proc.pid,
        "started_at": _utc_now(),
        "config": str(run_cfg),
        "dir": str(run_dir),
    }
    try:
        (logs_dir / RUN_META_FILE).write_text(
            json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    except OSError:
        pass
    with _RUN_LOCK:
        _RUN_PROCESS = proc
        _RUN_LOG = log_fh
        _RUN_META = meta
    return {"ok": True, "running": True, "state": "running", **meta}


def run_logs(run_dir, lines=400):
    logs_dir = _logs_dir(run_dir)
    chunks = []
    path = logs_dir / CONSOLE_LOG
    if path.is_file():
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
            if text.strip():
                chunks.append([CONSOLE_LOG,
                               "\n".join(text.rstrip().splitlines()[-lines:])])
        except OSError as exc:
            chunks.append([CONSOLE_LOG, f"<cannot read: {exc}>"])
    csv_path = logs_dir / CSV_NAME
    csv_rows = None
    if csv_path.is_file():
        try:
            with csv_path.open(encoding="utf-8", errors="replace") as fh:
                csv_rows = sum(1 for _ in fh)
        except OSError:
            csv_rows = None
    return {
        "ok": True,
        "chunks": chunks,
        "csv_rows": csv_rows,
        "report_exists": (logs_dir / REPORT_NAME).is_file(),
    }


def run_screenshot(run_dir):
    """Return the latest render written by the simulator (auto_screenshot)."""
    logs_dir = _logs_dir(run_dir)
    for name in ("terrain_shot2.png", "terrain_shot1.png", "kestrel_shot.png"):
        p = logs_dir / name
        if p.is_file():
            try:
                return 200, p.read_bytes()
            except OSError:
                pass
    return 404, b"no screenshot available"


def build_monitor_report(run_dir):
    """Generate logs/monitor_report.html from the current CSV log."""
    try:
        for p in (str(REPO_ROOT), str(REPO_ROOT / "monitor")):
            if p not in sys.path:
                sys.path.insert(0, p)
        from monitor.monitor_gui import build_report
        logs_dir = _logs_dir(run_dir)
        csv_path = logs_dir / CSV_NAME
        if not csv_path.is_file():
            return {"ok": False, "errors": [f"no CSV log yet: {csv_path}"]}
        out = build_report(csv_path, logs_dir / REPORT_NAME)
        return {"ok": True, "path": str(out), "url": "/report/"}
    except Exception as exc:
        return {"ok": False, "errors": [str(exc)]}


def open_target(uri, local_path=None):
    is_wsl = False
    try:
        version = Path("/proc/version").read_text(encoding="utf-8", errors="ignore")
        is_wsl = "microsoft" in version.lower()
    except OSError:
        pass
    if is_wsl:
        try:
            target = uri
            if local_path is not None:
                target = subprocess.check_output(
                    ["wslpath", "-w", str(local_path)], text=True).strip()
            subprocess.Popen(["cmd.exe", "/c", "start", "", target],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True
        except Exception:
            pass
    try:
        return webbrowser.open(uri)
    except Exception:
        return False


# ---------------------------------------------------------------------------
# Environment setup background task (shared with the control panel)
# ---------------------------------------------------------------------------

class SetupTask:
    """Run environment setup actions in a background thread; expose progress."""

    def __init__(self, actions):
        self.actions = list(actions)
        self.lock = threading.Lock()
        self.lines = []           # [(action, text)]
        self.running = False
        self.done = False
        self.ok = True
        self.error = ""
        self._thread = None

    def start(self):
        with self.lock:
            if self.running:
                return False
            self.running = True
            self.done = False
            self.ok = True
            self.error = ""
            self.lines = []
        self._thread = threading.Thread(target=self._work, daemon=True)
        self._thread.start()
        return True

    def _work(self):
        ok = True
        try:
            try:
                import setup_env
            except ImportError:
                sys.path.insert(0, str(Path(__file__).resolve().parent))
                import setup_env
            for action in self.actions:
                self._append(action, f"== starting setup: {action}")
                try:
                    for line in setup_env.run_setup(action):
                        self._append(action, line)
                except Exception as exc:
                    ok = False
                    self._append(action, f"ERROR: {exc}")
                    break
        finally:
            with self.lock:
                self.ok = ok
                self.error = "" if ok else "one or more setup actions failed"
                self.done = True
                self.running = False

    def _append(self, action, text):
        with self.lock:
            self.lines.append((action, text))
            if len(self.lines) > 2000:
                self.lines = self.lines[-1000:]

    def snapshot(self):
        with self.lock:
            return {
                "running": self.running,
                "done": self.done,
                "ok": self.ok,
                "error": self.error,
                "actions": list(self.actions),
                "lines": list(self.lines[-200:]) if self.running else list(self.lines),
            }


SETUP_TASK = None  # one shared background task per server process


def _setup_task():
    global SETUP_TASK
    if SETUP_TASK is None:
        SETUP_TASK = SetupTask([])
    return SETUP_TASK


# ---------------------------------------------------------------------------
# HTTP server
# ---------------------------------------------------------------------------


class ConfigHandler(BaseHTTPRequestHandler):
    config_path: Path = DEFAULT_CONFIG_PATH
    template_path: Path = TEMPLATE
    control_template_path: Path = CONTROL_TEMPLATE
    monitor_template_path: Path = TEMPLATE
    run_dir: Path = None
    server_version = "kestrel-sim-control/1.0"

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, content_type):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, code, obj):
        body = json.dumps(obj, ensure_ascii=False, allow_nan=False,
                          separators=(",", ":")).encode("utf-8")
        self._send(code, body, "application/json; charset=utf-8")

    def _revision(self):
        try:
            st = self.config_path.stat()
            return f"{st.st_mtime_ns}:{st.st_size}"
        except OSError:
            return None

    def _read_body(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            raise ValueError("invalid Content-Length")
        if length <= 0:
            raise ValueError("empty request body")
        if length > MAX_BODY_BYTES:
            raise ValueError("request body too large")
        raw = self.rfile.read(length)
        try:
            return loads_strict(raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as exc:
            raise ValueError(f"invalid JSON: {exc}")

    def _config_response(self):
        path = self.config_path
        try:
            text = path.read_text(encoding="utf-8-sig")
        except FileNotFoundError:
            cfg = default_config()
            return 200, {
                "ok": True,
                "config": cfg,
                "default_config": default_config(),
                "path": str(path),
                "exists": False,
                "revision": None,
                "errors": validate(cfg),
            }
        except OSError as exc:
            return 500, {"ok": False, "errors": [f"cannot read {path}: {exc}"]}
        try:
            raw = loads_strict(text)
        except ValueError as exc:
            return 422, {
                "ok": False,
                "path": str(path),
                "revision": self._revision(),
                "errors": [f"invalid config JSON: {exc}"],
            }
        if not isinstance(raw, dict):
            return 422, {
                "ok": False,
                "path": str(path),
                "revision": self._revision(),
                "errors": ["config root must be a JSON object"],
            }
        cfg = normalize(raw)
        return 200, {
            "ok": True,
            "config": cfg,
            "default_config": default_config(),
            "path": str(path),
            "exists": True,
            "revision": self._revision(),
            "errors": validate(cfg),
        }

    def do_GET(self):
        route = urlsplit(self.path).path
        if route in ("/", "/index.html", "/control.html"):
            try:
                body = self.control_template_path.read_bytes()
            except OSError as exc:
                self._send_json(500, {"ok": False, "errors": [f"cannot read template: {exc}"]})
                return
            self._send(200, body, "text/html; charset=utf-8")
        elif route == "/editor/":
            try:
                body = self.template_path.read_bytes()
            except OSError as exc:
                self._send_json(500, {"ok": False, "errors": [f"cannot read template: {exc}"]})
                return
            self._send(200, body, "text/html; charset=utf-8")
        elif route == "/view/":
            # Standalone 3D view popup: full-size live screenshot with auto-refresh.
            try:
                body = VIEW_TEMPLATE.read_bytes()
            except OSError as exc:
                self._send_json(500, {"ok": False, "errors": [f"cannot read template: {exc}"]})
                return
            self._send(200, body, "text/html; charset=utf-8")
        elif route == "/monitor/":
            # Render the live dashboard with the current payload embedded so
            # the page works immediately and then polls /api/monitor.
            try:
                for p in (str(REPO_ROOT), str(REPO_ROOT / "monitor")):
                    if p not in sys.path:
                        sys.path.insert(0, p)
                from monitor.monitor_gui import render_html
                body = render_html(self._monitor_payload()).encode("utf-8")
            except Exception as exc:
                self._send_json(500, {"ok": False, "errors": [f"cannot render monitor: {exc}"]})
                return
            self._send(200, body, "text/html; charset=utf-8")
        elif route in ("/report/", "/report/monitor_report.html"):
            report = _logs_dir(self.run_dir) / REPORT_NAME
            try:
                body = report.read_bytes()
            except OSError:
                self._send_json(404, {
                    "ok": False,
                    "errors": ["no report yet; generate it from the control panel"],
                })
                return
            self._send(200, body, "text/html; charset=utf-8")
        elif route == "/api/monitor":
            payload = self._monitor_payload()
            self._send_json(200, payload)
        elif route == "/api/run/status":
            self._send_json(200, run_status(self.run_dir))
        elif route == "/api/run/logs":
            payload = run_logs(self.run_dir, lines=400)
            self._send_json(200, payload)
        elif route == "/api/run/screenshot":
            code, data = run_screenshot(self.run_dir)
            if code == 200:
                self._send(code, data, "image/png")
            else:
                self._send_json(404, {"ok": False, "errors": ["no screenshot available yet"]})
        elif route == "/api/env/check":
            self._send_json(200, {"ok": True, "checks": check_env()})
        elif route == "/api/env/setup/status":
            self._send_json(200, _setup_task().snapshot())
        elif route == "/api/config":
            code, payload = self._config_response()
            self._send_json(code, payload)
        elif route == "/api/health":
            self._send_json(200, {"ok": True, "path": str(self.config_path)})
        elif route == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self._send(404, b"not found", "text/plain; charset=utf-8")

    def _monitor_payload(self):
        # Reuse the data monitor payload shape (make_payload / empty_payload).
        try:
            for p in (str(REPO_ROOT), str(REPO_ROOT / "monitor")):
                if p not in sys.path:
                    sys.path.insert(0, p)
            from monitor.monitor_gui import make_payload, empty_payload
            csv_path = _logs_dir(self.run_dir) / CSV_NAME
            live = {"endpoint": "/api/monitor", "interval_ms": 1000}
            if not csv_path.is_file():
                return empty_payload(csv_path, live)
            return make_payload(csv_path, live)
        except Exception as exc:
            return {"ok": False, "error": str(exc), "live": {"endpoint": "/api/monitor", "interval_ms": 1000}}

    def do_POST(self):
        route = urlsplit(self.path).path
        if route == "/api/env/setup":
            try:
                body = self._read_body()
            except ValueError as exc:
                self._send_json(400, {"ok": False, "errors": [str(exc)]})
                return
            actions = []
            if isinstance(body, dict):
                actions = body.get("actions") or []
            if not actions:
                self._send_json(400, {"ok": False, "errors": ["actions must be a non-empty list"]})
                return
            task = _setup_task()
            task.actions = list(actions)
            started = task.start()
            self._send_json(200, {"ok": True, "started": started, **task.snapshot()})
            return
        if route == "/api/run/start":
            try:
                body = self._read_body()
            except ValueError as exc:
                self._send_json(400, {"ok": False, "errors": [str(exc)]})
                return
            if not isinstance(body, dict):
                self._send_json(400, {"ok": False, "errors": ["body must be a JSON object"]})
                return
            cfg = normalize(body.get("config") or default_config())
            payload = start_run(cfg, self.run_dir)
            self._send_json(200 if payload.get("ok") else 422, payload)
            return
        if route == "/api/run/stop":
            self._send_json(200, stop_run(self.run_dir))
            return
        if route == "/api/report":
            payload = build_monitor_report(self.run_dir)
            self._send_json(200 if payload.get("ok") else 422, payload)
            return
        if route not in ("/api/config", "/api/validate"):
            self._send(404, b"not found", "text/plain; charset=utf-8")
            return
        try:
            body = self._read_body()
        except ValueError as exc:
            self._send_json(400, {"ok": False, "errors": [str(exc)]})
            return
        if not isinstance(body, dict) or "config" not in body:
            self._send_json(400, {"ok": False, "errors": ["body must be {\"config\": {...}}"]})
            return
        raw = body.get("config")
        if not isinstance(raw, dict):
            self._send_json(422, {
                "ok": False,
                "path": str(self.config_path),
                "revision": self._revision(),
                "errors": ["config root must be a JSON object"],
            })
            return
        cfg = normalize(raw)
        errors = validate(cfg)
        if route == "/api/validate":
            self._send_json(200, {"ok": not errors, "errors": errors})
            return
        if errors:
            self._send_json(422, {
                "ok": False,
                "path": str(self.config_path),
                "revision": self._revision(),
                "errors": errors,
            })
            return
        base_revision = body.get("revision")
        current_revision = self._revision()
        if base_revision is not None and base_revision != current_revision:
            self._send_json(409, {
                "ok": False,
                "path": str(self.config_path),
                "revision": current_revision,
                "errors": ["config file changed on disk since it was loaded; reload before saving"],
            })
            return
        try:
            text = dumps_pretty(cfg)
            data = text.encode("utf-8")
            path = self.config_path
            path.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
            try:
                with os.fdopen(fd, "wb") as fh:
                    fh.write(data)
                    fh.flush()
                    os.fsync(fh.fileno())
                os.replace(tmp_name, path)
            except Exception:
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass
                raise
        except (OSError, ValueError) as exc:
            self._send_json(500, {
                "ok": False,
                "path": str(self.config_path),
                "revision": self._revision(),
                "errors": [f"cannot write {self.config_path}: {exc}"],
            })
            return
        self._send_json(200, {
            "ok": True,
            "config": cfg,
            "path": str(self.config_path),
            "revision": self._revision(),
            "bytes": len(data),
            "saved_at": _utc_now(),
            "errors": [],
        })


def check_config(config_path):
    path = Path(config_path)
    try:
        text = path.read_text(encoding="utf-8-sig")
    except OSError as exc:
        print(f"{path}: cannot read: {exc}", file=sys.stderr)
        return 1
    try:
        raw = loads_strict(text)
    except ValueError as exc:
        print(f"{path}: invalid JSON: {exc}", file=sys.stderr)
        return 1
    if not isinstance(raw, dict):
        print(f"{path}: config root must be a JSON object", file=sys.stderr)
        return 1
    cfg = normalize(raw)
    errors = validate(cfg)
    if errors:
        for err in errors:
            print(f"{path}: {err}", file=sys.stderr)
        return 1
    first = cfg["vehicles"][0]
    fdm = first["fdm"]
    print(f"{path}: valid ({len(cfg['vehicles'])} vehicle(s); "
          f"{first['name']}: {fdm['model']}/{fdm['control']})")
    return 0


def serve(config_path, host, port, open_browser):
    monitor_template = TEMPLATE
    try:
        # Reuse the data monitor template so /monitor/ is identical to
        # monitor_gui.py's live dashboard.
        for p in (str(REPO_ROOT), str(REPO_ROOT / "monitor")):
            if p not in sys.path:
                sys.path.insert(0, p)
        from monitor.monitor_gui import TEMPLATE as monitor_template
    except Exception:
        monitor_template = TEMPLATE
    handler = type("BoundConfigHandler", (ConfigHandler,), {
        "config_path": Path(config_path).resolve(),
        "template_path": TEMPLATE.resolve(),
        "control_template_path": CONTROL_TEMPLATE.resolve(),
        "monitor_template_path": (monitor_template.resolve()
                                  if hasattr(monitor_template, "resolve") else monitor_template),
        "run_dir": _default_run_dir(),
    })
    httpd = ThreadingHTTPServer((host, port), handler)
    actual_port = httpd.server_address[1]
    open_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    url = f"http://{open_host}:{actual_port}/"
    print(f"serving KestrelSim control panel at {url}")
    print(f"config editor: {url}editor/ · live monitor: {url}monitor/ · 3D view: {url}view/")
    print(f"editing {Path(config_path).resolve()} (Ctrl+C to stop)")
    print(f"logs dir: {_logs_dir(_default_run_dir())}")
    if open_browser:
        open_target(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nconfig editor stopped")
    finally:
        httpd.server_close()
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "config", nargs="?",
        help="config JSON to edit (default: config/kestrel_sim.json in the repo)",
    )
    parser.add_argument("--host", default="127.0.0.1",
                        help="bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8768,
                        help="HTTP port (default: 8768; 0 picks a free port)")
    parser.add_argument("--no-open", action="store_true",
                        help="do not open a browser window")
    parser.add_argument("--check", action="store_true",
                        help="validate the config file, print result and exit")
    args = parser.parse_args(argv)

    config_path = Path(args.config) if args.config else DEFAULT_CONFIG_PATH
    if args.check:
        return check_config(config_path)
    return serve(config_path, args.host, args.port, open_browser=not args.no_open)


if __name__ == "__main__":
    sys.exit(main())
