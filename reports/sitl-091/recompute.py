"""Offline checks for the Saanich v0.9.1 QGC runs. No connection to a vehicle."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import struct
import sys

import numpy as np
from pymavlink import mavutil
from pymavlink.generator.mavcrc import x25crc
from pyulog import ULog

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "python")]
from fw_metrics import measure
from prepare_px4_118 import REV, require
from x500_metrics import distances, rms
from x500_timing import analyze as dynamics_timing, summary

HOME = dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11)


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def check_origin(lat, lon, alt, reference_msl):
    """Measured positions may differ from the configured reference by the EKF error."""
    north = (lat - HOME["lat_deg"]) * 111200
    east = (lon - HOME["lon_deg"]) * 111320 * math.cos(math.radians(HOME["lat_deg"]))
    offset = math.hypot(north, east)
    require(offset < 2 and abs(alt - reference_msl) < 2, "Unexpected home or takeoff location")
    return dict(lat_deg=float(lat), lon_deg=float(lon), alt_msl_m=float(alt), xy_offset_m=float(offset))


def px4_site(ulog, start, planned):
    home = ulog.get_dataset("home_position").data
    pos = ulog.get_dataset("vehicle_global_position").data
    valid = home["valid_hpos"] & home["valid_alt"] & (home["timestamp"] <= start)
    require(valid.any(), "No PX4 home before arming")
    index = np.flatnonzero(valid)[-1]
    ground = np.flatnonzero(pos["timestamp"] <= start)[-1]
    require(start - int(pos["timestamp"][ground]) < 1_000_000, "No recent PX4 ground fix")

    def fix(topic, i):
        measured = check_origin(*(float(topic[k][i]) for k in ("lat", "lon", "alt")), planned[2])
        return dict(timestamp_us=int(topic["timestamp"][i]), **measured)

    return dict(planned_home=planned, home_before_arm=fix(home, index),
                position_before_arm=fix(pos, ground))


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def consecutive(values):
    require(len(values), "No samples in flight window")
    return values[np.r_[True, values[1:] != values[:-1]]].tolist()


def timing(ns):
    require(len(ns) and np.all(ns >= 0), "Invalid monotonic clock order")
    return dict(**summary(ns), over_24ms=int(np.count_nonzero(ns > 24_000_000)))


def cadence(stamps, tx, rx):
    """Compare wall time for each complete rolling second of simulation time."""
    window_ns = tx[250:] - tx[:-250]
    slow = int(np.argmax(window_ns))
    return dict(
        rtt_us=timing(rx - tx), send_interval_us=timing(np.diff(tx)),
        jitter_us=timing(abs(np.diff(tx) - 4_000_000)),
        slowest_second=dict(start_us=int(stamps[slow]), wall_s=float(window_ns[slow] / 1e9),
                            rtf=float(1e9 / window_ns[slow]),
                            max_rtt_ms=float(np.max((rx - tx)[slow:slow + 250]) / 1e6)),
        one_second_rtf_p01_p50_p99=np.percentile(1e9 / window_ns, [1, 50, 99]).tolist(),
    )


def hil(folder, x500, log, landing=False):
    """Select replies actually used while armed. Match each to the PX4 motor source."""
    require("interval_us=Some(5000)" in log, "No request for 200 Hz truth")
    extra = {}
    if x500:
        sched = np.loadtxt(folder / "scheduler.csv", delimiter=",", dtype=np.int64)
        # X500 consumes the previous tick's reply before stepping the FDM.
        stamps = (sched[sched[:, 1] == 1, 0] - 1) * 4000
        require(len(stamps) > 250 and sched[-1, 1] == 0, "Incomplete synchronized X500 flight")
        with (folder / "rust_hil.csv").open() as stream:
            rows = np.array([(kind == "S", int(t), int(seq), int(ns))
                             for kind, v, t, seq, ns in csv.reader(stream)
                             if v == "0" and stamps[0] <= int(t) <= stamps[-1]])
        sent, received = rows[rows[:, 0] == 1], rows[rows[:, 0] == 0]
        require(np.array_equal(sent[:, 1], stamps) and np.array_equal(received[:, 1], stamps),
                "Missing, repeated or out-of-order HIL frame")
        tx, rx = sent[:, 3], received[:, 3]
        (misses, holds), = re.findall(r"disarmed: Timing .*?misses: (\d+), deadline_holds: (\d+)", log)
        misses, holds = int(misses), int(holds)
        tick = stamps // 4000
        gps_due = (tick - 1) * 30 // 250 != (tick - 2) * 30 // 250
    else:
        rows = np.loadtxt(folder / "wing_hil.csv", delimiter=",", skiprows=1, dtype=np.int64)
        stamps, reply, tx, rx, _, extended = rows[rows[:, 4] == 1].T
        require(len(stamps) > 250 and rows[-1, 4] == int(not landing), "Incomplete rail flight")
        holds = int(extended.sum())
        misses = int((reply != stamps).sum())
        tick = (stamps - 1_000_000) // 4000 + 1
        gps_due = (tick - 1) % 25 == 0
        controls = np.loadtxt(folder / "controls.csv", delimiter=",", skiprows=1,
                              usecols=(1, 2), dtype=np.int64)
        # controls.csv begins after mission verification. On the landing route
        # the HIL clock continues through disarm and the final 4 s of telemetry.
        window_rows = rows[rows[:, 0] >= controls[0, 0]]
        require(stamps[0] <= controls[0, 0] <= stamps[-1] and
                np.array_equal(controls, window_rows[:, :2]) and
                np.all(np.diff(controls[:, 0]) == 4000) and np.all(controls[:, 0] == controls[:, 1]),
                "Control sample mismatch")
        if landing:
            after = rows[rows[:, 0] > stamps[-1]]
            require(len(after) >= 1001 and after[0, 0] == stamps[-1] + 4000 and
                    np.all(after[:, 4] == 0) and np.all(after[:, 3] >= after[:, 2]) and
                    np.all(after[:-1, 3] <= after[1:, 2]) and rx[-1] <= after[0, 2],
                    "Incomplete HIL tail after landing")
            extra["after_disarm"] = dict(first_us=int(after[0, 0]), last_us=int(after[-1, 0]),
                                         matched=len(after), holds=int(after[:, 5].sum()))
    require(not misses and np.all(stamps % 4000 == 0) and np.all(np.diff(stamps) == 4000),
            "Armed clock gap or missing reply")
    early = int(np.sum(rx[:-1] > tx[1:]))
    require(not early and np.all(np.diff(tx) > 0), "Advanced before matching reply")

    def window(a):
        return a[(a[:, 0] >= stamps[0]) & (a[:, 0] <= stamps[-1])]

    def stage(name):
        return window(np.fromfile(folder / f"stage_{name}.bin", dtype="<i8").reshape(-1, 4))

    chain = ["imu_begin", "angular_pub"] + (["rate_start"] if x500 else [])
    chain += ["alloc_start", "motors_pub", "output_begin", "control_source"]
    previous = tx
    for name in chain:
        marks = stage(name)
        require(np.array_equal(marks[:, 0], stamps) and np.all(marks[:, 1] >= previous),
                f"Missing, duplicate or reversed {name} sample")
        previous = marks[:, 1]
    sensor = window(np.loadtxt(folder / "px_sensor.csv", delimiter=",", dtype=np.int64))
    require(np.array_equal(sensor[:, 0], stamps) and np.all(sensor[:, 1] >= tx), "Invalid PX4 receipt")
    px = window(np.loadtxt(folder / "px_tx.csv", delimiter=",", dtype=np.int64))
    require(np.array_equal(px[:, 0], stamps) and np.all(px[:, 4] == px[:, 5]) and
            np.all(px[:, 3] >= px[:, 2]) and np.all(px[:, 2] >= previous) and np.all(rx >= px[:, 2]),
            "Invalid PX4 send")
    if x500:
        require(np.array_equal(px[:, 1], received[:, 2]), "Actuator sequence mismatch")
    truth = stamps[tick * 4 // 5 != (tick - 1) * 4 // 5]
    if x500:
        emitted = window(np.loadtxt(folder / "hil_truth.csv", usecols=(2, 1),
                                    delimiter=",", dtype=np.int64))
        require(np.array_equal(emitted[:, 0], truth) and np.all(emitted[:, 1] * 4000 == truth),
                "Missing or mistimed truth send")
    rates = {}
    for name, expected in [("imu_begin", stamps), ("truth_rx", truth), ("gps_rx", stamps[gps_due])]:
        samples = stage(name)[:, 0]
        require(np.array_equal(samples, expected), f"Incorrect PX4 {name} grid")
        rates[name] = dict(frames=len(samples), hz=250 * len(samples) / len(stamps),
                           gaps_us={int(k): int(v) for k, v in zip(*np.unique(np.diff(samples), return_counts=True))})
    monotonic = int(tx[-1] - tx[0]) * 1e-9
    seconds = int(stamps[-1] - stamps[0]) * 1e-6
    return dict(first_us=int(stamps[0]), last_us=int(stamps[-1]), ordered_stages=chain,
                matched=len(stamps), misses=misses, premature_steps=early, holds=holds,
                px4_received=rates, **cadence(stamps, tx, rx),
                sensor_to_px4_us=timing(sensor[:, 1] - tx), px4_until_send_us=timing(px[:, 2] - sensor[:, 1]),
                send_to_rust_us=timing(rx - px[:, 2]),
                sim_elapsed_s=seconds, monotonic_elapsed_s=monotonic, rtf=seconds / monotonic,
                **extra), (int(tx[0]), int(tx[-1])), int(rx[0])


def box(folder, start, end, mission, ulog):
    """Continuous Orbit replaces the 24 short segments. Use the true circle as reference."""
    seq = mission["seq_current"]
    circle, box_start, rtl = [int(mission["timestamp"][((seq == i) & (mission["timestamp"] >= start))][0])
                             for i in (2, 26, 30)]
    require(start < circle < box_start < rtl < end, "Invalid Box60 phase order")
    orbit = np.loadtxt(folder / "orbit.csv", delimiter=",", skiprows=1)
    angle = np.unwrap(np.arctan2(orbit[:, 2] - 30, orbit[:, 1]))
    turn = float(np.rad2deg(angle[-1] - angle[0]))
    require(circle <= orbit[0, 0] * 1000 < orbit[-1, 0] * 1000 <= box_start and
            np.all(np.diff(orbit[:, 0]) > 0) and 360 <= turn < 365 and abs(orbit[-1, 5] - turn) < 1e-6 and
            "Orbit complete, resumed box" in (folder / "orbit.log").read_text(), "Incomplete Orbit")
    t, n, e, height, ground, armed, throttle, rpm = np.loadtxt(
        folder / "logs/x500_gps.csv", delimiter=",", skiprows=1, usecols=(0, 6, 7, 5, 20, 21, 19, 32)).T
    require(t[0] * 1e6 < start < end <= t[-1] * 1e6 and np.all((np.diff(t) > 0) & (np.diff(t) < .25)),
            "Missing X500 reference samples")
    grid = np.arange(start, end, 20_000)
    xyz = np.column_stack([np.interp(grid * 1e-6, t, axis) for axis in (n, e, height)])
    xyz -= xyz[0]
    xy = xyz[:, :2]
    radial = np.linalg.norm(xy[(grid >= circle) & (grid < box_start)] - [0, 30], axis=1) - 30
    rect = np.array([[0, 0], [120, 0], [120, -80], [0, -80], [0, 0]])
    lateral = distances(xy[(grid >= box_start) & (grid < rtl)], rect)
    altitude = xyz[(grid >= circle) & (grid < rtl), 2] - 60
    require(abs(xyz[-1, 2]) < 1, "X500 did not return to ground level")
    # At the logged CSV sample rate: a first contact and several brief bounces.
    touch = np.flatnonzero((t * 1e6 > rtl) & (ground == 1))[0]
    stable = np.flatnonzero(ground == 0)[-1] + 1
    off = np.flatnonzero((t * 1e6 > rtl) & (armed == 0))[0]
    stopped = np.flatnonzero((t * 1e6 > rtl) & (rpm < 1))[0]
    land = ulog.get_dataset("vehicle_land_detected").data
    landed = int(land["timestamp"][(land["landed"] == 1) & (land["timestamp"] > rtl)][0])
    require(t[touch] <= t[stable] <= landed / 1e6 < end / 1e6 <= t[off] <= t[stopped] and
            np.all(throttle[off:] == 0) and np.all(rpm[stopped:] < 1) and
            np.all(ground[stable:] == 1), "Invalid X500 landing")
    recovery = dict(first_logged_contact_s=float(t[touch]), sustained_contact_s=float(t[stable]),
                    px4_landed_us=landed, disarm_us=end, first_disarmed_csv_s=float(t[off]),
                    mean_rpm_below_one_s=float(t[stopped]),
                    contact_losses=int(np.sum(np.diff(ground[touch:]) < 0)))
    return dict(phase_us=[start, circle, box_start, rtl, end], duration_s=(end - start) / 1e6,
                landing=recovery,
                orbit_measurement_ms=orbit[[0, -1], 0].astype(int).tolist(),
                orbit_deg=turn, radius_rmse_m=rms(radial), box_rmse_m=rms(lateral),
                altitude_rmse_m=rms(altitude), landing_m=float(np.linalg.norm(xy[-1])),
                peak_m=float(xyz[:, 2].max()))


def esc_info(packet, groups):
    """PX4 v1.18 common/mavlink_msg_esc_info.h; absent from some pymavlink versions."""
    buf = bytes(packet.get_msgbuf())
    require(buf[0] == 0xfd and buf[5:10] == bytes([1, 1, 34, 1, 0]) and
            len(buf) == buf[1] + 12 and buf[1] <= 46 and
            x25crc(buf[1:-2] + bytes([251])).crc == int.from_bytes(buf[-2:], "little"),
            "Invalid ESC_INFO header or checksum")
    # Trailing zero fields can be omitted in MAVLink 2. Each packet covers 4 outputs.
    fields = struct.unpack("<Q4IH4H4h4B", buf[10:-2].ljust(46, b"\0"))
    stamp, index, count, online = fields[0], fields[-4], fields[-3], fields[-1]
    require(not any(fields[1:5] + fields[6:10]), "ESC_INFO error count or failure flag")
    group = groups.setdefault(stamp, {})
    require(index not in group, "Duplicate ESC_INFO group member")
    group[index] = (count, online)


def esc_summary(groups, count):
    expected = list(range(0, count, 4))
    require(groups and all(sorted(g) == expected and all(c == count for c, _ in g.values())
                           for g in groups.values()), "Incomplete ESC_INFO stream")
    masks = sorted(set(tuple(g[k][1] for k in expected) for g in groups.values()))
    return dict(groups=len(groups), packets=len(groups) * len(expected), count=count,
                indices=expected, info_bytes=masks, errors=0, failure_flags=0)


def esc_status(ulog, count):
    esc = ulog.get_dataset("esc_status").data
    fd = ulog.get_dataset("failure_detector_status").data
    fields = [k for k in esc if k.endswith((".esc_errorcount", ".failures"))]
    faults = ("motor_failure_mask", "motor_stop_mask", "fd_arm_escs", "fd_motor")
    require(len(fields) >= 2 * count and np.all(esc["esc_count"] == count) and
            np.all(esc["esc_online_flags"] == (1 << count) - 1) and
            not any(esc[k].any() for k in fields) and not any(fd[k].any() for k in faults),
            "ESC or motor failure in ULog")
    return dict(samples=len(esc["timestamp"]), count=count, online_mask=(1 << count) - 1,
                errors=0, failures=0, **{k: int(fd[k].max()) for k in faults})


def telemetry(path, plan):
    """Read the messages QGC recorded in both directions. Times are QGC Unix milliseconds."""
    packets = mavutil.mavlogfile(str(path))
    qgc, px = (255, 190), (1, 1)
    uploads, acks, modes, arms, replies, beats = [], [], [], [], [], []
    homes, positions = [], []
    items = plan["mission"]["items"]
    groups = {}
    invalid = 0
    try:
        while (msg := packets.recv_msg()) is not None:
            name = msg.get_type()
            if name in ("UNKNOWN_290", "ESC_INFO"):
                esc_info(msg, groups)
            if name == "BAD_DATA":
                invalid += 1
                continue
            src = msg.get_srcSystem(), msg.get_srcComponent()
            stamp = round(msg._timestamp * 1000)
            if src == qgc and getattr(msg, "target_system", None) == 1:
                if name == "MISSION_ITEM_INT" and msg.mission_type == 0:
                    uploads.append((stamp, msg))
                if name == "SET_MODE":
                    modes.append([stamp, msg.custom_mode])
                if name == "COMMAND_LONG" and msg.command == 400 and msg.param1 == 1:
                    arms.append([stamp, msg.confirmation, msg.param2])
            if src == px:
                if name == "MISSION_ACK" and msg.target_system == 255 and msg.mission_type == 0:
                    acks.append([stamp, msg.type])
                if name == "COMMAND_ACK" and msg.command == 400:
                    replies.append([stamp, msg.result, msg.target_system, msg.target_component])
                if name == "HEARTBEAT":
                    beats.append([stamp, msg.custom_mode, bool(msg.base_mode & 128)])
                if name == "HOME_POSITION":
                    homes.append((stamp, msg.latitude, msg.longitude, msg.altitude))
                if name == "GLOBAL_POSITION_INT":
                    positions.append((stamp, msg.lat, msg.lon, msg.alt))
    finally:
        packets.close()
    require({m.seq for _, m in uploads} == set(range(len(items))), "Missing QGC mission items")
    for _, m in uploads:
        item = items[m.seq]
        params = item["params"]
        require(m.command == item["command"] and bool(m.autocontinue) == item["autoContinue"],
                f"Unexpected mission command {m.seq}")
        if m.command in (16, 17, 19, 21, 22):
            require(m.frame in (3, 6) and abs(m.x - round(params[4] * 1e7)) <= 2 and
                    abs(m.y - round(params[5] * 1e7)) <= 2 and abs(m.z - params[6]) < 0.05,
                    f"Unexpected mission coordinates or height {m.seq}")
        if m.command == 17:
            require(abs(m.param3 - params[2]) < .05, "Unexpected loiter radius")
        if m.command == 19:
            require([m.param1, m.param2, m.param3, m.param4] == params[:4], "Changed timed loiter")
        if m.command == 21:
            require(m.param1 == m.param2 == 0, "Unexpected landing abort height or precision mode")
        if m.command == 178:
            require(m.param1 == params[0] and m.param2 == params[1], "Unexpected speed command")
    require(len(arms) == 1 and acks and uploads[-1][0] <= acks[-1][0] <= arms[0][0] and acks[-1][1] == 0,
            "Missing QGC arm after mission acceptance")
    first = arms[0][0]
    modes = [entry for entry in modes if entry[0] >= acks[-1][0]]
    require(any(t <= first and mode == 0x04040000 for t, mode in modes), "No QGC AUTO.MISSION")
    require(replies and replies[0][0] >= first and replies[0][1:] == [0, *qgc] and all(a[2] == 0 for a in arms),
            "Missing arm acceptance or unexpected force flag")
    heartbeat = next(b for b in beats if b[0] >= first and b[2])
    require(heartbeat[1] == 0x04040000, "First armed heartbeat outside AUTO.MISSION")
    disarmed = next((b[0] for b in beats if b[0] > heartbeat[0] and not b[2]), None)
    require((disarmed is not None) == (items[-1]["command"] in (20, 21)), "Unexpected disarm heartbeat")

    def last_ground_fix(records):
        fixes = [rec for rec in records if rec[0] <= first]
        require(fixes, "Missing QGC home or telemetry before arming")
        t, lat, lon, alt = fixes[-1]
        return dict(unix_ms=t, **check_origin(lat / 1e7, lon / 1e7, alt / 1e3,
                                              plan["mission"]["plannedHomePosition"][2]))

    ui = [json.loads(line) for line in (path.parent / "ui.jsonl").read_text().splitlines()]
    press, = [action for action in ui if action.get("event") == "long press"]
    release, = [action for action in ui if action.get("event") == "released"]
    pressed = press["when_ns"] // 1_000_000
    require(acks[-1][0] <= pressed <= first and press["mono_ns"] < release["mono_ns"],
            "Mission upload, Start Mission and arming out of order")
    return dict(sha256=digest(path), source=qgc, target=px, item_count=len(items),
                takeoff_param1=uploads[0][1].param1, esc_info=esc_summary(groups, 9 if len(items) < 31 else 4),
                press_unix_ms=pressed, press_mono_ns=press["mono_ns"],
                press_duration_ms=(release["mono_ns"] - press["mono_ns"]) / 1e6,
                press_to_arm_unix_ms=first - pressed, press_to_heartbeat_unix_ms=heartbeat[0] - pressed,
                first_disarmed_heartbeat_ms=disarmed,
                home_before_arm=last_ground_fix(homes), position_before_arm=last_ground_fix(positions),
                commands=[i["command"] for i in items], first_lat_lon_e7=[uploads[0][1].x, uploads[0][1].y],
                uploaded_items=len(uploads), first_item_ms=uploads[0][0], mission_ack_ms_result=acks,
                mode_ms_custom=modes, arm_ms_confirmation_force=arms,
                ack_ms_result_target=replies, first_armed_heartbeat_ms=heartbeat[0],
                arm_to_ack_ms=replies[0][0] - first, arm_to_heartbeat_ms=heartbeat[0] - first,
                nearby_heartbeats_ms_custom_armed=[b for b in beats if first - 2500 <= b[0] <= heartbeat[0]],
                invalid_packets=invalid)


def host_usage(root, wall, sim_s):
    data = np.genfromtxt(root / "host.csv", delimiter=",", names=True)
    t = data["mono_ns"]
    require(t[0] <= wall[0] < wall[-1] <= t[-1], "Host samples do not bracket flight")
    use = (t >= wall[0]) & (t <= wall[-1])
    seconds = (wall[-1] - wall[0]) / 1e9

    def delta(key):
        return float(np.diff(np.interp(wall, t, data[key]))[0])

    result = dict(samples=int(use.sum()), wsl_busy_pct=float(np.mean(data["busy_pct"][use])),
                  available_min_mib=float(data["available"][use].min() / 2**20),
                  load1_mean=float(data["load1"][use].mean()), steal_s=delta("steal_s"),
                  throttled_us=delta("throttled_us"), compiler_samples=int((data["compilers"][use] > 0).sum()))
    for group in ("runtime", "qgc"):
        require(np.min(data[f"{group}_rss"][use]) > 0 and delta(f"{group}_cpu_s") > 0,
                f"Missing {group} CPU or memory samples")
        result[group] = dict(cpu_pct_one_core=100 * delta(f"{group}_cpu_s") / seconds,
                             peak_rss_mib=float(np.max(data[f"{group}_rss"][use]) / 2**20))
    win = np.genfromtxt(root / "windows.csv", delimiter=",", names=True)
    a, b = np.interp(wall, t, data["unix_ns"])
    # CLOCK_REALTIME can jump while WSL's CLOCK_MONOTONIC is continuous.
    # These endpoints are estimates from one-second samples, not timer readings.
    offsets = np.diff((data["unix_ns"] - t)[use]) / 1e9
    result["clock"] = dict(unix_elapsed_s=float((b - a) / 1e9),
                           unix_rtf=float(sim_s * 1e9 / (b - a)),
                           offset_jumps_over_100ms_s=offsets[abs(offsets) > .1].tolist())
    subset = win[(a <= win["unix_ns"]) & (win["unix_ns"] <= b)]
    require(len(subset) >= 2, "Missing Windows host samples")
    idle, kernel, user = [subset[f"{key}_100ns"][-1] - subset[f"{key}_100ns"][0]
                          for key in ("idle", "kernel", "user")]
    result["windows"] = dict(samples=len(subset), busy_pct=float(100 * (1 - idle / (kernel + user))),
                             compiler_samples=int((subset["compilers"] > 0).sum()),
                             available_min_mib=float(subset["available_bytes"].min() / 2**20))
    return result


def commands(ulog):
    cmd = ulog.get_dataset("vehicle_command").data
    ack = ulog.get_dataset("vehicle_command_ack").data

    def select(topic, fields):
        return [[int(topic[key][i]) for key in fields.split()] for i, n in enumerate(topic["command"])
                if n in (176, 300, 400, 34)]

    req = select(cmd, "timestamp command source_system source_component confirmation")
    replies = select(ack, "timestamp command result target_system target_component")
    require(any(c[1:4] == [400, 255, 190] for c in req) and not any(c[1] == 300 for c in req),
            "No QGC arm request in PX4 or script mission start detected")
    require(any(r[1:] == [400, 0, 255, 190] for r in replies), "No QGC arm ACK in PX4")
    messages = [[int(m.timestamp), m.message.strip()] for m in ulog.logged_messages
                if any(s in m.message for s in ("Armed by", "Takeoff detected", "Executing Mission",
                                                "Disarmed by", "Landing detected", "[commander] Reject"))]
    return dict(command_us_id_source_confirmation=req, ack_us_id_result_target=replies, commander=messages)


def readback(terminal, items):
    """Compare the UDP 14540 PX4 download with the plan that QGC uploaded."""
    lines = re.findall(r"PX4 mission readback: MISSION_ITEM_INT \{([^}]+)\}", terminal)
    require(len(lines) == len(items), "Incomplete mission download")
    result = []
    for seq, (line, spec) in enumerate(zip(lines, items)):
        m = {k.strip(): float(v) for k, v in (part.split(":") for part in line.split(","))}
        cmd = spec["command"]
        a, b, c, d, lat, lon, alt = spec["params"]
        require(m["seq"] == seq and m["command"] == cmd and m["frame"] in (3, 6) and
                m["autocontinue"] == 1 and m["mission_type"] == 0 and m["target_system"] == 254 and
                abs(m["x"] - round(lat * 1e7)) <= 2 and abs(m["y"] - round(lon * 1e7)) <= 2 and
                abs(m["z"] - alt) < .05, f"PX4 item {seq} position or command changed")
        # PX4 1.18's NAV_CMD_TAKEOFF stores yaw but ignores the plan's minimum pitch.
        if cmd == 22:
            require(m["param1"] == 0, "Unexpected PX4 takeoff parameter")
        if cmd == 19:
            require([m[f"param{k}"] for k in range(1, 5)] == [a, b, c, d] == [32, 1, 90, 1],
                    "Invalid tangent exit")
        if cmd == 17:
            require(m["param3"] == c == 90, "Invalid orbit radius")
        if cmd == 21:
            require(m["param1"] == m["param2"] == a == b == 0 and alt == -1.05,
                    "Unexpected LAND settings")
        result.append(dict(seq=seq, command=cmd, lat_lon_e7=[int(m["x"]), int(m["y"])],
                           height_m=m["z"], params=[None if math.isnan(m[f"param{k}"]) else m[f"param{k}"]
                                                   for k in range(1, 5)]))
    return result


def flight(root, x500, landing=False):
    launch, run = load(root / "launch.json"), load(root / "run.json")
    exit_status = load(root / "exit.json")
    require(exit_status["returncode"] == 0 and exit_status["hashes_unchanged"],
            "Launcher error or changed Release inputs")
    for p in ("px4-118-lockstep.patch", "releaseks.px4board"):
        require(digest(root / p) == run["sha256"][p], f"Modified {p}")
    require(run["network"] == [[1, "lo"]] and all(run["env"][k] == "1" for k in (
            "KESTREL_TIMING", "KESTREL_STAGES", "KESTREL_SOURCE_STAMP", "KESTREL_HOLD_LOCKSTEP", "KESTREL_BODY_MG")),
            "Missing PX4 source trace")
    folder = root if x500 else root / "flight"
    config = root / ("x500.json" if x500 else "powered.json")
    trajectory = folder / ("logs/x500_gps.csv" if x500 else "flight.csv")
    plan = folder / ("X500-Box60.plan" if x500 else "Kestrel-E.plan")
    n = 31 if x500 else 8 if landing else 3
    require((launch.get("route") == "landing") == landing, "Unexpected route")
    require(launch["profile"] == "release" and not launch["debug_control"] and launch["qgc"] and
            not launch["headless"] and launch["model"] == ("x500" if x500 else "kestrel-e"),
            "Expected a fresh QGC Release flight")
    cfg = load(config)
    require(cfg["home"] == HOME and cfg["dt"] == .004 and cfg["vehicles"][0]["fdm"]["type"] == "jsbsim",
            "Flight origin, clock or dynamics changed")
    mission = load(plan)["mission"]
    if not x500:
        expected = [22, 16, 19, 16, 16, 16, 16, 21] if landing else [22, 16, 17]
        require([s["command"] for s in mission["items"]] == expected, "Wrong fixed-wing route")
    require(digest(plan) == run["plan_sha256"] and len(mission["items"]) == n and
            mission["plannedHomePosition"][:2] == [HOME["lat_deg"], HOME["lon_deg"]] and
            abs(mission["plannedHomePosition"][2] - (19.35 if x500 else 20.16)) < 1e-6, "Plan changed")
    preflight = (folder / "preflight.txt").read_text()
    for check in ["check: OK", "Disarmed", "heartbeat_type_gcs: True", "seq_current: 0", "valid: True", f"seq_total: {n}"]:
        require(check in preflight, f"Missing preflight check: {check}")
    tlog = max([*root.glob("*.mavlink"), *root.glob("*.tlog")], key=lambda p: p.stat().st_size)
    ground = telemetry(tlog, load(plan))
    log, = folder.glob("log/*/*.ulg")
    u = ULog(str(log), ["vehicle_command", "vehicle_command_ack", "vehicle_status", "mission_result",
                        "home_position", "vehicle_global_position", "vehicle_land_detected",
                        "esc_status", "failure_detector_status"])
    p = u.initial_parameters
    require(u.msg_info_dict["ver_hw"] == "PX4_SITL" and u.msg_info_dict["ver_sw"] == REV and
            p["SYS_AUTOSTART"] == (4001 if x500 else 1032) and p["MAV_SYS_ID"] == 1 and
            p["EKF2_MULTI_IMU"] == 0 and p["SENS_IMU_MODE"] == 1, "Unexpected PX4 or airframe")
    status = u.get_dataset("vehicle_status").data
    px4 = commands(u)
    px4["esc_status"] = esc_status(u, 4 if x500 else 9)
    armed = status["arming_state"] == 2
    require(armed.any() and np.all(np.diff(np.flatnonzero(armed)) == 1), "Expected one arming")
    start = int(status["armed_time"][armed][0])
    nav = consecutive(status["nav_state"][armed])
    failsafes = int(status["failsafe"][armed].sum())
    lost = int(status["gcs_connection_lost"][armed].sum())
    require(not failsafes and not lost, "Failsafe or GCS lost")
    m = u.get_dataset("mission_result").data
    active = (m["timestamp"] >= start) & (m["timestamp"] <= status["timestamp"][armed][-1])
    seq = consecutive(m["seq_current"][active])
    require(np.all(m["valid"][active]) and not m["failure"][active].any() and
            np.all(m["seq_total"][active] == n) and len(np.unique(m["mission_id"][active])) == 1,
            "Invalid, replaced or failed mission")
    terminal = (root / "terminal.log").read_text(errors="replace")
    trace, wall, first_rx = hil(folder, x500, (folder / "sim.log").read_text() if x500 else terminal, landing)
    trace["arm_to_first_us"] = trace["first_us"] - start
    # tx is the sensor batch that elicited the first armed actuator reply.
    ground["press_to_first_armed_tx_ms"] = (wall[0] - ground["press_mono_ns"]) / 1e6
    ground["press_to_first_armed_rx_ms"] = (first_rx - ground["press_mono_ns"]) / 1e6
    px = (folder / "px.log").read_text(errors="replace")
    require("Takeoff detected" in px and "Armed by" in px, "Missing PX4 takeoff")
    if x500 or landing:
        finished = active & (m["finished"] == 1) & (m["seq_reached"] == n - 1) & (m["seq_current"] == n - 1)
        finish = (folder / "finish.txt").read_text()
        require(finished.any() and "finished: True" in finish and "failure: False" in finish and
                f'mission_id: {int(m["mission_id"][active][0])}' in finish, "Missing mission completion")
        px4["mission_finished_us"] = int(m["timestamp"][finished][0])
        off = np.flatnonzero(armed)[-1] + 1
        end = int(status["timestamp"][off])
        px4["disarm_us"] = end
        px4["disarm_reason"] = int(status["latest_disarming_reason"][off])
        require("Landing detected" in px and "Disarmed by landing" in px and
                px4["disarm_reason"] == 6 and "Disarmed" in (folder / "final-status.txt").read_text(),
                "Missing automatic disarm")
        trace["last_to_disarm_us"] = end - trace["last_us"]
    if x500:
        require([i for i in seq if i >= 2] == [2, 26, 27, 28, 29, 30] and 21 in nav and 5 in nav,
                f"Missing Orbit, Box or RTL: {seq} {nav}")
        result = box(folder, start, end, m, u)
        dyn = dynamics_timing(folder)
        require(dyn["frames"] == trace["matched"] and all(
                trace["send_interval_us"][key] == value for key, value in dyn["interval"].items()),
                "Dynamics and HIL windows disagree")
        trace["step_backend_us"] = dyn["backend_total"]
        trace["jsbsim_integration_us"] = dyn["fdm_run"]
        phases = result["phase_us"]
        names = ["climb", "orbit", "box", "rtl"]
    else:
        require(f"armed=True mode=AUTO.MISSION seq=0 items={n}" in terminal and seq == list(range(n)),
                "No fixed-wing mission readback and verification")
        px4["readback"] = readback(terminal, mission["items"])
        release = load(folder / "release.json")
        require(release["home"] == HOME and release["planned_laps"] == 1 and ("landing" in release) == landing and
                release["cruise_s"] < release["orbit_s"] < release["end_s"], "Unexpected rail run")
        result = dict(release=release, metrics=measure(folder))
        require(result["metrics"] == load(root / "metrics.json"), "Launcher and offline results disagree")
        with (folder / "controls.csv").open() as fp:
            zero = int(next(csv.DictReader(fp))["sensor_us"])
        trace["control_start_us"] = zero
        phases = [start, zero] + [zero + int(round(release[key] * 1e6)) for key in
                                  ("exit_s", "cruise_s", "orbit_s", "end_s")]
        names = ["verification", "rail", "climb", "cruise", "orbit"]
        if landing:
            recovery = result["metrics"]["landing"]
            require("Mission finished, landed" in px and recovery["disarm_reason"] == 6 and
                    zero + round(recovery["px4_disarm_s"] * 1e6) == end,
                    "Landing record and ULog disagree")
            keys = ("orbit_exit_s", "approach_s", "flare_s", "touchdown_s", "stopped_s", "disarm_s")
            phases[-1:] = [zero + round(recovery[k] * 1e6) for k in keys]
            names.extend(["return", "approach", "flare", "rollout", "stopped"])
            keys = ("MIS_TKO_LAND_REQ", "FW_LND_USETER", "FW_LND_AIRSPD", "FW_LND_FL_TIME", "FW_LND_THRTC_SC",
                    "FW_THR_IDLE", "FW_THR_MIN", "FW_WING_SPAN", "FW_WING_HEIGHT")
            px4["landing_parameters"] = {k: p[k] for k in keys}
    slow = trace["slowest_second"]
    slow["phase_at_start"] = names[int(np.searchsorted(phases[1:], slow["start_us"], side="right"))]
    return dict(run=Path(launch["out"]).name, plan_sha256=digest(plan), trajectory_sha256=digest(trajectory),
                config_sha256=digest(config), ulog_sha256=digest(log), ulog_dropouts=len(u.dropouts),
                site=px4_site(u, start, mission["plannedHomePosition"]),
                pwm_main_functions=[p[f"PWM_MAIN_FUNC{i}"] for i in range(1, 10)],
                airframe=p["SYS_AUTOSTART"], arm_us=start, nav_states=nav, mission_sequence=seq,
                mission_id=int(m["mission_id"][active][0]), failsafe_samples=failsafes,
                gcs_lost_samples=lost, qgc=ground, px4=px4, flight=result, hil=trace,
                host=host_usage(root, wall, trace["sim_elapsed_s"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("x500", type=Path)
    parser.add_argument("wing", type=Path)
    parser.add_argument("--landing", type=Path, help="Eight-item Kestrel-E QGC landing evidence")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    hashes = load(args.x500 / "run.json")["sha256"]
    require(hashes == load(args.wing / "run.json")["sha256"], "Different Release inputs")
    result = dict(home=HOME, px4_revision=REV, sha256=hashes, x500=flight(args.x500, True),
                  kestrel_e=flight(args.wing, False))
    if args.landing:
        current = load(args.landing / "run.json")["sha256"]
        changes = {k: v for k, v in current.items() if hashes.get(k) != v}
        require(current.keys() == hashes.keys() and changes.keys() <= {
            "fw_sitl.py", "sitl.py", "powered.py", "rail.py", "fw_metrics.py"}, "Different Release builds")
        result["kestrel_e_landing"] = dict(flight(args.landing, False, True), changed_sha256=changes)
    text = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.out:
        args.out.write_text(text, encoding="utf-8", newline="\n")
    else:
        print(text, end="")
