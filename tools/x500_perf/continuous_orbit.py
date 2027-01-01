"""Replace only the circular leg of Box60 in a local PX4 SITL session (KestrelSim or Gazebo)."""

import argparse
import json
import math
import re
import sys
from pathlib import Path
import subprocess
import time
from pymavlink import mavutil


def receive(link, types, timeout):
    """Acknowledge only the local autopilot. Other system components may share this link."""
    end = time.monotonic() + timeout
    while (left := end - time.monotonic()) > 0:
        msg = link.recv_match(type=types, blocking=True, timeout=left)
        if msg is None or (msg.get_srcSystem(), msg.get_srcComponent()) == (1, 1):
            return msg


def verify_plan(link, expected):
    """Read back PX4's mission, not the plan file or just its reported length."""
    link.mav.mission_request_list_send(1, 1)
    count = receive(link, "MISSION_COUNT", 3)
    if not count or count.count != len(expected) or getattr(count, "mission_type", 0):
        raise RuntimeError("Expected a 31-item Box60 mission")
    for item in expected:
        _, _, seq, frame, cmd, _, auto, a, b, c, yaw, x, y, z = item
        link.mav.mission_request_int_send(1, 1, seq)
        got = receive(link, "MISSION_ITEM_INT", 1)
        valid = (got and got.seq == seq and got.command == cmd and got.autocontinue == auto
                 and not getattr(got, "mission_type", 0))
        if valid and frame == 6:
            valid = (got.frame in (3, 6) and abs(got.x - x) <= 2 and abs(got.y - y) <= 2
                     and abs(got.z - z) < .05 and abs(got.param1 - a) < .05
                     and abs(got.param2 - b) < .05 and abs(got.param3 - c) < .05
                     and math.isnan(got.param4))
        elif valid and cmd == 178:
            valid = (got.param1 == a and abs(got.param2 - b) < .05 and got.param3 == c)
        if not valid:
            link.mav.mission_ack_send(1, 1, 1)
            raise RuntimeError(f"Box60 readback mismatch at seq {seq}: {got}")
    link.mav.mission_ack_send(1, 1, 0)


def fields(text):
    return dict(re.findall(r"(?m)^\s*(\w+):\s*(\w+)", text))


def guard(ctl, nav, seq, identity=None, *, orbit_epoch=None):
    """Do not override a pilot, failsafe, re-upload, or another flight."""
    status = fields(ctl("listener", "vehicle_status"))
    if orbit_epoch == "":
        # COMMAND_ACK can precede publication of the first Orbit vehicle_status.
        deadline = time.monotonic() + 2
        while (status.get("nav_state") == "3" and status.get("arming_state") == "2"
               and status.get("failsafe") == "False" and status.get("gcs_connection_lost") == "False"
               and time.monotonic() < deadline):
            time.sleep(.05)
            status = fields(ctl("listener", "vehicle_status"))
    mission = fields(ctl("listener", "mission_result"))
    key = (status.get("armed_time"), mission.get("mission_id"))
    allowed = seq if isinstance(seq, tuple) else (seq,)
    if (status.get("arming_state") != "2" or status.get("nav_state") != str(nav)
            or status.get("failsafe") != "False" or status.get("gcs_connection_lost") != "False"
            or mission.get("valid") != "True" or mission.get("failure") != "False"
            or mission.get("seq_total") != "31"
            or mission.get("seq_current") not in tuple(map(str, allowed))
            or not all(key) or "0" in key or (identity is not None and key != identity)):
        raise RuntimeError(f"Box60 interrupted or unexpected mission (expected nav={nav}, seq={seq})")
    if orbit_epoch is not None:
        stamp = status.get("nav_state_timestamp")
        if not stamp or stamp == "0" or (orbit_epoch and stamp != orbit_epoch):
            raise RuntimeError("Orbit interrupted: mode transition or missing nav_state_timestamp")
        return stamp
    return key


def fly_circle(ctl, lat=47.3979711, lon=8.5461637, evidence_path=None, *, verify=False):
    link = mavutil.mavlink_connection(
        "udpin:127.0.0.1:14540", source_system=253, source_component=191
    )
    path = Path(evidence_path or "orbit-evidence.json")
    evidence = dict(source=[253, 191], target=[1, 1], site=dict(lat_deg=lat, lon_deg=lon), events=[])
    try:
        _fly(ctl, lat, lon, verify, link, evidence, path.parent)
        return evidence
    except Exception as exc:
        evidence["error"] = str(exc)
        raise
    finally:
        link.close()
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
        tmp.replace(path)


def _fly(ctl, lat, lon, verify, link, evidence, folder):
    mav = mavutil.mavlink
    home = receive(link, "HOME_POSITION", 15)
    if (
        not home
        or abs(home.latitude - round(lat * 1e7)) > 200
        or abs(home.longitude - round(lon * 1e7)) > 200
    ):
        raise RuntimeError("Expected local Box60 simulator")

    evidence["home_e7"] = [int(home.latitude), int(home.longitude), int(home.altitude)]
    if verify:
        from px4_box60 import route
        identity = guard(ctl, 3, 0)
        verify_plan(link, list(route(lat, lon)))
        evidence["verified_mission_id"] = int(identity[1])

    def send(command, *params):
        link.mav.command_long_send(1, 1, command, 0, *params)

    def check_ack(command):
        end = time.monotonic() + 8
        while time.monotonic() < end:
            ack = receive(link, "COMMAND_ACK", 1)
            if ack and ack.command == command:
                evidence["events"].append(
                    dict(
                        event="command_ack",
                        command=int(command),
                        result=int(ack.result),
                        mono_ns=time.monotonic_ns(),
                    )
                )
                if ack.result != mav.MAV_RESULT_ACCEPTED:
                    raise RuntimeError(str(ack))
                return
        raise TimeoutError(command)

    end = time.monotonic() + 240
    reached = False
    while time.monotonic() < end:
        msg = receive(link, "MISSION_CURRENT", 1)
        if msg and msg.seq == 2:
            reached = True
            evidence["events"].append(dict(event="orbit_trigger_seq", seq=2, mono_ns=time.monotonic_ns()))
            break
    if not reached:
        raise TimeoutError("orbit entry")
    if verify:
        guard(ctl, 3, 2, identity)
    center_e = 30.0
    center_lon = lon + math.degrees(center_e / (6378137 * math.cos(math.radians(lat))))
    # Clockwise, body forward tangent, 60 m above the accepted home.
    orbit_alt_m = home.altitude / 1000 + 60.0
    evidence["events"].append(
        dict(
            event="do_orbit_send",
            radius_m=30.0,
            velocity_mps=3.85,
            center_lat_e7=round(lat * 1e7),
            center_lon_e7=round(center_lon * 1e7),
            alt_msl_m=orbit_alt_m,
            mono_ns=time.monotonic_ns(),
        )
    )
    link.mav.command_int_send(
        1,
        1,
        mav.MAV_FRAME_GLOBAL,
        mav.MAV_CMD_DO_ORBIT,
        0,
        0,
        30.0,
        3.85,
        mav.ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE,
        0.0,
        round(lat * 1e7),
        round(center_lon * 1e7),
        orbit_alt_m,
    )
    check_ack(mav.MAV_CMD_DO_ORBIT)
    print("Continuous Orbit accepted", flush=True)
    if verify:
        # A pilot can leave and re-enter Orbit between two listener samples.
        epoch = guard(ctl, 21, 2, identity, orbit_epoch="")
        evidence["orbit_epoch_us"] = int(epoch)
        next_check = time.monotonic() + .5

    def position():
        sample = receive(link, "LOCAL_POSITION_NED", 1)
        if sample:
            return sample
        return None

    # Request quicker progress notices on the local helper link only. Some
    # PX4 builds publish this on change or ignore the requested frequency.
    send(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_MISSION_CURRENT,
         50000, 0, 0, 0, 0, 0)
    send(
        mav.MAV_CMD_SET_MESSAGE_INTERVAL,
        mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
        100000,
        0,
        0,
        0,
        0,
        0,
    )
    end = time.monotonic() + 360
    previous = None
    total = 0.0
    begin = None
    with (folder / "orbit.csv").open("w") as output:
        print("boot_ms,north_m,east_m,down_m,radius_m,progress_deg", file=output)
        while time.monotonic() < end:
            p = position()
            if verify and time.monotonic() >= next_check:
                guard(ctl, 21, 2, identity, orbit_epoch=epoch)
                next_check = time.monotonic() + .5
            if p is None:
                continue
            e = p.y - center_e
            r = math.hypot(p.x, e)
            a = math.atan2(e, p.x)
            if begin is None:
                if abs(r - 30) > 1.0 or math.hypot(p.vx, p.vy) < 2:
                    continue
                begin = p.time_boot_ms
                evidence["events"].append(
                    dict(event="orbit_start", boot_ms=int(begin), radius_m=r, mono_ns=time.monotonic_ns())
                )
            elif previous is not None:
                total += math.remainder(a - previous, math.tau)
            previous = a
            print(
                p.time_boot_ms,
                p.x,
                p.y,
                p.z,
                r,
                math.degrees(total),
                sep=",",
                file=output,
                flush=True,
            )
            if total >= math.tau:
                evidence["events"].append(
                    dict(
                        event="orbit_complete",
                        boot_ms=int(p.time_boot_ms),
                        progress_deg=math.degrees(total),
                        mono_ns=time.monotonic_ns(),
                    )
                )
                break
        else:
            raise TimeoutError("single orbit did not complete")
    if verify:
        guard(ctl, 21, 2, identity, orbit_epoch=epoch)
    link.mav.mission_set_current_send(1, 1, 26)
    end = time.monotonic() + 8
    while time.monotonic() < end:
        # Local uORB usually confirms the new index before the next 1 Hz MAVLink update.
        current = receive(link, "MISSION_CURRENT", .04)
        if ((current and current.seq == 26)
                or fields(ctl("listener", "mission")).get("current_seq") == "26"):
            evidence["events"].append(dict(event="mission_resume_seq", seq=26, mono_ns=time.monotonic_ns()))
            break
    else:
        raise TimeoutError("PX4 did not accept resume at the first box waypoint")
    if verify:
        # Navigator may not publish mission_result 26 until after AUTO.MISSION resumes.
        guard(ctl, 21, (2, 26), identity, orbit_epoch=epoch)
    ctl("commander", "mode", "auto:mission")
    evidence["events"].append(dict(event="mode_auto_mission", mono_ns=time.monotonic_ns()))
    print("Orbit complete, resumed box", flush=True)
    return evidence


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lat", type=float, default=48.55614)
    parser.add_argument("--lon", type=float, default=-123.38194)
    parser.add_argument("--verify-box60", action="store_true")
    parser.add_argument("--home-from", type=Path, help="Read home.lat_deg/lon_deg from a project JSON")
    parser.add_argument("--run-dir", type=Path, default=Path("."), help="PX4 SITL working directory")
    args = parser.parse_args()
    lat, lon = args.lat, args.lon
    if args.home_from:
        home = json.loads(args.home_from.read_text(encoding="utf-8-sig"))["home"]
        lat, lon = float(home["lat_deg"]), float(home["lon_deg"])
    run_dir = args.run_dir.resolve()

    def _ctl(command, *params):
        return subprocess.check_output(["px4-" + command, *params], cwd=run_dir, text=True, timeout=8)

    import os
    os.chdir(run_dir)
    fly_circle(_ctl, lat, lon, verify=args.verify_box60)
