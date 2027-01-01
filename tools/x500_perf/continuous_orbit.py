"""Replace only the circular leg of Box60 in a local PX4 SITL session (KestrelSim or Gazebo)."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import time
from pymavlink import mavutil


def fly_circle(ctl, lat=47.3979711, lon=8.5461637, evidence_path=None):
    mav = mavutil.mavlink
    link = mavutil.mavlink_connection(
        "udpin:127.0.0.1:14540", source_system=253, source_component=191
    )
    link.mav.heartbeat_send(6, 8, 0, 0, 4)
    home = link.recv_match(type="HOME_POSITION", blocking=True, timeout=15)
    if (
        not home
        or abs(home.latitude - round(lat * 1e7)) > 200
        or abs(home.longitude - round(lon * 1e7)) > 200
    ):
        raise RuntimeError("Expected local Box60 simulator")

    evidence = dict(
        source=[253, 191],
        target=[1, 1],
        site=dict(lat_deg=lat, lon_deg=lon),
        home_e7=[int(home.latitude), int(home.longitude), int(home.altitude)],
        events=[],
    )

    def send(command, *params):
        link.mav.command_long_send(1, 1, command, 0, *params)

    def check_ack(command):
        end = time.monotonic() + 8
        while time.monotonic() < end:
            ack = link.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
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
        msg = link.recv_match(type="MISSION_CURRENT", blocking=True, timeout=1)
        if msg and msg.seq == 2:
            reached = True
            evidence["events"].append(dict(event="orbit_trigger_seq", seq=2, mono_ns=time.monotonic_ns()))
            break
    if not reached:
        raise TimeoutError("orbit entry")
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

    def position():
        sample = link.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=1)
        if sample:
            return sample
        return None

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
    with Path("orbit.csv").open("w") as output:
        print("boot_ms,north_m,east_m,down_m,radius_m,progress_deg", file=output)
        while time.monotonic() < end:
            p = position()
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
    link.mav.mission_set_current_send(1, 1, 26)
    end = time.monotonic() + 8
    while time.monotonic() < end:
        current = link.recv_match(type="MISSION_CURRENT", blocking=True, timeout=1)
        if current and current.seq == 26:
            evidence["events"].append(dict(event="mission_resume_seq", seq=26, mono_ns=time.monotonic_ns()))
            break
    else:
        raise TimeoutError("PX4 did not accept resume at the first box waypoint")
    ctl("commander", "mode", "auto:mission")
    evidence["events"].append(dict(event="mode_auto_mission", mono_ns=time.monotonic_ns()))
    out_path = Path(evidence_path) if evidence_path else Path("orbit-evidence.json")
    out_path.write_text(json.dumps(evidence, indent=2) + chr(10), encoding="utf-8")
    print("Orbit complete, resumed box", flush=True)
    return evidence


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lat", type=float, default=47.3979711)
    parser.add_argument("--lon", type=float, default=8.5461637)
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
    fly_circle(_ctl, lat, lon)
