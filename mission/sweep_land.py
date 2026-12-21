#!/usr/bin/env python3
"""KestrelSim demo mission: takeoff -> loiter circle -> lawnmower sweep -> return/land.

Uploads a MAVLink mission to KestrelSim's built-in Direct-mode autopilot and
starts it with MAV_CMD_MISSION_START. The simulator must be configured with
``"input_mode": "direct"`` (and no ``hil_tcp`` block) for the vehicle whose
MAVLink UDP endpoint is given by ``--udp`` (default 127.0.0.1:14560).

Mission layout (local NED metres, home = origin):
  0            DO_CHANGE_SPEED  cruise speed for the sweep
  1            NAV_TAKEOFF      climb to ALT at home
  2..9         NAV_WAYPOINT     20 m radius loiter circle around home
  10..19       NAV_WAYPOINT     boustrophedon sweep, N in [20, 80],
                                E in [-30, 30], 5 lanes spaced 15 m
  20           NAV_RETURN_TO_LAUNCH  fly home at ALT, then land and disarm

The script sends GCS heartbeats for the whole flight, relays STATUSTEXT and
prints a once-per-second position/mode line. It exits 0 once the vehicle has
landed and disarmed, or non-zero on timeout/upload failure.

Note: the same flight is also available as a *built-in* demo — set
``"demo_mission": "sweep"`` on the vehicle in ``config/kestrel_sim.json`` and
the simulator arms and flies the identical takeoff/circle/sweep/RTL route at
launch without this script or a ground station.

Usage:
    python mission/sweep_land.py [--udp 127.0.0.1:14560] [--alt 20] [--speed 5]
"""
from __future__ import annotations

import argparse
import math
import sys
import time

try:
    from pymavlink import mavutil
except ImportError as exc:  # pragma: no cover - depends on local Python env
    sys.stderr.write(
        "pymavlink is required (pip install pymavlink): %s\n" % exc
    )
    raise SystemExit(2)

HOST = "127.0.0.1"
PORT = 14560
TARGET_SYSID = 1
TARGET_COMPID = 1
GCS_SYSID = 255
GCS_COMPID = 190

ALT = 20.0
RADIUS = 20.0
CIRCLE_POINTS = 8

SWEEP_N0, SWEEP_N1 = 20.0, 80.0
SWEEP_E0, SWEEP_E1 = -30.0, 30.0
LANES = 5
SWEEP_SPEED = 5.0
WP_ACCEPT_M = 3.0

MODE_NAMES = {
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    9: "LAND",
    13: "TAKEOFF",
}

MAV_CMD_NAV_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
MAV_CMD_NAV_WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
MAV_CMD_NAV_RETURN_TO_LAUNCH = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
MAV_CMD_DO_CHANGE_SPEED = mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED
MAV_CMD_MISSION_START = mavutil.mavlink.MAV_CMD_MISSION_START
FRAME_MISSION = mavutil.mavlink.MAV_FRAME_MISSION
FRAME_LOCAL_NED = mavutil.mavlink.MAV_FRAME_LOCAL_NED
MISSION_ACCEPTED = mavutil.mavlink.MAV_MISSION_ACCEPTED


def build_mission(alt: float, speed: float) -> list[dict]:
    """Return mission items as dicts ready to be sent as MISSION_ITEM_INT."""
    items: list[dict] = []

    def add(command, frame, x=0, y=0, z=0.0, p1=0.0, p2=0.0, p3=0.0, p4=0.0):
        items.append(
            {
                "frame": frame,
                "command": command,
                "x": int(round(x * 1.0e4)),
                "y": int(round(y * 1.0e4)),
                "z": float(z),
                "param1": float(p1),
                "param2": float(p2),
                "param3": float(p3),
                "param4": float(p4),
            }
        )

    # Cruise speed for the mission (param2 < 0 leaves throttle untouched).
    add(MAV_CMD_DO_CHANGE_SPEED, FRAME_MISSION, p1=speed, p2=-1.0, p3=-1.0)

    # Vertical takeoff at home to ALT metres above home.
    add(MAV_CMD_NAV_TAKEOFF, FRAME_LOCAL_NED, 0.0, 0.0, -alt)
    items[-1]["param7"] = alt  # unused by KestrelSim, kept for GCS tools

    # Clockwise loiter circle around home, matching the gazebo-rs demo.
    for i in range(CIRCLE_POINTS):
        ang = 2.0 * math.pi * i / CIRCLE_POINTS
        n = RADIUS * math.cos(ang)
        e = RADIUS * math.sin(ang)
        add(MAV_CMD_NAV_WAYPOINT, FRAME_LOCAL_NED, n, e, -alt, p2=WP_ACCEPT_M)

    # Boustrophedon (lawnmower) sweep over the rectangle north of home.
    lanes = LANES
    for lane in range(lanes):
        e = SWEEP_E0 + (SWEEP_E1 - SWEEP_E0) * lane / max(1, lanes - 1)
        if lane % 2 == 0:
            n_start, n_end = SWEEP_N0, SWEEP_N1
        else:
            n_start, n_end = SWEEP_N1, SWEEP_N0
        add(MAV_CMD_NAV_WAYPOINT, FRAME_LOCAL_NED, n_start, e, -alt, p2=WP_ACCEPT_M)
        add(MAV_CMD_NAV_WAYPOINT, FRAME_LOCAL_NED, n_end, e, -alt, p2=WP_ACCEPT_M)

    # Fly home and land automatically (RTL descends and disarms on the pad).
    add(MAV_CMD_NAV_RETURN_TO_LAUNCH, FRAME_LOCAL_NED, 0.0, 0.0, -alt)
    return items


def recv_msg(master, timeout: float):
    """Receive one message, tolerating Windows ICMP port-unreachable resets."""
    try:
        return master.recv_match(blocking=True, timeout=timeout)
    except (ConnectionResetError, OSError):
        time.sleep(min(timeout, 0.05))
        return None


def send_heartbeat(master) -> None:
    master.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        mavutil.mavlink.MAV_STATE_ACTIVE,
    )


def is_vehicle_heartbeat(msg, sysid: int, compid: int) -> bool:
    if msg is None or msg.get_type() != "HEARTBEAT":
        return False
    if msg.get_srcSystem() != sysid or msg.get_srcComponent() != compid:
        return False
    return msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID


def upload_mission(master, items: list[dict], state: dict, deadline: float) -> None:
    """Handshake MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT / ACK."""
    master.mav.send(
        mavutil.mavlink.MAVLink_mission_count_message(
            TARGET_SYSID, TARGET_COMPID, len(items)
        )
    )
    state["upload_started"] = True
    last_count = time.monotonic()

    while time.monotonic() < deadline:
        send_heartbeat(master)
        msg = recv_msg(master, 0.2)
        if msg is not None:
            mtype = msg.get_type()
            if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                seq = int(msg.seq)
                if 0 <= seq < len(items):
                    it = items[seq]
                    master.mav.send(
                        mavutil.mavlink.MAVLink_mission_item_int_message(
                            TARGET_SYSID,
                            TARGET_COMPID,
                            seq,
                            it["frame"],
                            it["command"],
                            0 if seq != 0 else 1,
                            1,
                            it["param1"],
                            it["param2"],
                            it["param3"],
                            it["param4"],
                            it["x"],
                            it["y"],
                            it["z"],
                        )
                    )
                    print(f"mission: sent item {seq + 1}/{len(items)}", flush=True)
                else:
                    print(f"mission: simulator requested invalid seq {seq}", flush=True)
                last_count = time.monotonic()
            elif mtype == "MISSION_ACK":
                if msg.type == MISSION_ACCEPTED:
                    print(f"mission: uploaded {len(items)} items", flush=True)
                    return
                raise RuntimeError(f"mission upload rejected: ACK type {msg.type}")
        if time.monotonic() - last_count > 1.5:
            # Retry the count announcement in case the datagram was lost.
            master.mav.send(
                mavutil.mavlink.MAVLink_mission_count_message(
                    TARGET_SYSID, TARGET_COMPID, len(items)
                )
            )
            last_count = time.monotonic()
    raise TimeoutError("timed out uploading mission")


def start_mission(master, state: dict) -> None:
    for _ in range(5):
        master.mav.send(
            mavutil.mavlink.MAVLink_command_long_message(
                TARGET_SYSID,
                TARGET_COMPID,
                MAV_CMD_MISSION_START,
                0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
        )
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            send_heartbeat(master)
            msg = recv_msg(master, 0.1)
            if msg is None:
                continue
            if msg.get_type() == "HEARTBEAT" and is_vehicle_heartbeat(
                msg, TARGET_SYSID, TARGET_COMPID
            ):
                state["armed"] = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
                state["mode"] = MODE_NAMES.get(msg.custom_mode, f"MODE{msg.custom_mode}")
                if state["armed"]:
                    print("mission: started", flush=True)
                    return
            elif msg.get_type() == "COMMAND_ACK":
                if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    raise RuntimeError(f"MISSION_START denied (result {msg.result})")
    raise TimeoutError("simulator did not arm after MISSION_START")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--udp", default=f"{HOST}:{PORT}", help="simulator MAVLink UDP endpoint")
    parser.add_argument("--alt", type=float, default=ALT, help="mission altitude AGL, metres")
    parser.add_argument("--speed", type=float, default=SWEEP_SPEED, help="cruise speed, m/s")
    parser.add_argument("--timeout", type=float, default=300.0, help="overall flight timeout, seconds")
    args = parser.parse_args()

    host, _, port_s = args.udp.rpartition(":")
    if not host:
        raise SystemExit(f"invalid --udp '{args.udp}', expected HOST:PORT")

    items = build_mission(args.alt, args.speed)
    # Use an ephemeral local UDP port (pymavlink's Windows `udpout` binds the
    # destination port, which collides with the simulator's own bind) and
    # register the simulator endpoint as a write target.
    master = mavutil.mavlink_connection(
        "udpin:0.0.0.0:0",
        source_system=GCS_SYSID,
        source_component=GCS_COMPID,
    )
    dest = (host, int(port_s))
    master.clients.add(dest)
    master.clients_last_alive[dest] = time.time()
    state = {"armed": False, "mode": "?", "seq": None}
    pos = {"x": 0.0, "y": 0.0, "z": 0.0}

    # 1. Announce ourselves and wait for the simulator's vehicle heartbeat.
    print(f"sweep_land: connecting to {host}:{int(port_s)}", flush=True)
    t0 = time.monotonic()
    connected = False
    while time.monotonic() - t0 < 15.0:
        send_heartbeat(master)
        msg = recv_msg(master, 0.2)
        if is_vehicle_heartbeat(msg, TARGET_SYSID, TARGET_COMPID):
            connected = True
            state["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            state["mode"] = MODE_NAMES.get(msg.custom_mode, f"MODE{msg.custom_mode}")
            break
    if not connected:
        print(
            "sweep_land: no KestrelSim heartbeat (is it running with "
            "input_mode = \"direct\"?)",
            file=sys.stderr,
        )
        return 1
    print(f"sweep_land: connected to sysid {TARGET_SYSID} compid {TARGET_COMPID}", flush=True)

    # 2. Upload mission and start it.
    deadline = time.monotonic() + 30.0
    try:
        upload_mission(master, items, state, deadline)
        start_mission(master, state)
    except Exception as exc:
        print(f"sweep_land: {exc}", file=sys.stderr)
        return 1

    # 3. Follow the flight until the autopilot lands and disarms.
    flight_start = time.monotonic()
    deadline = flight_start + args.timeout
    last_print = 0.0
    last_hb = 0.0
    was_airborne = False
    was_armed = state["armed"]
    saw_rtl = False
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now - last_hb > 0.5:
            send_heartbeat(master)
            last_hb = now
        msg = recv_msg(master, 0.1)
        if msg is None:
            continue
        mtype = msg.get_type()
        if mtype == "LOCAL_POSITION_NED":
            pos["x"], pos["y"], pos["z"] = float(msg.x), float(msg.y), float(msg.z)
        elif mtype == "HEARTBEAT" and msg.get_srcSystem() == TARGET_SYSID:
            state["armed"] = bool(
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
            state["mode"] = MODE_NAMES.get(msg.custom_mode, f"MODE{msg.custom_mode}")
            was_armed = state["armed"]
        elif mtype == "MISSION_CURRENT":
            state["seq"] = int(msg.seq)
        elif mtype == "STATUSTEXT":
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", "replace")
            print(f"sim: {text}", flush=True)

        alt_now = -pos["z"]
        if alt_now > 2.0:
            was_airborne = True
        if state["mode"] == "RTL":
            saw_rtl = True
        if now - last_print >= 1.0:
            last_print = now
            seq = "?" if state["seq"] is None else str(state["seq"])
            print(
                f"t={now - flight_start:6.1f}s mode={state['mode']:<7} "
                f"armed={int(state['armed'])} seq={seq:>2} "
                f"N={pos['x']:6.1f} E={pos['y']:6.1f} alt={alt_now:5.1f}m",
                flush=True,
            )
        if was_airborne and not state["armed"] and alt_now < 1.5 and now - flight_start > 1.0:
            print(
                f"sweep_land: landed and disarmed after {now - flight_start:.1f}s "
                f"(RTL seen: {saw_rtl})",
                flush=True,
            )
            return 0

    print("sweep_land: flight timed out", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
