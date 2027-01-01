"""Kestrel-E / PX4 v1.18 SITL-only local HIL experiment."""

import ctypes
import random
import math, socket, os, time, json, subprocess, argparse
import sys
from threading import Event, Thread
from pathlib import Path
from pymavlink.dialects.v20 import common as M
from powered import Pilot
from rail import simulate, ROOT
from sitl_runtime import prepare_px4, terminate


# Saanich's level 250 x 60 m recovery strip is east 0..250, south 50..110.
# PX4 1.18 implements timed loiter with tangent exit, not NAV_LOITER_TURNS.
LAND_N, LAND_E = -80, 185
LOITER_SECONDS = 32


def decode(u):
    values = [u[4], (u[6] - u[5]) / 2, u[7], u[2]]
    if not all(math.isfinite(x) and abs(x) <= 1.0001 for x in values) or values[0] < 0:
        raise ValueError("Invalid actuator outputs")
    return values


def mission(route):
    if route == "landing":
        return [
            (22, 0, 330, 0), (16, 0, 580, 0), (19, -90, 600, 90),
            (16, -250, 950, 0), (16, -250, 1160, 0), (16, LAND_N, 1160, 0),
            (16, LAND_N, 935, 0), (21, LAND_N, LAND_E, 0),
        ]
    east = 1800 if route == "east" else 600
    if route == "north":
        return [(22, 0, 330, 0), (16, 1780, 510, 0), (17, 1800, 600, 90)]
    return [(22, 0, 330, 0), (16, 0, east - 20, 0), (17, -90, east, 90)]


def coords(home, n, e):
    lat = home["lat_deg"]
    return round((lat + n / 111200) * 1e7), round(
        (home["lon_deg"] + e / (111320 * math.cos(math.radians(lat)))) * 1e7
    )


def parameters(command, radius, target, pad):
    """Shared plan, upload and readback values. Home is the locked CG."""
    if command == 19:
        return [LOITER_SECONDS, 1, radius, 1], target - pad
    if command == 21:
        return [0, 0, 0, None], -pad
    return [10 if command == 22 else 0, 0, radius, None], target - pad


def qgc_plan(cfg, route="landing"):
    home = cfg["home"]
    pad = cfg["rail"]["cg_height_m"]
    items = []
    for index, (command, north, east, radius) in enumerate(mission(route), 1):
        lat, lon = coords(home, north, east)
        params, altitude = parameters(command, radius, cfg["powered"]["altitude_m"], pad)
        items.append(dict(
            type="SimpleItem", autoContinue=True, command=command, doJumpId=index,
            frame=6, params=[*params, lat / 1e7, lon / 1e7, altitude],
            Altitude=altitude, AltitudeMode=1, AMSLAltAboveTerrain=None,
        ))
    return dict(
        fileType="Plan", groundStation="QGroundControl", version=1,
        mission=dict(
            version=2, firmwareType=12, vehicleType=1,
            cruiseSpeed=19, hoverSpeed=5, globalPlanAltitudeMode=1, items=items,
            plannedHomePosition=[home["lat_deg"], home["lon_deg"], home["alt_msl"] + pad],
        ),
        geoFence=dict(version=2, circles=[], polygons=[]),
        rallyPoints=dict(version=2, points=[]),
    )


class Link:
    def __init__(self, cfg, out, build, pace, route="landing", qgc=False, stop=None):
        self.route = route
        self.qgc = qgc
        self.stop = stop
        if not math.isfinite(pace) or pace <= 0:
            raise ValueError("Invalid pace")
        self.pad = cfg["rail"]["cg_height_m"]
        self.elevation = cfg["rail"]["elevation_deg"]
        self.target = cfg["powered"]["altitude_m"]
        self.home = cfg["home"]
        self.k = 0
        self.control = (out / "controls.csv").open("w")
        print(
            "time_s,sensor_us,reply_us,seq,throttle,aileron,elevator,rudder",
            file=self.control,
        )
        self.noise = random.Random(84)
        self.pace = pace
        self.g = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.g.bind(("127.0.0.1", 14540))
        self.g.setblocking(False)
        self.gs = M.MAVLink(self, srcSystem=254, srcComponent=190)
        self.ack = False
        self.mode = self.submode = 0
        self.checked = 0
        self.request_tick = -250
        self.seq = -1
        self.prev = [0, 0, 0]
        self.armed = False
        self.launched = False
        target = Path(os.getenv("CARGO_TARGET_DIR", ROOT / "target"))
        lib = os.getenv("KESTREL_WING_HIL", target / "release/libkestrel_wing_hil.so")
        self.native = ctypes.CDLL(str(lib))
        self.native.ks_close.restype = None
        self.native.ks_exchange.argtypes = [
            ctypes.POINTER(ctypes.c_double), ctypes.c_double, ctypes.POINTER(ctypes.c_double)
        ]
        self.output = (ctypes.c_double * 18)()
        params = dict(
            FW_TKO_AIRSPD=18,
            SIM_BAT_DRAIN=1200,
            MIS_TKO_LAND_REQ=1,
            EKF2_MULTI_IMU=0,
            SENS_IMU_MODE=1,
            SIM_GZ_EN=0,
            FW_AIRSPD_TRIM=19,
            FW_AIRSPD_MIN=14,
            FW_AIRSPD_MAX=28,
            FW_AIRSPD_STALL=12,
            FW_THR_TRIM=0.20,
            FW_THR_MAX=0.62,
            FW_T_CLMB_MAX=4,
            FW_T_SINK_MIN=1.7,
            FW_PSP_OFF=2.4,
            TRIM_PITCH=0.06,
            FW_PR_P=0.32,
            FW_PR_FF=0.17,
            FW_PR_I=0.15,
            FW_RR_P=0.09,
            FW_RR_FF=0.14,
            FW_RR_I=0.06,
            FW_YR_P=0.12,
            FW_YR_FF=0.08,
            FW_YR_I=0.05,
            NPFG_PERIOD=10,
            NAV_ACC_RAD=15,
            FW_TKO_PITCH_MIN=10,
        )
        if route == "landing":
            # No rangefinder in this rig. Use the known flat field elevation
            # and an electric motor with no combustion-engine idle thrust.
            params.update(MIS_TKO_LAND_REQ=3, FW_LND_USETER=0, FW_THR_IDLE=0, FW_THR_MIN=0,
                          FW_LND_AIRSPD=15.5, FW_LND_FL_TIME=1.5, FW_LND_THRTC_SC=0.5,
                          FW_WING_SPAN=cfg["powered"]["span_m"], FW_WING_HEIGHT=0.14)
        env = dict(
            os.environ,
            PATH=str(build / "bin") + ":" + os.environ["PATH"],
            PX4_SYS_AUTOSTART="1032",
            PX4_SIMULATOR="mavlink",
            **{"PX4_PARAM_" + k: str(v) for k, v in params.items()}
        )
        etc = prepare_px4(build, out, env)
        if self.native.ks_open():
            raise RuntimeError("Cannot bind Rust HIL endpoint")
        self.proc = None
        try:
            with (out / "px.log").open("w") as log:
                self.proc = subprocess.Popen(
                    [build / "bin/px4", "-d", etc], env=env, cwd=out,
                    stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                )
            if "KESTREL_SITL_DIAGNOSTICS" in env:
                (out / "px4.pid").write_text(str(self.proc.pid))  # Display only.
            self.start = time.monotonic()
            # A debugger may stop at a boundary for arbitrarily long. In
            # that mode, count the 240 s mission budget on the HIL clock.
            debug = "KESTREL_DEBUG_DIR" in env
            while ((self.k < 240 * 250 if debug else time.monotonic() < self.start + 240)
                   if qgc else self.k < 7000):
                self.tick([0, 0, -self.pad, 0, 0, 0, 0, self.elevation, 90], 0, None)
                if qgc and self.k == 2000:
                    print("QGC: open Kestrel-E.plan, upload, then Start Mission", flush=True)
                if self.ready():
                    break
            else:
                raise RuntimeError(f"Mission timeout: armed={self.armed} mode={self.mode}/{self.submode} seq={self.seq} verified={self.checked}")
        except BaseException:
            self.close()
            raise

    def close(self):
        self.control.close()
        self.g.close()
        self.native.ks_close()
        if self.proc is not None:
            terminate(self.proc)

    def write(self, b):
        return self.g.sendto(b, ("127.0.0.1", 14580))

    def coords(self, n, e):
        return coords(self.home, n, e)

    def ready(self):
        if not (self.armed and self.mode == 4 and self.submode == 4 and self.seq == 0):
            self.checked = 0
            return False
        if not self.qgc and not self.ack:
            return False
        # QGC uploads on a different link. Read back the actual PX4 mission.
        if self.checked == len(mission(self.route)):
            self.launched = True
            print(f"Mission verified: tick={self.k} armed={self.armed} "
                  f"mode=AUTO.MISSION seq={self.seq} items={self.checked}", flush=True)
            return True
        if self.k - self.request_tick >= 125:
            self.gs.mission_request_list_send(1, 1)
            self.request_tick = self.k
        return False

    def verify_item(self, m):
        cmd, n, e, radius = mission(self.route)[self.checked]
        lat, lon = self.coords(n, e)
        params, height = parameters(cmd, radius, self.target, self.pad)
        if not (m.seq == self.checked and m.command == cmd and m.frame in (3, 6)
                and m.autocontinue == 1
                and abs(m.x - lat) <= 2 and abs(m.y - lon) <= 2
                and abs(m.z - height) < 0.05
                and (cmd != 17 or abs(m.param3 - radius) < 0.05)
                and (cmd != 19 or all(abs(getattr(m, f'param{i}') - value) < 0.05
                                      for i, value in enumerate(params, 1)))
                and (cmd != 21 or (m.param1 == 0 and m.param2 == 0))):
            raise RuntimeError(f"Unexpected PX4 mission item {m.seq}: {m}")
        print("PX4 mission readback:", m, flush=True)
        self.checked += 1
        if self.checked == len(mission(self.route)):
            self.gs.mission_ack_send(1, 1, 0)
        else:
            self.gs.mission_request_int_send(1, 1, self.checked)

    def ground(self):
        items = mission(self.route)
        while True:
            try:
                b = self.g.recv(65535)
            except BlockingIOError:
                break
            for m in self.gs.parse_buffer(b) or []:
                if (m.get_srcSystem(), m.get_srcComponent()) != (1, 1):
                    continue
                typ = m.get_type()
                if (self.armed and self.checked < len(items) and self.request_tick >= 0
                        and getattr(m, "target_system", None) == 254
                        and getattr(m, "target_component", 0) in (0, 190)
                        and getattr(m, "mission_type", 0) == 0):
                    if typ == "MISSION_COUNT":
                        if m.count != len(items):
                            raise RuntimeError(f"Expected {len(items)} Kestrel-E mission items")
                        self.checked = 0
                        self.gs.mission_request_int_send(1, 1, 0)
                    elif typ == "MISSION_ITEM_INT" and m.seq == self.checked:
                        self.verify_item(m)
                if typ == "HEARTBEAT":
                    self.mode = m.custom_mode >> 16 & 255
                    self.submode = m.custom_mode >> 24 & 255
                if (
                    not self.qgc
                    and not self.launched
                    and typ in ["MISSION_REQUEST", "MISSION_REQUEST_INT"]
                    and m.target_system == 254
                    and 0 <= m.seq < len(items)
                ):
                    cmd, n, e, r = items[m.seq]
                    params, altitude = parameters(cmd, r, self.target, self.pad)
                    self.gs.mission_item_int_send(
                        1,
                        1,
                        m.seq,
                        6,
                        cmd,
                        0,
                        1,
                        *(math.nan if v is None else v for v in params),
                        *self.coords(n, e),
                        altitude
                    )
                if typ == "MISSION_ACK" and m.target_system == 254:
                    self.ack = m.type == 0
                if typ == "MISSION_CURRENT":
                    self.seq = m.seq
                if typ in ["MISSION_ACK", "COMMAND_ACK", "STATUSTEXT"]:
                    print(m)
        if not self.qgc and self.k % 250 == 0:
            self.gs.heartbeat_send(M.MAV_TYPE_GCS, 8, 0, 0, 4)
            if self.launched:
                return  # Keep the GCS heartbeat, never restart after landing.
            if self.k >= 2000 and not self.ack:
                self.gs.mission_count_send(1, 1, len(items))
            elif self.ack and not self.armed and self.k >= 3500:
                self.gs.command_long_send(1, 1, 300, 0, 0, 0, 0, 0, 0, 0, 0)

    def tick(self, state, accel, f):
        if self.stop is not None and self.stop.is_set():
            raise InterruptedError("Stopped by Studio")
        if self.k % 50 == 0 and self.proc.poll() is not None:
            raise RuntimeError("PX4 exited. See px.log")
        n, e, d, vn, ve, vd, *ang = state

        a, b, c = map(math.radians, ang)
        sa, sb, sc = map(math.sin, (a, b, c))
        ca, cb, cc = map(math.cos, (a, b, c))

        def body(x, y, z):
            u = cc * x + sc * y
            v = -sc * x + cc * y
            w = sb * u + cb * z
            return cb * u - sb * z, ca * v + sa * w, ca * w - sa * v

        vel = [vn, ve, vd]
        acc = body(
            *[
                (x - y) * 250
                for x, y in zip(vel, self.prev[:2] + [self.prev[2] + 9.80665 / 250])
            ]
        )
        self.prev = vel
        rates = [f["velocities/" + k + "-rad_sec"] for k in "pqr"] if f else [0] * 3
        mag = body(0.182, 0.051, 0.494)
        alt = self.home["alt_msl"] - d
        pressure = 1013.25 * (1 - alt / 44330) ** 5.255
        v = math.hypot(*vel)

        def noisy(vec, sigma):
            return [x + self.noise.gauss(0, sigma) for x in vec]

        # SI sample only. Rust owns TCP, MAVLink HIL, time and frame matching.
        sample = (ctypes.c_double * 26)(
            *self.coords(n, e), alt, *vel, a, b, c, *acc, *rates,
            *noisy(acc, 0.005), *noisy(rates, 0.0025), *noisy(mag, 0.0003),
            pressure + self.noise.gauss(0, 0.002), v,
        )
        if self.native.ks_exchange(sample, self.pace, self.output):
            if self.stop is not None and self.stop.is_set():
                raise InterruptedError("Stopped by Studio")
            raise ConnectionError(f"Rust HIL failed at tick {self.k}")
        self.reply = int(self.output[0])
        if self.reply:
            self.armed = bool(self.output[1])
            self.commands = decode(self.output[2:])
        self.ground()
        if self.k % 250 == 0:
            print(
                self.k,
                self.mode,
                self.armed,
                self.seq,
                *[
                    round(x, 2)
                    for x in (n, e, -d, v, *ang, *getattr(self, "commands", []))
                ]
            )
        self.k += 1


class Flight(Pilot):
    def __init__(self, p, link):
        super().__init__(p)
        self.link = link
        self.last = 90
        self.complete = False
        self.external = [0] * 4
        self.landing = getattr(link, "route", None) == "landing"
        self.laps = 1 if self.landing or link.qgc else 2
        self.on_ground = False
        self.orbit_exit = self.approach = self.touchdown = self.stopped = self.disarm = None
        self.last_vd = 0.0

    def observe(self, t, state, accel, f):
        self.link.tick(state, accel, f)
        if not self.link.armed and not self.landing:
            raise RuntimeError("disarmed")
        if self.link.reply != 1000000 + (self.link.k - 1) * 4000:
            raise RuntimeError("PX4 actuator publication timestamp mismatch")
        self.external = self.link.commands
        print(
            t,
            1000000 + (self.link.k - 1) * 4000,
            self.link.reply,
            self.link.seq,
            *self.external,
            sep=",",
            file=self.link.control
        )
        if (
            self.cruise is None
            and self.link.seq == 1
            and abs(state[2] + self.link.target) < 0.7
            and abs(state[5]) < 0.55
        ):
            self.cruise = t
            self.phase = "CRUISE"
        if self.link.seq == 2:
            if self.turn is None:
                self.turn = t
                self.phase = "ORBIT"
            self.angle += math.radians(math.remainder(state[8] - self.last, 360))
        self.last = state[8]
        if self.landing:
            self.recover(t, state, f)
        else:
            self.complete = self.angle >= self.laps * math.tau

    def recover(self, t, state, f):
        n, e, d, vn, ve, vd, roll, pitch, yaw = state
        if self.link.seq > 2 and self.orbit_exit is None:
            if self.cruise is None or self.angle < math.tau:
                raise RuntimeError(f"Exited before completing the orbit at {t}")
            self.orbit_exit = t
            self.phase = "RETURN"
        if self.link.seq == len(mission(self.link.route)) - 1 and self.approach is None:
            self.approach = t
            self.phase = "APPROACH"

        # JSBSim STRUCTURE contacts do not contribute to gear/wow. Read
        # actual contact flags, including any short bounce during rollout.
        self.on_ground = False
        if f is not None:
            if f["contact/unit[5]/WOW"] or f["contact/unit[6]/WOW"]:
                raise RuntimeError(f"Wingtip strike at {t}: {state}")
            self.on_ground = bool(f["contact/unit/WOW"] or any(
                f[f"contact/unit[{j}]/WOW"] for j in range(1, 5)))
        speed = math.hypot(vn, ve, vd)
        if self.on_ground and self.touchdown is None:
            if (self.approach is None or ve >= 0 or self.last_vd > 2.0 or speed > 22
                    or abs(roll) > 8 or abs(pitch) > 18):
                raise RuntimeError(f"Invalid touchdown at {t}: {state}")
            self.touchdown = t
            print(f"JSBSim contact: t={t} sink={self.last_vd} state={state}", flush=True)
        self.last_vd = vd
        if self.touchdown is not None:
            if not (0 <= e <= 250 and abs(n - LAND_N) <= 30):
                raise RuntimeError(f"Outside recovery strip at {t}: {state}")
            if self.on_ground and speed < 0.1:
                if self.stopped is None:
                    self.stopped = t
                self.phase = "STOPPED"
            else:
                self.stopped = None
                self.phase = "ROLLOUT"
        if not self.link.armed:
            if self.stopped is None or t - self.stopped < 0.5:
                raise RuntimeError(f"Disarmed before a stable stop at {t}")
            if self.disarm is None:
                self.disarm = t
            self.complete = t - self.disarm >= 4  # Allow final telemetry and log flush.
        elif self.disarm is not None:
            raise RuntimeError("Unexpected rearm")

    def landing_report(self):
        return dict(orbit_exit_s=self.orbit_exit, approach_s=self.approach,
                    touchdown_s=self.touchdown, stopped_s=self.stopped, disarm_s=self.disarm,
                    aim_ne_m=[LAND_N, LAND_E])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("build", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--pace", type=float, default=1)
    parser.add_argument("--route", choices=["landing", "local", "east", "north"], default="landing")
    parser.add_argument("--config", type=Path, default=ROOT / "config/powered.json")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--qgc", type=Path, help="QGroundControl executable; pilot uploads and starts the plan")
    mode.add_argument("--external-qgc", action="store_true", help="Use an existing QGC; no automatic upload or start")
    parser.add_argument("--studio-pipe", action="store_true")
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text(encoding='utf-8-sig'))
    if not args.studio_pipe:
        args.out.mkdir(parents=True)
    if "KESTREL_TIMING" in os.environ:
        os.environ["KESTREL_WING_TRACE"] = str(args.out.resolve() / "wing_hil.csv")
    stop = None
    if args.studio_pipe:
        stop = Event()
        def watch_stdin():
            # Avoid a buffered stdin lock held by a daemon during interpreter shutdown.
            os.read(sys.stdin.fileno(), 1)
            stop.set()
            if "KESTREL_DEBUG_DIR" in os.environ:
                (Path(os.environ["KESTREL_DEBUG_DIR"]) / "stop").touch()
        Thread(target=watch_stdin, daemon=True).start()
    qgc = link = None
    try:
        plan = args.out / "Kestrel-E.plan"
        plan.write_text(json.dumps(qgc_plan(cfg, args.route), indent=2, allow_nan=False))
        manual = args.qgc is not None or args.external_qgc
        if manual:
            header = args.build / "src/lib/version/build_git_version.h"
            if '#define PX4_GIT_TAG_STR "v1.18.' not in header.read_text():
                raise RuntimeError("Expected a PX4 v1.18 SITL build")
            print(f"QGC plan: {plan}", flush=True)
        if args.qgc:
            with (args.out / "qgc.log").open("w") as log:
                qgc = subprocess.Popen(
                    [args.qgc.resolve()], cwd=args.out, stdout=log, stderr=subprocess.STDOUT,
                )
        link = Link(cfg, args.out, args.build.resolve(), args.pace, args.route,
                    qgc=manual, stop=stop)
        flight = Flight(cfg["powered"], link)
        report = simulate(cfg, args.out / "flight.csv", flight)
        report.update(home=cfg["home"], target_m=link.target, planned_laps=flight.laps)
        if flight.landing:
            report["landing"] = flight.landing_report()
        (args.out / "release.json").write_text(json.dumps(report, indent=2))
    except InterruptedError:
        raise SystemExit(130)
    finally:
        if link:
            link.close()
        if qgc:
            terminate(qgc)
