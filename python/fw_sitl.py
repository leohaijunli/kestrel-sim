"""Kestrel-E / PX4 v1.18 SITL-only local HIL experiment."""

import random
import math, socket, os, time, json, subprocess, argparse
import sys
from threading import Event, Thread
from pathlib import Path
from pymavlink.dialects.v20 import common as M
from powered import Pilot
from rail import simulate, ROOT


def decode(u):
    values = [u[4], (u[6] - u[5]) / 2, u[7], u[2]]
    if not all(math.isfinite(x) and abs(x) <= 1.0001 for x in values) or values[0] < 0:
        raise ValueError("Invalid actuator outputs")
    return values


def mission(route):
    east = 1800 if route == "east" else 600
    if route == "north":
        return [(22, 0, 330, 0), (16, 1780, 510, 0), (17, 1800, 600, 90)]
    return [(22, 0, 330, 0), (16, 0, east - 20, 0), (17, -90, east, 90)]


def coords(home, n, e):
    lat = home["lat_deg"]
    return round((lat + n / 111200) * 1e7), round(
        (home["lon_deg"] + e / (111320 * math.cos(math.radians(lat)))) * 1e7
    )


def qgc_plan(cfg, route):
    home = cfg["home"]
    pad = cfg["rail"]["cg_height_m"]
    altitude = cfg["powered"]["altitude_m"] - pad
    items = []
    for index, (command, north, east, radius) in enumerate(mission(route), 1):
        lat, lon = coords(home, north, east)
        items.append(dict(
            type="SimpleItem", autoContinue=True, command=command, doJumpId=index,
            frame=6, params=[10 if command == 22 else 0, 0, radius, None,
                             lat / 1e7, lon / 1e7, altitude],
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


def terminate(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(4)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


class Link:
    def __init__(self, cfg, out, build, pace, route="local", qgc=False, stop=None):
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
        server = socket.socket()
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", 4560))
        server.listen(1)
        server.settimeout(15)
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
        env = dict(
            os.environ,
            PATH=str(build / "bin") + ":" + os.environ["PATH"],
            PX4_SYS_AUTOSTART="1032",
            PX4_SIMULATOR="mavlink",
            **{"PX4_PARAM_" + k: str(v) for k, v in params.items()}
        )
        import shutil

        etc = out.resolve() / "etc"
        shutil.copytree(build / "etc", etc)
        rc = etc / "init.d-posix/px4-rc.mavlinksim"
        rc.write_text(
            rc.read_text()
            .replace("EKF2_MULTI_IMU 3", "EKF2_MULTI_IMU 0")
            .replace("SENS_IMU_MODE 0", "SENS_IMU_MODE 1")
        )
        self.proc = subprocess.Popen(
            [build / "bin/px4", "-d", etc],
            env=env,
            cwd=out,
            stdout=open(out / "px.log", "w"),
            stderr=subprocess.STDOUT,
        )
        try:
            self.s = server.accept()[0]
            self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.s.settimeout(3)
            self.h = M.MAVLink(
                self.s.makefile("wb", buffering=0), srcSystem=1, srcComponent=51
            )
            self.start = time.monotonic()
            server.close()
            deadline = self.start + 240
            while (time.monotonic() < deadline if qgc else self.k < 7000):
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
        if hasattr(self, "h"):
            self.h.file.close()
        if hasattr(self, "s"):
            self.s.close()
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
        if self.checked == 3:
            return True
        if self.k - self.request_tick >= 125:
            self.gs.mission_request_list_send(1, 1)
            self.request_tick = self.k
        return False

    def verify_item(self, m):
        cmd, n, e, radius = mission(self.route)[self.checked]
        lat, lon = self.coords(n, e)
        if not (m.command == cmd and m.frame in (3, 6)
                and abs(m.x - lat) <= 2 and abs(m.y - lon) <= 2
                and abs(m.z - (self.target - self.pad)) < 0.05
                and (cmd != 17 or abs(m.param3 - radius) < 0.05)):
            raise RuntimeError(f"Unexpected PX4 mission item {m.seq}")
        self.checked += 1
        if self.checked == 3:
            self.gs.mission_ack_send(1, 1, 0)
        else:
            self.gs.mission_request_int_send(1, 1, self.checked)

    def ground(self):
        while True:
            try:
                b = self.g.recv(65535)
            except BlockingIOError:
                break
            for m in self.gs.parse_buffer(b) or []:
                if (m.get_srcSystem(), m.get_srcComponent()) != (1, 1):
                    continue
                typ = m.get_type()
                if (self.armed and self.checked < 3 and self.request_tick >= 0
                        and getattr(m, "target_system", None) == 254
                        and getattr(m, "target_component", 0) in (0, 190)
                        and getattr(m, "mission_type", 0) == 0):
                    if typ == "MISSION_COUNT":
                        if m.count != 3:
                            raise RuntimeError("Expected three Kestrel-E mission items")
                        self.checked = 0
                        self.gs.mission_request_int_send(1, 1, 0)
                    elif typ == "MISSION_ITEM_INT" and m.seq == self.checked < 3:
                        self.verify_item(m)
                if typ == "HEARTBEAT":
                    self.mode = m.custom_mode >> 16 & 255
                    self.submode = m.custom_mode >> 24 & 255
                if (
                    not self.qgc
                    and typ in ["MISSION_REQUEST", "MISSION_REQUEST_INT"]
                    and m.target_system == 254
                ):
                    cmd, n, e, r = mission(self.route)[m.seq]
                    self.gs.mission_item_int_send(
                        1,
                        1,
                        m.seq,
                        6,
                        cmd,
                        0,
                        1,
                        10 if cmd == 22 else 0,
                        0,
                        r,
                        math.nan,
                        *self.coords(n, e),
                        self.target - self.pad
                    )
                if typ == "MISSION_ACK" and m.target_system == 254:
                    self.ack = m.type == 0
                if typ == "MISSION_CURRENT":
                    self.seq = m.seq
                if typ in ["MISSION_ACK", "COMMAND_ACK", "STATUSTEXT"]:
                    print(m)
        if not self.qgc and self.k % 250 == 0:
            self.gs.heartbeat_send(M.MAV_TYPE_GCS, 8, 0, 0, 4)
            if self.k >= 2000 and not self.ack:
                self.gs.mission_count_send(1, 1, 3)
            elif self.ack and not self.armed and self.k >= 3500:
                self.gs.command_long_send(1, 1, 300, 0, 0, 0, 0, 0, 0, 0, 0)

    def tick(self, state, accel, f):
        if self.stop is not None and self.stop.is_set():
            raise InterruptedError("Stopped by Studio")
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
        t = 1000000 + self.k * 4000
        if self.k % 25 == 0:
            self.h.hil_gps_send(
                t,
                3,
                *self.coords(n, e),
                round(alt * 1000),
                40,
                70,
                round(math.hypot(vn, ve) * 100),
                *[round(x * 100) for x in vel],
                round(math.degrees(math.atan2(ve, vn)) % 360 * 100) % 36000,
                16
            )

        def noisy(vec, sigma):
            return [x + self.noise.gauss(0, sigma) for x in vec]

        acc, rates, mag = noisy(acc, 0.005), noisy(rates, 0.0025), noisy(mag, 0.0003)
        pressure += self.noise.gauss(0, 0.002)
        self.h.hil_sensor_send(
            t, *acc, *rates, *mag, pressure, 0.006125 * v * v, alt, 15, 8191
        )
        ctrl = None
        self.s.settimeout(0.002 if self.k < 2000 else 2)
        while ctrl is None:
            try:
                buf = self.s.recv(8192)
            except socket.timeout:
                if self.k < 2000:
                    break
                raise
            if not buf:
                raise ConnectionError
            for m in self.h.parse_buffer(buf) or []:
                if (m.get_srcSystem(), m.get_srcComponent()) != (1, 1):
                    continue
                if m.get_type() == "HIL_ACTUATOR_CONTROLS" and (
                    self.k < 2000 or m.time_usec >= t
                ):
                    ctrl = m
            if self.k < 500:
                break
        if ctrl:
            self.reply = ctrl.time_usec
            self.armed = bool(ctrl.mode & 128)
            u = ctrl.controls
            # 1032: motor 5, differential ailerons 7/6, elevator 8, rudder 3.
            self.commands = decode(u)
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
        delay = self.start + self.k * 0.004 / self.pace - time.monotonic()
        if delay > 0:
            time.sleep(delay)


class Flight(Pilot):
    def __init__(self, p, link):
        super().__init__(p)
        self.link = link
        self.last = 90
        self.complete = False
        self.external = [0] * 4

    def observe(self, t, state, accel, f):
        self.link.tick(state, accel, f)
        if not self.link.armed:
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
        self.complete = self.angle >= (1 if self.link.qgc else 2) * math.tau


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("build", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--pace", type=float, default=1)
    parser.add_argument("--route", choices=["local", "east", "north"], default="local")
    parser.add_argument("--config", type=Path, default=ROOT / "config/powered.json")
    parser.add_argument("--qgc", type=Path, help="QGroundControl executable; pilot uploads and starts the plan")
    parser.add_argument("--studio-pipe", action="store_true")
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    if not args.studio_pipe:
        args.out.mkdir(parents=True)
    stop = None
    if args.studio_pipe:
        stop = Event()
        def watch_stdin():
            # Avoid a buffered stdin lock held by a daemon during interpreter shutdown.
            os.read(sys.stdin.fileno(), 1)
            stop.set()
        Thread(target=watch_stdin, daemon=True).start()
    qgc = link = None
    try:
        if args.qgc:
            header = args.build / "src/lib/version/build_git_version.h"
            if '#define PX4_GIT_TAG_STR "v1.18.' not in header.read_text():
                raise RuntimeError("Expected a PX4 v1.18 SITL build")
            plan = args.out / "Kestrel-E.plan"
            plan.write_text(json.dumps(qgc_plan(cfg, args.route), indent=2))
            print(f"QGC plan: {plan}", flush=True)
            with (args.out / "qgc.log").open("w") as log:
                qgc = subprocess.Popen(
                    [args.qgc.resolve()], cwd=args.out, stdout=log, stderr=subprocess.STDOUT,
                )
        link = Link(cfg, args.out, args.build.resolve(), args.pace, args.route,
                    qgc=args.qgc is not None, stop=stop)
        report = simulate(cfg, args.out / "flight.csv", Flight(cfg["powered"], link))
        report.update(home=cfg["home"], target_m=link.target, planned_laps=1 if args.qgc else 2)
        (args.out / "release.json").write_text(json.dumps(report, indent=2))
    except InterruptedError:
        raise SystemExit(130)
    finally:
        if link:
            link.close()
        if qgc:
            terminate(qgc)
