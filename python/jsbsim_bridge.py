#!/usr/bin/env python3
"""Persistent JSBSim bridge for KestrelSim.

Protocol
--------
Startup: one JSON line on stdin, one JSON line on the (original) stdout:
    {"dt": 0.004, "vehicles": [ ... ]}
    -> {"ok": true, "vehicles": [...]}  or  {"ok": false, "error": "..."}

After the handshake, binary frames are exchanged on stdin/stdout (stdout is
duplicated before JSBSim is imported and fd 1 is redirected to /dev/null so
that JSBSim warnings can never corrupt the protocol).

Request frame:
    cmd = 1 (STEP):  [u8 1][f64 dt][3*f64 wind_ned_mps][N*4*f64 controls]
    cmd = 2 (RESET): [u8 2]   (no payload)
    cmd = 3 (SHUTDOWN): [u8 3] (no response)

Response to STEP / RESET:
    [u8 0][N * 35 * f64 LE records]
or, on error:
    [u8 1][u32 LE length][utf8 error message]

Record layout (35 f64 per vehicle):
    0  lat_geod_deg
    1  lon_deg
    2  alt_msl_m (h-sl)
    3  vn_mps
    4  ve_mps
    5  vd_mps
    6  roll_rad
    7  pitch_rad
    8  yaw_rad (true heading, [-pi, pi])
    9  p_rad_s
    10 q_rad_s
    11 r_rad_s
    12 sf_x_mps2 (body FRD specific force)
    13 sf_y_mps2
    14 sf_z_mps2
    15 airspeed_mps (true)
    16 alpha_rad
    17 beta_rad
    18 throttle_norm (mean motor throttle for quads)
    19 gear_wow (0/1)
    20..23 engine thrust N (engines 0..3)
    24..27 engine rpm (engines 0..3)
    28 abs_pressure_pa
    29 temperature_k
    30..34 battery V, A, SOC fraction, discharged mAh, delivered Wh
"""

import json
import math
import random
import os
import struct
from time import perf_counter_ns
import sys

FT_TO_M = 0.3048
M_TO_FT = 1.0 / FT_TO_M
LBF_TO_N = 4.4482216152605
PSF_TO_PA = 47.88025898

CMD_STEP = 1
CMD_RESET = 2
CMD_SHUTDOWN = 3

STATUS_OK = 0
STATUS_ERROR = 1

RECORD_LEN = 35


def _setup_protocol_stream():
    """Duplicate stdout for the protocol and silence fd 1 (JSBSim prints there)."""
    proto_fd = os.dup(1)
    proto_out = os.fdopen(proto_fd, "wb", buffering=0)
    devnull_fd = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull_fd, 1)
    os.close(devnull_fd)
    sys.stdout = open(os.devnull, "w")
    return proto_out


proto_out = _setup_protocol_stream() if __name__ == "__main__" else None


def send_json(obj):
    proto_out.write((json.dumps(obj) + "\n").encode("utf-8"))


def send_error(message):
    data = str(message).encode("utf-8", errors="replace")
    proto_out.write(struct.pack("<BI", STATUS_ERROR, len(data)) + data)


def send_records(records):
    flat = []
    for rec in records:
        flat.extend(rec)
    proto_out.write(struct.pack("<B", STATUS_OK) + struct.pack("<%dd" % len(flat), *flat))


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class Vehicle:
    def __init__(self, jsbsim, spec, dt):
        self.jsbsim = jsbsim
        self.spec = spec
        self.dt = dt
        self.kind = spec.get("control", "quad_x")
        self.model = spec.get("model", "F450")
        self.weather = spec.get("weather", {})
        self.fdm = self._make_fdm()

    def _make_fdm(self):
        jsbsim = self.jsbsim
        spec = self.spec
        try:
            root = jsbsim.get_default_root_dir()
        except OSError:
            # A relocated wheel may only expose its data alongside the module.
            from pathlib import Path
            root = str(Path(jsbsim.__file__).resolve().parent)
        fdm = jsbsim.FGFDMExec(root)
        fdm.set_debug_level(0)

        root_dir = spec.get("root_dir")
        if root_dir:
            fdm.set_root_dir(str(root_dir))

        aircraft_path = spec.get("aircraft_path")
        engine_path = spec.get("engine_path")
        systems_path = spec.get("systems_path")
        self.quad = None
        if (self.model in ("X500","IronMan650") or (self.model == "F450" and spec.get("physics"))) and not (root_dir or aircraft_path or engine_path or systems_path):
            if self.kind != "quad_x":
                raise ValueError("Built-in quad profiles require quad_x")
            from quad_profiles import Quad
            self.quad = Quad(self.model, fdm, spec.get("physics"),
                             body_drag_arm_m=spec.get("body_drag_arm_m"))
            ok = True
        elif aircraft_path or engine_path or systems_path:
            ap = aircraft_path or fdm.get_aircraft_path()
            ep = engine_path or fdm.get_engine_path()
            sp = systems_path or fdm.get_systems_path()
            ok = fdm.load_model_with_paths(self.model, ap, ep, sp)
        else:
            ok = fdm.load_model(self.model)
        if not ok:
            raise RuntimeError("failed to load JSBSim model '%s'" % self.model)

        fdm.set_dt(self.dt)

        # Initial conditions. Local NED origin sits on the terrain at home.alt_msl.
        terrain_m = float(spec.get("terrain_elev_m", 0.0))
        alt_desired_m = float(spec.get("alt_msl_m", terrain_m))
        clearance_m = float(spec.get("clearance_m", 0.2))
        alt_ic_m = terrain_m + max(alt_desired_m - terrain_m, clearance_m)

        setp = fdm.set_property_value
        setp("ic/lat-geod-deg", float(spec.get("lat_deg", 47.397742)))
        setp("ic/long-gc-deg", float(spec.get("lon_deg", 8.545594)))
        setp("ic/terrain-elevation-ft", terrain_m * M_TO_FT)
        setp("ic/h-sl-ft", alt_ic_m * M_TO_FT)
        setp("ic/phi-deg", math.degrees(float(spec.get("roll_rad", 0.0))))
        setp("ic/theta-deg", math.degrees(float(spec.get("pitch_rad", 0.0))))
        setp("ic/psi-true-deg", math.degrees(float(spec.get("yaw_rad", 0.0))))
        setp("ic/vn-fps", float(spec.get("vn", 0.0)) * M_TO_FT)
        setp("ic/ve-fps", float(spec.get("ve", 0.0)) * M_TO_FT)
        setp("ic/vd-fps", float(spec.get("vd", 0.0)) * M_TO_FT)

        # Zero pilot inputs before initialisation where those properties exist.
        for prop, value in (
            ("fcs/throttle-cmd-norm", 0.0),
            ("fcs/aileron-cmd-norm", 0.0),
            ("fcs/elevator-cmd-norm", 0.0),
            ("fcs/rudder-cmd-norm", 0.0),
            ("fcs/flap-cmd-norm", 0.0),
            ("fcs/left-aileron-pos-norm", 0.0),
            ("fcs/right-aileron-pos-norm", 0.0),
        ):
            self._safe_set(fdm, prop, value)

        self.rng = random.Random(self.weather.get("seed", 42))
        self.noise = [0.0]*3
        self.weather_time = 0.0
        if self.weather:
            fdm["atmosphere/P-sl-psf"] = self.weather["pressure_hpa"] * 2.088543423
            fdm["atmosphere/delta-T"] = (self.weather["temperature_c"] - 15.0) * 1.8
        ok = fdm.run_ic()
        if ok is False:
            raise RuntimeError("run_ic() failed for model '%s'" % self.model)

        # RH depends on the initialized local temperature and pressure.
        if self.weather:
            fdm["atmosphere/RH"] = self.weather["humidity_pct"]

        # Post-IC configuration (these properties only take effect on the next run()).
        if self.kind == "quad_x":
            self._safe_set(fdm, "fcs/ScasEngage", 0.0)
            for prop in (
                "fcs/throttle-cmd-norm",
                "fcs/aileron-cmd-norm",
                "fcs/elevator-cmd-norm",
                "fcs/rudder-cmd-norm",
                "fcs/cmdFR_ext_nd",
                "fcs/cmdAL_ext_nd",
                "fcs/cmdFL_ext_nd",
                "fcs/cmdAR_ext_nd",
            ):
                self._safe_set(fdm, prop, 0.0)
        else:
            self._safe_set(fdm, "fcs/throttle-cmd-norm", 0.0)
            self._safe_set(fdm, "fcs/aileron-cmd-norm", 0.0)
            self._safe_set(fdm, "fcs/elevator-cmd-norm", 0.0)
            self._safe_set(fdm, "fcs/rudder-cmd-norm", 0.0)
            if spec.get("start_engines", True):
                self._start_engines(fdm)

        # User-property overrides come last so they can override any default.
        init_props = spec.get("init_properties") or {}
        if isinstance(init_props, dict):
            for prop, value in init_props.items():
                self._safe_set(fdm, str(prop), float(value))

        return fdm

    def _safe_set(self, fdm, prop, value):
        try:
            fdm.set_property_value(prop, float(value))
        except Exception:
            # Some models do not expose every optional property. Ignore those.
            pass

    def _start_engines(self, fdm):
        model = self.model.lower()
        if model.startswith("f16"):
            # Turbine model: engine set-running starts the jet engine directly.
            self._safe_set(fdm, "propulsion/engine/set-running", 1.0)
            self._safe_set(fdm, "fcs/throttle-cmd-norm", 0.0)
            return
        # Piston models (c172p, c172x, pa28, ...).
        self._safe_set(fdm, "fcs/mixture-cmd-norm", 1.0)
        self._safe_set(fdm, "propulsion/engine/magneto-cmd-norm", 1.0)
        try:
            fdm.set_property_value("propulsion/set-running", -1.0)
        except Exception:
            pass

    def reset(self):
        self.fdm = self._make_fdm()

    def get(self, prop):
        try:
            return self.fdm.get_property_value(prop)
        except Exception:
            return 0.0

    def set(self, prop, value):
        try:
            self.fdm.set_property_value(prop, float(value))
        except Exception:
            pass

    def apply_controls(self, controls):
        if self.quad:
            self.quad.update(self.fdm,controls,self.dt)
            return
        if self.kind == "quad_x":
            # Controls are normalized motor throttles in JSBSim F450 command units:
            # 0 -> no thrust, ~0.413 -> hover, 1 -> full thrust.
            self.set("fcs/cmdFR_ext_nd", clamp(controls[0], 0.0, 1.0))
            self.set("fcs/cmdAL_ext_nd", clamp(controls[1], 0.0, 1.0))
            self.set("fcs/cmdFL_ext_nd", clamp(controls[2], 0.0, 1.0))
            self.set("fcs/cmdAR_ext_nd", clamp(controls[3], 0.0, 1.0))
        else:
            throttle = clamp(controls[0], 0.0, 1.0)
            self.set("fcs/throttle-cmd-norm", throttle)
            self.set("fcs/aileron-cmd-norm", clamp(controls[1], -1.0, 1.0))
            self.set("fcs/elevator-cmd-norm", clamp(controls[2], -1.0, 1.0))
            self.set("fcs/rudder-cmd-norm", clamp(controls[3], -1.0, 1.0))
            # Wheel brakes: idle throttle while weight-on-wheels engages the
            # main-gear brakes (models without brake commands ignore these).
            try:
                wow = self.get("gear/wow") > 0.0
            except Exception:
                wow = False
            brake = 1.0 if (wow and throttle < 0.05) else 0.0
            for prop in ("fcs/left-brake-cmd-norm", "fcs/right-brake-cmd-norm"):
                try:
                    self.set(prop, brake)
                except Exception:
                    pass

    def apply_wind(self, wind_ned):
        self.weather_time += self.dt
        sigma = self.weather.get("turbulence_mps", 0)
        gust = self.weather.get("gust_mps", 0)
        if gust or sigma:
            a = math.exp(-self.dt / 1.8)
            scale = sigma * math.sqrt(1.0 - a*a)
            self.noise = [a*x + scale*self.rng.gauss(0, 1) for x in self.noise]
            wind_ned = [v+n for v,n in zip(wind_ned, self.noise)]
            wind_ned[0] += gust * math.sin(self.weather_time * math.tau / 12)
        self.set("atmosphere/wind-north-fps", wind_ned[0] * M_TO_FT)
        self.set("atmosphere/wind-east-fps", wind_ned[1] * M_TO_FT)
        self.set("atmosphere/wind-down-fps", wind_ned[2] * M_TO_FT)

    def _throttle_norm(self):
        if self.quad:
            return self.quad.command
        if self.kind == "quad_x":
            vals = [self.get("fcs/throttle-pos-norm")]
            for i in (1, 2, 3):
                vals.append(self.get("fcs/throttle-pos-norm[%d]" % i))
            return sum(vals) / 4.0
        return self.get("fcs/throttle-pos-norm")

    def _engine_values(self, template):
        vals = []
        for i in range(4):
            prop = template if i == 0 else template.replace("%d", str(i))
            vals.append(self.get(prop))
        return vals

    def record(self):
        g = self.get
        yaw = g("attitude/heading-true-rad")
        if yaw > math.pi:
            yaw -= 2.0 * math.pi
        elif yaw <= -math.pi:
            yaw += 2.0 * math.pi

        if self.quad:
            thrust = self.quad.force
            rpm = [w * 60 / math.tau for w in self.quad.speed]
        else:
            thrust = [v * LBF_TO_N for v in self._engine_values("propulsion/engine/thrust-lbs")]
            # Engine i>0 properties use indexed names such as propulsion/engine[1]/thrust-lbs.
            for i in range(1, 4):
                thrust[i] = g("propulsion/engine[%d]/thrust-lbs" % i) * LBF_TO_N
            rpm = [g("propulsion/engine/engine-rpm")]
            for i in range(1, 4):
                rpm.append(g("propulsion/engine[%d]/engine-rpm" % i))

        try:
            alpha = g("aero/alpha-rad")
        except Exception:
            alpha = 0.0
        try:
            beta = g("aero/beta-rad")
        except Exception:
            beta = 0.0

        return [
            g("position/lat-geod-deg"),
            g("position/long-gc-deg"),
            g("position/h-sl-meters"),
            g("velocities/v-north-fps") * FT_TO_M,
            g("velocities/v-east-fps") * FT_TO_M,
            g("velocities/v-down-fps") * FT_TO_M,
            g("attitude/roll-rad"),
            g("attitude/pitch-rad"),
            yaw,
            g("velocities/p-rad_sec"),
            g("velocities/q-rad_sec"),
            g("velocities/r-rad_sec"),
            g("accelerations/a-pilot-x-ft_sec2") * FT_TO_M,
            g("accelerations/a-pilot-y-ft_sec2") * FT_TO_M,
            g("accelerations/a-pilot-z-ft_sec2") * FT_TO_M,
            g("velocities/vtrue-fps") * FT_TO_M,
            alpha,
            beta,
            self._throttle_norm(),
            # STRUCTURE feet do not participate in JSBSim's wheel WOW bit.
            float(any(g(key) > 1e-6 for key in self.quad.contacts)) if self.quad else g("gear/wow"),
            thrust[0],
            thrust[1],
            thrust[2],
            thrust[3],
            rpm[0],
            rpm[1],
            rpm[2],
            rpm[3],
            g("atmosphere/P-psf") * PSF_TO_PA,
            g("atmosphere/T-R") * (5.0 / 9.0),
            *(self.quad.battery.record() if self.quad and self.quad.battery else [0.]*5),
        ]


def main():
    try:
        import jsbsim
    except Exception as exc:
        send_json({"ok": False, "error": "failed to import jsbsim: %s" % exc})
        return 1

    try:
        init_line = sys.stdin.buffer.readline()
        if not init_line:
            send_json({"ok": False, "error": "missing init line"})
            return 1
        init = json.loads(init_line.decode("utf-8"))
        dt = float(init.get("dt", 0.004))
        if not (dt > 0.0):
            raise ValueError("dt must be positive")
        specs = init.get("vehicles")
        if not isinstance(specs, list) or not specs:
            raise ValueError("vehicles must be a non-empty list")
        if len(specs) > 16:
            raise ValueError("at most 16 vehicles are supported")

        vehicles = [Vehicle(jsbsim, spec, dt) for spec in specs]
        if init.get("catalog"):
            fdm = vehicles[0].fdm
            rows = []
            for entry in fdm.get_property_catalog():
                path, _, access = entry.rpartition(" ")
                value = None
                if "R" in access:
                    try:
                        v = fdm.get_property_value(path)
                        if math.isfinite(v):
                            value = v
                    except Exception:
                        pass
                rows.append([path, access.strip("()"), value])
            send_json({"ok": True, "catalog": rows})
            return 0
        send_json(
            {
                "ok": True,
                "vehicles": [{"model": v.model, "control": v.kind} for v in vehicles],
            }
        )
        # Immediately follow the handshake line with the initial state records.
        send_records([vehicle.record() for vehicle in vehicles])
    except Exception as exc:
        send_json({"ok": False, "error": "initialisation failed: %s" % exc})
        return 1

    trace = open("bridge.csv", "w") if "KESTREL_TIMING" in os.environ else None
    tick = 0
    stdin = sys.stdin.buffer
    n = len(vehicles)
    step = struct.Struct("<%dd" % (4 + 4 * n))
    payload = bytearray(step.size)
    command = bytearray(1)
    record = struct.Struct("<%dd" % RECORD_LEN)
    reply = bytearray(1 + n * record.size)
    reply[0] = STATUS_OK
    try:
        while True:
            if not stdin.readinto(command):
                break
            cmd = command[0]
            if cmd == CMD_STEP:
                # BufferedReader.readinto fills the payload unless it reaches EOF.
                if stdin.readinto(payload) != step.size:
                    raise EOFError("truncated step payload")
                if trace:
                    tick += 1
                    begin = perf_counter_ns()
                    integration = 0
                values = step.unpack(payload)
                # values[0] = dt from the Rust scheduler (fdm dt is fixed at init)
                wind = values[1:4]
                try:
                    for i, vehicle in enumerate(vehicles):
                        base = 4 + i * 4
                        controls = values[base : base + 4]
                        vehicle.apply_wind(wind)
                        vehicle.apply_controls(controls)
                        if trace:
                            before = perf_counter_ns()
                        ok = vehicle.fdm.run()
                        if trace:
                            integration += perf_counter_ns() - before
                        if ok is False:
                            raise RuntimeError("JSBSim run() failed for model '%s'" % vehicle.model)
                    records = [vehicle.record() for vehicle in vehicles]
                    if trace:
                        compute = perf_counter_ns() - begin
                    for i, row in enumerate(records):
                        record.pack_into(reply, 1 + i * record.size, *row)
                    written = proto_out.write(reply)
                    while written < len(reply):
                        count = proto_out.write(memoryview(reply)[written:])
                        if not count:
                            raise BrokenPipeError("incomplete JSBSim response")
                        written += count
                    if trace:
                        trace.write(f"{tick},{compute},{integration}\n")
                except Exception as exc:
                    send_error("step failed: %s" % exc)
                    return 1
            elif cmd == CMD_RESET:
                try:
                    for vehicle in vehicles:
                        vehicle.reset()
                    send_records([vehicle.record() for vehicle in vehicles])
                except Exception as exc:
                    send_error("reset failed: %s" % exc)
                    return 1
            elif cmd == CMD_SHUTDOWN:
                break
            else:
                send_error("unknown command byte %d" % cmd)
                return 1
    except EOFError:
        pass
    except Exception as exc:
        try:
            send_error("bridge loop failed: %s" % exc)
        except Exception:
            pass
        return 1
    finally:
        if trace:
            trace.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
