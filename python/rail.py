"""Offline fixed-wing experiment. The native viewer consumes the resulting 250 Hz track."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass


ROOT = Path(__file__).resolve().parents[1]
FT = 0.3048
G = 9.80665


@dataclass(frozen=True)
class Rail:
    length_m: float
    elevation_deg: float
    cg_height_m: float
    release_s: float
    drive_n: float
    cart_kg: float
    friction: float
    drag_kg_m: float

    def solve(self, mass):
        """Analytic constrained motion, m*dv/dt = constant - k*v², from rest."""
        if not all(math.isfinite(x) and x >= 0 for x in vars(self).values()):
            raise ValueError("Invalid rail input")
        if not (
            0 < self.length_m <= 25
            and self.elevation_deg < 60
            and self.cg_height_m > 0.45
            and mass > 0
            and self.release_s < 60
        ):
            raise ValueError("Outside the virtual stand envelope")
        pitch = math.radians(self.elevation_deg)
        m = mass + self.cart_kg
        a = self.drive_n / m - G * (math.sin(pitch) + self.friction * math.cos(pitch))
        b = self.drag_kg_m / m
        if a <= 0:
            raise ValueError("Insufficient drive, carriage remains locked")
        if b * self.length_m > 30 or a < 1e-3:
            raise ValueError("Outside baseline drag or drive range")
        if b * self.length_m < 1e-8:
            duration = math.sqrt(2 * self.length_m / a)

            def motion(t):
                return 0.5 * a * t * t, a * t, a

        else:
            w = math.sqrt(a * b)
            duration = math.acosh(math.exp(b * self.length_m)) / w

            def motion(t):
                v = (a / w) * math.tanh(w * t)
                return math.log(math.cosh(w * t)) / b, v, a - b * v * v

        def state(t):
            if t < self.release_s:
                return 0.0, 0.0, 0.0
            return motion(min(t - self.release_s, duration))

        return self.release_s + duration, state


def glider(folder):
    # Stock minisgs has Sw=42.23 ft² for 8 ft span and 0.5682 ft chord.
    # Use a private rectangular-wing approximation, never change the installation.
    import jsbsim
    root = Path(jsbsim.__file__).parent
    model = ET.parse(root / "aircraft/minisgs/minisgs.xml")
    metrics = model.find("metrics")
    for key, unit in [("wingspan", "FT"), ("chord", "FT"), ("wingarea", "FT2")]:
        if metrics.find(key).get("unit") != unit:
            raise ValueError("Unexpected minisgs geometry units")
    area = float(metrics.findtext("wingspan")) * float(metrics.findtext("chord"))
    metrics.find("wingarea").text = str(area)
    dest = Path(folder) / "minisgs"
    dest.mkdir()
    model.write(dest / "minisgs.xml")
    fdm = jsbsim.FGFDMExec(str(root))
    fdm.set_debug_level(0)
    fdm.set_aircraft_path(str(folder))
    if not fdm.load_model("minisgs"):
        raise RuntimeError("minisgs unavailable")
    return fdm


def simulate(cfg, output, sitl=None):
    rail = Rail(**cfg["rail"])
    dt = cfg["dt"]
    power = cfg.get("powered")
    landing = sitl is not None and sitl.landing
    pilot = None
    if power is not None:
        from powered import aircraft, Pilot

        pilot = sitl or Pilot(power)
        if cfg.get("fw_aero", "linear") not in ("linear", "nonlinear"):
            raise ValueError("Unknown fixed-wing polar")
        pilot.model = cfg.get("fw_aero", "linear")
    if len(cfg["vehicles"]) != 1 or cfg["vehicles"][0]["fdm"]["model"] != (
        "KestrelE" if pilot else "minisgs"
    ):
        raise ValueError("Unexpected aircraft profile")
    if dt != 0.004 or any(cfg["wind_ned_mps"]):
        raise ValueError("This baseline is 250 Hz, still air")
    with tempfile.TemporaryDirectory() as tmp:
        f = aircraft(tmp, power, belly=landing) if pilot else glider(tmp)
        f.set_dt(dt)
        if not f.run_ic():
            raise RuntimeError("mass initialization failed")
        mass = f["inertia/mass-slugs"] * 14.59390294
        exit_s, motion = rail.solve(mass)
        s, v, _ = motion(exit_s)
        theta = math.radians(rail.elevation_deg)
        c, h = math.cos(theta), math.sin(theta)
        alt = rail.cg_height_m + h * s
        home = cfg["home"]
        lat = math.radians(home["lat_deg"])
        # Local ENU basis at the pad, WGS84 prime vertical radius.
        east_scale = (
            6378137 / math.sqrt(1 - 0.00669438 * math.sin(lat) ** 2) * math.cos(lat)
        )
        for key, value in [
            ("lat-geod-deg", home["lat_deg"]),
            ("long-gc-deg", home["lon_deg"] + math.degrees(c * s / east_scale)),
            ("terrain-elevation-ft", home["alt_msl"] / FT),
            ("h-agl-ft", alt / FT),
            ("theta-deg", rail.elevation_deg),
            ("psi-true-deg", 90),
            ("u-fps", v / FT),
            ("v-fps", 0),
            ("w-fps", 0),
        ]:
            f["ic/" + key] = value
        if not f.run_ic():
            raise RuntimeError("release IC failed")

        def free():
            return [
                math.radians(f["position/lat-geod-deg"] - home["lat_deg"]) * 6371000,
                math.radians(f["position/long-gc-deg"] - home["lon_deg"]) * east_scale,
                -FT * f["position/h-agl-ft"],
                *[
                    FT * f["velocities/v-" + k + "-fps"]
                    for k in ("north", "east", "down")
                ],
                *[f["attitude/" + k + "-deg"] for k in ("phi", "theta", "psi")],
            ]

        boundary = free()
        error = [
            abs(x - y)
            for x, y in zip(
                boundary, [0, c * s, -alt, 0, c * v, -h * v, 0, rail.elevation_deg, 90]
            )
        ]
        rates = [abs(f["velocities/" + axis + "-rad_sec"]) for axis in "pqr"]
        if (
            not all(math.isfinite(x) for x in error + rates)
            or max(error + rates) > 1e-4
        ):
            raise RuntimeError(f"release discontinuity {error}")
        last = exit_s
        saved = 0.0
        peak = 0.0
        with output.open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(
                "time_s vehicle mode pos_n_m pos_e_m pos_d_m vn_mps ve_mps vd_mps roll_deg pitch_deg yaw_deg throttle on_ground armed act0 act1 act2 act3 rail_m rail_accel_mps2".split()
                + (
                    "thrust_n alpha_deg beta_deg cl cd alt_rel_m".split()
                    if pilot
                    else []
                )
            )
            duration = 240 if landing else (180 if pilot else 5)
            for tick in range(math.ceil((exit_s + duration) / dt) + 1):
                t = tick * dt
                distance, speed, accel = motion(t)
                if t < exit_s:
                    mode = "LOCKED" if t < rail.release_s else "RAIL"
                    state = [
                        0,
                        c * distance,
                        -rail.cg_height_m - h * distance,
                        0,
                        c * speed,
                        -h * speed,
                        0,
                        rail.elevation_deg,
                        90,
                    ]
                else:
                    mode = "GLIDE"
                    accel = 0.0
                    if t - last > 1e-10:
                        if pilot:
                            pilot.advance(f, last, t - last, cfg.get("fw_substeps", 1))
                            mode = pilot.phase
                        else:
                            f.set_dt(t - last)
                            if not f.run():
                                raise RuntimeError("JSBSim step failed")
                    last = t
                    state = free()
                    if pilot and (
                        -state[2] < (0.025 if landing else 0.18)
                        or abs(state[6]) > 65 or abs(state[7]) > 50
                    ):
                        raise RuntimeError(f"Flight envelope departed at {t}: {state}")
                    if not pilot and -state[2] < 0.18:
                        break  # No belly-contact model for the unpowered glider.
                if not all(map(math.isfinite, state)):
                    raise RuntimeError("non-finite state")
                peak = max(peak, -state[2])
                saved = t
                if sitl:
                    sitl.observe(t, state, accel, f if t >= exit_s else None)
                    if landing and t >= exit_s:
                        mode = sitl.phase
                writer.writerow(
                    [
                        t,
                        cfg["vehicles"][0]["name"],
                        mode,
                        *state,
                        pilot.act[0] if pilot else 0,
                        int(landing and sitl.on_ground),
                        int(sitl.link.armed if landing else t >= rail.release_s),
                        *(pilot.act if pilot else [0] * 4),
                        distance,
                        accel,
                        *(pilot.data + [-state[2]] if pilot else []),
                    ]
                )
                if pilot and (sitl.complete if sitl else pilot.angle >= math.tau):
                    break
        if pilot and not (sitl.complete if sitl else pilot.angle >= math.tau):
            raise RuntimeError("Landing incomplete" if landing else "Orbit incomplete")
        return dict(
            **(
                dict(
                    cruise_s=pilot.cruise,
                    orbit_s=pilot.turn,
                    turn_deg=math.degrees(pilot.angle),
                )
                if pilot
                else {}
            ),
            mass_kg=mass,
            exit_s=exit_s,
            exit_speed_mps=v,
            exit_height_m=alt,
            exit_state=boundary,
            position_error_m=max(error[:3]),
            velocity_error_mps=max(error[3:6]),
            attitude_error_deg=max(error[6:]),
            rate_error_rad_s=max(rates),
            peak_m=peak,
            end_s=saved,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "logs/rail")
    parser.add_argument("--config", type=Path, default=ROOT / "config/rail.json")
    parser.add_argument(
        "--viewer", type=Path, help="launch the native renderer after integration"
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    track = args.out.resolve() / "flight.csv"
    report = simulate(json.loads(args.config.read_text()), track)
    data = json.dumps(report, indent=2)
    print(data)
    (args.out / "release.json").write_text(data)
    if args.viewer:
        if "KESTREL_FRAMES" in os.environ:
            start = float(os.environ["KESTREL_START_SEC"])
            step = float(os.environ["KESTREL_FRAME_STEP"])
            count = int(os.environ["KESTREL_FRAME_COUNT"])
            if not (
                step >= 0.004
                and count > 0
                and 0 <= start
                and start + (count - 1) * step <= report["end_s"] + 1e-9
            ):
                parser.error(
                    "Native export must be within the computed flight at 250 Hz"
                )
        subprocess.run(
            [str(args.viewer.resolve())],
            check=True,
            cwd=ROOT,
            env=dict(
                os.environ,
                KESTREL_RAIL="1",
                KESTREL_SIM_CONFIG=str(args.config.resolve()),
                KESTREL_REPLAY_CSV=str(track),
            ),
        )
