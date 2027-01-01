"""Kestrel-E: still-air force/moment model for JSBSim, SI units and body FRD."""

import math
from pathlib import Path
import fw_aero


def clip(x, lo, hi):
    return min(hi, max(lo, x))


def validate(p):
    for k, v in p.items():
        if not math.isfinite(v) or (k != "cm_alpha" and v <= 0):
            raise ValueError(k)
    if not (
        -3 <= p["cm_alpha"] < 0
        and 0 < p["efficiency"] <= 1
        and 10 <= p["speed_mps"] <= 35
        and 10 <= p["bank_deg"] <= 40
        and 20 <= p["altitude_m"] <= 100
        and p["cl0"] < p["cl_max"]
        and p["throw_deg"] <= 40
    ):
        raise ValueError("Outside powered experiment envelope")
    inertia = [p[k] for k in ("ixx", "iyy", "izz")]
    if 2 * max(inertia) > sum(inertia) + 1e-8:
        raise ValueError("Invalid principal inertia")
    if p["mass_kg"] * 9.81 > 0.85 * 0.5 * 1.2 * p["speed_mps"] ** 2 * p["area_m2"] * p[
        "cl_max"
    ] * math.cos(math.radians(p["bank_deg"])):
        raise ValueError("Insufficient lift margin")


def belly_contacts(span):
    """Virtual skids and strike points in JSBSim structural axes (aft, right, up)."""
    # The field is level at the rail datum. Compliance and dry grass friction
    # are simulation assumptions, not calibrated airframe or soil data.
    points = [(x, y, -0.085) for x in (-0.22, 0.19) for y in (-0.05, 0.05)]
    points += [(0.79, 0, 0.033), (0.06, -span / 2, 0.11), (0.06, span / 2, 0.11)]
    return "".join(
        f'''<contact type="STRUCTURE" name="skid{i}">
          <location unit="M"><x>{x}</x><y>{y}</y><z>{z}</z></location>
          <static_friction>0.55</static_friction><dynamic_friction>0.38</dynamic_friction>
          <spring_coeff unit="N/M">3000</spring_coeff>
          <damping_coeff unit="N/M/SEC">75</damping_coeff>
        </contact>''' for i, (x, y, z) in enumerate(points)
    )


def aircraft(folder, p, *, belly=False):
    validate(p)
    directory = Path(folder) / "KestrelE"
    directory.mkdir()
    cg = '<location name="CG" unit="M"><x>0</x><y>0</y><z>0</z></location>'
    inertia = "".join(f'<{k} unit="KG*M2">{p[k]}</{k}>' for k in ("ixx", "iyy", "izz"))
    loads = ""
    for axis in "xyz":
        direction = (
            "<direction>"
            + "".join(f"<{a}>{int(a==axis)}</{a}>" for a in "xyz")
            + "</direction>"
        )
        loads += f'<force name="f{axis}" frame="BODY">{cg}{direction}</force><moment name="m{axis}" frame="BODY">{direction}</moment>'
    (directory / "KestrelE.xml").write_text(
        f"""<fdm_config name="KestrelE" version="2.0" release="ALPHA">
    <metrics><wingarea unit="M2">{p['area_m2']}</wingarea><wingspan unit="M">{p['span_m']}</wingspan>
    <chord unit="M">{p['area_m2']/p['span_m']}</chord></metrics>
    <mass_balance><emptywt unit="KG">{p['mass_kg']}</emptywt>{cg}{inertia}</mass_balance>
    <ground_reactions>{belly_contacts(p['span_m']) if belly else ''}</ground_reactions>
    <external_reactions>{loads}</external_reactions><aerodynamics/></fdm_config>"""
    )
    import jsbsim
    f = jsbsim.FGFDMExec(str(Path(jsbsim.__file__).parent))
    f.set_debug_level(0)
    f.set_aircraft_path(str(folder))
    if not f.load_model("KestrelE"):
        raise RuntimeError("JSBSim load failed")
    return f


class Pilot:
    def __init__(self, p, model="linear"):
        self.model = model
        self.table = None
        self.external = None
        self.p = p
        self.act = [0.0] * 4
        self.integral = 0.0
        self.angle = 0.0
        self.last_yaw = math.pi / 2
        self.cruise = None
        self.turn = None
        self.phase = "CLIMB"
        self.data = [0.0] * 5

    def advance(self, f, t, interval, substeps=1):
        """Advance one output interval, holding external targets across all substeps."""
        if type(substeps) is not int or substeps not in (1, 2, 4, 8):
            raise ValueError("substeps must be 1, 2, 4 or 8")
        dt = interval / substeps
        f.set_dt(dt)
        for i in range(substeps):
            self.step(f, t + i * dt, dt)
            if not f.run():
                raise RuntimeError("JSBSim step failed")

    def step(self, f, t, dt):
        p = self.p
        u, v, w = [f["velocities/" + a + "-fps"] * 0.3048 for a in "uvw"]
        roll, pitch, yaw = [
            f["attitude/" + k + "-rad"] for k in ["phi", "theta", "psi"]
        ]
        P, Q, R = [f["velocities/" + a + "-rad_sec"] for a in "pqr"]
        height = f["position/h-agl-ft"] * 0.3048
        speed = max(math.hypot(u, v, w), 0.01)
        alpha = math.atan2(w, u)
        beta = math.asin(clip(v / speed, -1, 1))
        rho = f["atmosphere/rho-slugs_ft3"] * 515.3788
        qs = 0.5 * rho * speed**2 * p["area_m2"]
        b = p["span_m"]
        c = p["area_m2"] / b
        available = min(
            p["max_thrust_n"] * rho / 1.225, p["power_w"] * p["efficiency"] / speed
        )
        limit = math.radians(p["throw_deg"])
        if self.external is not None:
            commands = self.external
        else:
            dh = p["altitude_m"] - height
            if (
                self.cruise is None
                and abs(dh) < 0.7
                and abs(f["velocities/v-down-fps"] * 0.3048) < 0.55
            ):
                self.cruise = t
                self.phase = "CRUISE"
            if self.cruise is not None and t - self.cruise >= 12:
                if self.turn is None:
                    self.turn = t
                    self.phase = "ORBIT"
                self.angle += math.remainder(yaw - self.last_yaw, math.tau)
            self.last_yaw = yaw
            bank = math.radians(p["bank_deg"]) if self.turn is not None else 0.0
            gamma = math.asin(clip(dh * 0.48, -3.5, 3.5) / max(speed, 12))
            load = p["mass_kg"] * 9.80665 / max(0.6, math.cos(roll))
            alpha_ref = clip((load / max(qs, 1) - p["cl0"]) / p["cla"], -0.09, 0.21)
            drag_ref = p["cd0"] + p["induced"] * (load / max(qs, 1)) ** 2
            if self.model == "nonlinear":
                if self.table is None:
                    self.table = fw_aero.feedforward_table(p)
                alpha_ref, drag_ref = fw_aero.feedforward(self.table, load / max(qs, 1))
            yaw_rate = 9.81 * math.sin(roll) / speed
            deviation = p["speed_mps"] - speed
            self.integral = clip(self.integral + dt * deviation, -6, 6)
            desired = (
                qs * drag_ref
                + p["mass_kg"] * 9.81 * math.sin(gamma)
                + 4 * deviation
                + 0.9 * self.integral
            )
            commands = [
                clip(desired / available, 0.0, 1.0),
                clip((0.22 * (bank - roll) - 0.072 * P) / limit, -1, 1),
                clip(
                    (
                        -p["cm_alpha"] * alpha_ref / p["cm_e"]
                        + 1.25 * (gamma + alpha_ref - pitch)
                        - 0.15 * (Q - yaw_rate * math.tan(roll))
                    )
                    / limit,
                    -1,
                    1,
                ),
                clip((0.35 * (yaw_rate - R) + 0.2 * beta) / limit, -1, 1),
            ]
        for i, target in enumerate(commands):
            self.act[i] += (target - self.act[i]) * (
                -math.expm1(-dt / p["servo_tau_s" if i else "motor_tau_s"])
            )
        power, ail, ele, rud = self.act
        thrust = power * available
        da, de, dr = [x * limit for x in (ail, ele, rud)]
        cl, cd, cm = fw_aero.coefficients(p, self.model, alpha, de)
        cd += 0.12 * beta**2 + 0.035 * (da * da + dr * dr)
        lift, drag = qs * cl, qs * cd
        side = qs * (-0.65 * beta - 0.17 * dr)
        sa, ca = math.sin(alpha), math.cos(alpha)
        sb, cb = math.sin(beta), math.cos(beta)
        axial = -drag * cb - side * sb
        forces = [
            thrust + ca * axial + sa * lift,
            side * cb - drag * sb,
            sa * axial - ca * lift,
        ]
        moments = [
            qs * b * (-0.065 * beta - 0.5 * P * b / (2 * speed) + p["cl_a"] * da),
            qs * c * (cm - 10 * Q * c / (2 * speed)),
            qs * b * (0.1 * beta - 0.22 * R * b / (2 * speed) + p["cn_r"] * dr),
        ]
        for i, a in enumerate("xyz"):
            f[f"external_reactions/f{a}/magnitude"] = forces[i] / 4.44822161526
            f[f"external_reactions/m{a}/magnitude-lbsft"] = moments[i] / 1.355817948
        self.data = [thrust, math.degrees(alpha), math.degrees(beta), cl, cd]
