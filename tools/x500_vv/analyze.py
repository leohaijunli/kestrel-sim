"""Verify and re-score recorded evidence, with no simulators or compilers installed."""

import argparse
from importlib.metadata import version
import platform
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from common import HERE, COMMAND, MODEL_HASHES, TIME, digest, load, load_plan, pair, save, write_rows

CHANNELS = {
    "thrust": ("总推力", "N"), "reaction": ("净反扭矩", "N·m"),
    "fx": ("前向桨盘阻力", "N"), "fy": ("侧向桨盘阻力", "N"),
    "mx": ("滚转外力矩", "N·m"), "my": ("俯仰外力矩", "N·m"), "mz": ("偏航外力矩", "N·m"),
    "p": ("滚转角速度", "rad/s"), "q": ("俯仰角速度", "rad/s"), "r": ("偏航角速度", "rad/s"),
    "dp": ("滚转角加速度", "rad/s²"), "dq": ("俯仰角加速度", "rad/s²"), "dr": ("偏航角加速度", "rad/s²"),
    "roll_deg": ("滚转角", "°"), "pitch_deg": ("俯仰角", "°"), "yaw_deg": ("航向角", "°"),
    "vn": ("北向速度", "m/s"), "ve": ("东向速度", "m/s"), "vz": ("爬升速度", "m/s"),
    "an": ("北向加速度", "m/s²"), "ae": ("东向加速度", "m/s²"), "az": ("向上加速度", "m/s²"),
    "dh": ("高度变化", "m"),
}
for i in range(4):
    CHANNELS[f"w{i}"] = (f"M{i+1} 转速", "rad/s")
    CHANNELS[f"t{i}"] = (f"M{i+1} 推力", "N")

PLOTS = {
    "D01": ["thrust", "reaction"], "D02": ["w0", "thrust"],
    "D03": ["az", "vz", "dh"], "D04": ["p", "dp", "mx", "roll_deg"],
    "D05": ["q", "dq", "my", "pitch_deg"], "D06": ["r", "dr", "mz", "yaw_deg"],
    "D07": ["vn", "an", "fx", "pitch_deg"], "D08": ["ve", "ae", "fy", "vn"],
}


EXTENDED = {
    "D09": ["p","q","r","dq"], "D10": ["q","p","r","dp"],
    "D11": ["p","dp","mx"], "D12": ["p","q","dp","dq"],
    "D13": ["fy","ve","p"], "D14": ["w0","thrust"],
    "D15": ["r","dr","thrust","energy","work"],
}


def verify(out):
    manifest = load(out / "manifest.json")
    raw = out / "raw"
    hashes = {p.relative_to(raw).as_posix(): digest(p) for p in raw.rglob("*") if p.is_file()}
    listed = manifest["raw_sha256"]
    bad = [p for p in hashes.keys() | listed.keys() if hashes.get(p) != listed.get(p)]
    if bad or hashes.get("plan.json") != manifest["plan_sha256"]:
        raise ValueError(f"Raw evidence changed or missing: {bad or ['plan.json']}")
    plan, audit = load_plan(raw / "plan.json"), load(raw / "alignment.json")
    expected = set(PLOTS) | (set(EXTENDED) if plan["version"] == "0.2.2" else set())
    if set(plan["cases"]) != expected or set(manifest["cases"]) != expected:
        raise ValueError("Expected the complete 250 Hz V&V 0.2 plan")
    if (not audit["pinned"] or audit["revision"] != manifest["model_revision"]
            or audit["matched"] != len(audit["checks"]) or audit["matched"] != (49 if plan["version"] == "0.2" else 57)
            or not all(row["match"] for row in audit["checks"].values())
            or audit["sha256"] != MODEL_HASHES
            or any(hashes.get("models_snapshot/"+name) != sha for name, sha in MODEL_HASHES.items())):
        raise ValueError("Model preflight failed")
    sim, physics = (manifest["packages"][key] for key in ("gz-sim8", "gz-physics7"))
    if manifest["jsbsim"] != "1.3.3" or not sim.startswith("8.") or manifest["engine"] != "gz-physics-dartsim-plugin":
        raise ValueError("Unexpected simulation backend")
    for prefix, number in (("libgz-sim8.so.", sim), ("libgz-sim8-physics-system.so.", sim),
                           ("libgz-sim8-multicopter-motor-model-system.so.", sim),
                           ("libgz-physics7.so.", physics), ("libgz-physics7-dartsim-plugin.so.", physics),
                           ("libdart.so.", manifest["dart"])):
        matches = [lib for lib in manifest["loaded_sha256"] if lib.startswith(prefix)]
        if matches != [prefix + number]:
            raise ValueError(f"Missing or inconsistent runtime version evidence for {prefix}")
    return manifest, plan, audit


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def stats(k, g, time):
    e = k - g
    idx = np.argmax(abs(e))
    span = float(np.ptp(g))
    return dict(n=len(e), first_s=float(time[0]), last_s=float(time[-1]),
                k_min=float(min(k)), k_max=float(max(k)), g_min=float(min(g)), g_max=float(max(g)),
                k_end=float(k[-1]), g_end=float(g[-1]), bias=float(e.mean()), mae=float(abs(e).mean()),
                rmse=rms(e), p95=float(np.percentile(abs(e), 95)), peak=float(abs(e[idx])),
                peak_s=float(time[idx]), k_at_peak=float(k[idx]), g_at_peak=float(g[idx]),
                g_span=span, nrmse_pct=100*rms(e)/span if span > 1e-8 else None)


def derive(d, plan, case):
    d["dh"], d["vz"] = d["h"] - plan["height_m"], -d["vd"]
    for key in ("roll", "pitch", "yaw"):
        d[key + "_deg"] = np.rad2deg(np.unwrap(d[key]))
    for name, key in zip(("dp", "dq", "dr", "an", "ae", "az"), ("p", "q", "r", "vn", "ve", "vz")):
        d[name] = np.diff(d[key], prepend=case.get(key, 0)) / plan["dt_s"]


def relative(k, g):
    if abs(g) < 1e-10:
        raise ValueError("Unexcited reference: cannot compute relative error")
    return 100 * abs(float(k - g) / float(g))


def gate(label, value, limit, unit="%"):
    if value is None or not np.isfinite(value) or not np.isfinite(limit) or limit < 0:
        raise ValueError(f"Invalid reference excitation or limit for {label}")
    return dict(metric=label, value=float(value), limit=float(limit), unit=unit, passed=bool(value <= limit))


def static_test(plan, case, k, g):
    tail = plan["metrics"]["static_tail_ticks"]
    rows, gates = [], []
    stop = 0
    for ticks, *u in case["segments"]:
        stop += ticks
        active = [i for i, w in enumerate(u) if w]
        if not active:
            continue
        if ticks < tail:
            raise ValueError("Static plateau shorter than evaluation window")
        name = f"M{active[0]+1}" if len(active) == 1 else "all"
        for key in ["thrust", *(f"t{i}" for i in active), "reaction"]:
            a, b = [float(d[key][stop-tail:stop].mean()) for d in (k, g)]
            error = None if key == "reaction" and len(active) > 1 else relative(a, b)
            rows.append(dict(motor=name, rad_s=max(u), channel=key, unit=CHANNELS[key][1],
                             first_step=stop-tail+1, last_step=stop, kestrel=a, gazebo=b,
                             difference=a-b, relative_pct=error))
            if key != "reaction":
                gates.append(gate(f"{name}/{max(u)}/{key}", error, plan["limits"]["static_thrust_pct"]))
            elif len(active) == 1:
                if "reaction_pct" in plan["limits"]:
                    gates.append(gate(f"{name}/reaction", relative(abs(a), abs(b)), plan["limits"]["reaction_pct"]))
                expected = 1 if active[0] < 2 else -1
                wrong = int(a*expected <= 0 or b*expected <= 0)
                gates.append(gate(f"{name}/reaction_sign_errors", wrong, 0, "count"))
    return rows, gates


def crossing(samples, start, end, fraction, dt_ms):
    """First crossing, measured from the command edge (samples[0] is pre-step)."""
    if abs(start - end) < 1e-9:
        raise ValueError("Zero step amplitude")
    y = (samples - start) / (end - start)
    hits = np.flatnonzero(y >= fraction)
    if not len(hits) or hits[0] == 0:
        raise ValueError(f"Cannot bracket {fraction:.0%} crossing")
    i = hits[0]
    return float((i - 1 + (fraction - y[i-1]) / (y[i] - y[i-1])) * dt_ms)


def motor_test(plan, case, k, g):
    dt = 1000 * plan["dt_s"]
    rows, gates = [], []
    segments = case["segments"]
    edges = np.cumsum([s[0] for s in segments])
    lo, hi = plan["metrics"]["step_crossings"]
    tail = plan["metrics"]["static_tail_ticks"]
    for index, direction in ((2, "rise"), (3, "fall")):
        edge, stop = edges[index-1:index+1]
        for motor in range(4):
            key = f"w{motor}"
            start, end = (segments[j][motor+1] for j in (index-1, index))
            row = dict(direction=direction, motor=f"M{motor+1}", start_rad_s=start, end_rad_s=end,
                       edge_s=float(edge * plan["dt_s"]))
            for prefix, d in (("k", k), ("g", g)):
                speed = d[key][edge-1:stop]
                t1, t2 = (crossing(speed, start, end, x, dt) for x in (lo, hi))
                row[f"{prefix}_10_ms"], row[f"{prefix}_90_ms"] = t1, t2
                row[f"{prefix}_duration_ms"] = t2 - t1
                thrust = d[f"t{motor}"]
                row[f"{prefix}_thrust50_ms"] = crossing(thrust[edge-1:stop], thrust[edge-tail:edge].mean(),
                                                          thrust[stop-tail:stop].mean(), .5, dt)
            row["diff_ms"] = row["k_duration_ms"] - row["g_duration_ms"]
            row["thrust50_diff_ms"] = row["k_thrust50_ms"] - row["g_thrust50_ms"]
            row["limit_ms"] = max(dt * plan["limits"]["motor_time_min_ticks"],
                                  row["g_duration_ms"] * plan["limits"]["motor_time_pct"] / 100)
            gates.append(gate(f"{direction}/M{motor+1}", abs(row["diff_ms"]), row["limit_ms"], "ms"))
            if "thrust50_ms" in plan["limits"]:
                gates.append(gate(f"{direction}/M{motor+1}/thrust50", abs(row["thrust50_diff_ms"]),
                                  plan["limits"]["thrust50_ms"], "ms"))
            rows.append(row)
    return rows, gates


def yaw_edges(plan, case, k, g):
    """Index by command edges, never by peaks detected in the response."""
    limits = plan["limits"]
    width = limits["yaw_window_ticks"]
    gates = []
    segments = case["segments"]
    for j, edge in enumerate(np.cumsum([s[0] for s in segments])[:-1], 1):
        if edge < case["score_after_tick"]:
            continue
        part = slice(edge, edge + width)
        peak = max(abs(k["dr"][part] - g["dr"][part]))
        gates.append(gate(f"edge{edge+1}/peak", peak, limits["yaw_edge_peak_rad_s2"], "rad/s²"))
        def differential(s):
            return s[1]+s[2]-s[3]-s[4]
        sign = np.sign(differential(segments[j]))
        if sign * differential(segments[j-1]) >= 0:
            continue
        def zero(d):
            values = d["dr"][edge-1:edge+width] * sign
            for i, (a, b) in enumerate(zip(values, values[1:])):
                if a < 0 <= b:
                    return (i - a/(b-a))*1000*plan["dt_s"]
            return None
        tk, tg = zero(k), zero(g)
        if tg is None:
            raise ValueError("Missing reference yaw reversal")
        gates.append(gate(f"edge{edge+1}/zero_found", int(tk is None), 0, "count"))
        if tk is not None:
            gates.append(gate(f"edge{edge+1}/zero", abs(tk-tg), limits["yaw_zero_ms"], "ms"))
    return gates


def deceleration(plan, key, k, g):
    first, last = plan["metrics"]["deceleration_ticks"]
    speed, drag = ("vn", "fx") if key == "D07" else ("ve", "fy")
    duration = (last-first)*plan["dt_s"]
    data = {}
    for prefix, d in (("k", k), ("g", g)):
        v = d[speed]
        data[f"{prefix}_decel"] = float((v[first-1] - v[last-1]) / duration)
        data[f"{prefix}_drag"] = float(d[drag][first:last].mean())
    if data["g_decel"] <= 0:
        raise ValueError("Expected positive reference deceleration")
    data["decel_pct"] = relative(data["k_decel"], data["g_decel"])
    data["drag_pct"] = relative(data["k_drag"], data["g_drag"])
    return data, [gate("mean_deceleration", data["decel_pct"], plan["limits"]["horizontal_deceleration_pct"])]


def horizontal_balance(plan, name, pair_data, masses):
    """Project measured body loads onto the initial direction for diagnosis only."""
    first, last = plan["metrics"]["deceleration_ticks"]
    result = {}
    for side, d, mass in zip(("k", "g"), pair_data, masses):
        # JSBSim records the end-of-step attitude associated with the current
        # force. DART's external world force was applied at the start pose.
        roll, pitch, yaw = (d[ch] if side == "k" else np.r_[0., d[ch][:-1]]
                            for ch in ("roll", "pitch", "yaw"))
        s, c = np.sin, np.cos
        if name == "D07":
            u, v, axis = c(yaw), -s(yaw), "an"
        else:
            u, v, axis = s(yaw), c(yaw), "ae"
        drag = (u*c(pitch)*d["fx"] + (u*s(pitch)*s(roll)+v*c(roll))*d["fy"]) / mass
        lift = -(u*s(pitch)*c(roll)-v*s(roll))*d["thrust"] / mass
        if side == "k":
            # AB2 velocity increment uses the previous two acceleration records.
            drag, lift = (np.r_[0., 1.5*x[:-1] - .5*np.r_[0., x[:-2]]] for x in (drag, lift))
        for key, a in (("disc", drag), ("tilt", lift), ("remainder", d[axis]-drag-lift)):
            result[f"{side}_{key}_decel"] = -float(a[first:last].mean())
    return result


def coupling_balance(plan, name, pair_data, hub_height, rolling_arm):
    """Cross-axis moments for symmetric four-rotor commands, in FRD about the CG."""
    first, last = plan["metrics"]["deceleration_ticks"]
    result = {}
    for side, d in zip(("k", "g"), pair_data):
        # With equal thrusts, Mx = h Fy + l Fx and My = -h Fx + l Fy.
        # The second terms come from the rolling-moment model, l = c_roll / c_drag.
        moment, lever, rolling = ((d["mx"], hub_height*d["fy"], rolling_arm*d["fx"])
                                  if name == "D07" else (d["my"], -hub_height*d["fx"], rolling_arm*d["fy"]))
        for label, values in (("lever", lever), ("rolling", rolling), ("total", moment)):
            result[f"{side}_{label}_nm"] = float(np.mean(values[first:last]))
        result[f"{side}_residual_rms_nm"] = rms((moment-lever-rolling)[first:last])
    return result


def vertical_balance(dt, k, g, masses, dest):
    """Split the height difference using the actual discrete velocity increments."""
    k_gravity, g_gravity = [float(d["vd"][19] / (20*dt)) for d in (k, g)]
    prev = np.r_[0., k["thrust"][:-1]]
    k_acc = (prev + .5*np.diff(prev, prepend=0))/masses[0]  # AB2, previous two steps
    g_acc = g["thrust"]/masses[1]
    # Both accelerations are projected vertically, ignoring tiny tilts and Earth terms.
    def integrate(a):
        return np.cumsum(np.cumsum(a))*dt**2

    thrust = integrate(k_acc - g_acc)
    gravity = integrate(np.full(len(prev), g_gravity-k_gravity))
    summed = np.cumsum(k["vz"]-g["vz"])*dt
    measured = k["dh"] - g["dh"]
    position = measured - summed
    remainder = summed - thrust - gravity
    np.savetxt(dest / "vertical_balance.csv", np.column_stack((g["time_s"], measured, thrust, gravity,
               position, remainder)), delimiter=",", comments="",
               header="time_s,error_h_m,thrust_and_rate_integration_m,gravity_m,position_update_m,remainder_m")
    return dict(k_freefall=k_gravity, g_freefall=g_gravity,
                k_ab2_rms=rms(k["az"] + k_gravity - k_acc), g_euler_rms=rms(g["az"] + g_gravity - g_acc),
                final_thrust_m=float(thrust[-1]), final_gravity_m=float(gravity[-1]),
                final_position_m=float(position[-1]), final_remainder_m=float(remainder[-1]),
                final_error_m=float(measured[-1]))


def tilt_balance(dt, start, name, pair_data, initial, rotors, dest):
    """Reconstruct roll/pitch with and without the rotors' changing transverse inertia.

    D04 and D05 have counter-rotating pairs with equal speeds. The net spin
    and product of inertia then cancel. Record both to check the assumption.
    """
    k, g = pair_data
    axis = 0 if name == "D04" else 1
    key = ("dp", "dq")[axis]
    # DART updates the joint angle with the end-of-step velocity. The moment
    # balance uses the resulting state at the beginning of the next step.
    def before(x):
        return np.r_[0., x[:-1]]

    delta, rate, ixy, spin = np.zeros((4, len(g[key])))
    for idx, direction, slowdown, ix, iy, iz in rotors:
        speed = before(direction*g[f"w{idx}"]/slowdown)
        angle = np.cumsum(speed)*dt
        delta += (iy-ix)*np.sin(angle)**2
        rate += (iy-ix)*np.sin(2*angle)*speed
        ixy -= .5*(iy-ix)*np.sin(2*angle)
        spin += iz*speed
    change = np.array([1., -1., 0.])
    inertia = initial + delta[:, None]*change
    dot_inertia = rate[:, None]*change
    omega = np.column_stack([before(g[c]) for c in ("p", "q", "r")])
    moment = g[("mx", "my")[axis]]
    fixed = (moment - np.cross(omega, initial*omega)[:, axis])/initial[axis]
    moving = (moment - np.cross(omega, inertia*omega)[:, axis]
              - (dot_inertia*omega)[:, axis])/inertia[:, axis]
    observed = k[key] - g[key]
    estimated = fixed - moving
    residual = observed - estimated
    np.savetxt(dest / f"{name}_inertia.csv", np.column_stack((g["time_s"], inertia[:, axis],
               dot_inertia[:, axis], ixy, spin, fixed, moving, g[key], observed, estimated, residual)),
               delimiter=",", comments="", header="time_s,I_kg_m2,dI_dt_kg_m2_s,Ixy_kg_m2,spin_kg_m2_s,"
               "fixed_rad_s2,moving_rad_s2,observed_g_rad_s2,error_rad_s2,estimate_rad_s2,residual_rad_s2")
    return dict(g_fixed_rms=rms((fixed-g[key])[start:]), g_moving_rms=rms((moving-g[key])[start:]),
                unexplained_rms=rms(residual[start:]), observed_rms=rms(observed[start:]),
                max_abs_ixy=float(max(abs(ixy))), max_abs_spin=float(max(abs(spin))))


def physics_diagnostics(raw, plan, audit, pairs, dest):
    """Supporting calculations only. Never adjust the traces used by the gates."""
    dt = plan["dt_s"]
    ic = load(raw / "D03/jsbsim_ic.json")
    slugs_to_kg = 4.4482216152605 / .3048
    mass = ic["inertia/mass-slugs"] * slugs_to_kg
    inertia = {a: ic[f"inertia/i{a}-slugs_ft2"] * slugs_to_kg * .3048**2 for a in
               ("xx", "yy", "zz", "xy", "xz", "yz")}
    m_g = audit["checks"]["mass_kg"]["gazebo"]
    initial = np.array([audit["checks"][key]["gazebo"] for key in ("Ixx", "Iyy", "Izz")])
    izz_g = initial[2]
    sdf = raw / "models_snapshot/models"
    quad = ET.parse(sdf / "x500/model.sdf").findall("model/plugin[motorNumber]")
    base = ET.parse(sdf / "x500_base/model.sdf").find("model")
    k, g = pairs["D02"]
    motors = dict(one_tick_thrust_rmse=rms(k["thrust"][:-1] - g["thrust"][1:]),
                  one_tick_thrust_peak=float(max(abs(k["thrust"][:-1] - g["thrust"][1:]))),
                  k_force_residual=0., g_force_residual=0.)
    for motor in quad:
        i = motor.findtext("motorNumber")
        coefficient = float(motor.findtext("motorConstant"))
        for prefix, d, speed in (("k", k, k[f"w{i}"]), ("g", g, np.r_[0, g[f"w{i}"][:-1]])):
            label = prefix + "_force_residual"
            motors[label] = max(motors[label], float(max(abs(d[f"t{i}"] - coefficient * speed**2))))

    vertical = vertical_balance(dt, *pairs["D03"], (mass, m_g), dest)
    rotors = []
    for motor in quad:
        idx = motor.findtext("motorNumber")
        link = base.find(f"link[@name='{motor.findtext('linkName')}']")
        direction = -1 if motor.findtext("turningDirection") == "ccw" else 1  # FRD
        slowed = float(motor.findtext("rotorVelocitySlowdownSim"))
        principal = [float(link.findtext(f"inertial/inertia/i{a}{a}")) for a in "xyz"]
        rotors.append((idx, direction, slowed, *principal))
    tilt = {name: tilt_balance(dt, plan["cases"][name]["score_after_tick"], name, pairs[name],
                               initial, rotors, dest) for name in ("D04", "D05")}

    k, g = pairs["D06"]
    # For pure yaw the total angular momentum is Izz*r plus the signed
    # relative spin of the four DART joints (in FRD the ccw sign is negative).
    spin_reaction = np.zeros(len(g["r"]))
    for idx, direction, slowed, _, _, inertia_r in rotors:
        spin_reaction -= direction * inertia_r / slowed * np.diff(g[f"w{idx}"], prepend=0) / dt
    k_spin = np.zeros_like(spin_reaction)
    for idx, direction, slowed, _, _, inertia_r in rotors:
        k_spin -= direction * inertia_r / slowed * np.diff(k[f"w{idx}"], prepend=0) / dt
    g_balance = izz_g * g["dr"] - g["mz"]
    k_balance = inertia["zz"] * k["dr"] - np.r_[0., k["mz"][:-1]]
    case = plan["cases"]["D06"]
    start = case["score_after_tick"]
    edges = np.cumsum([s[0] for s in case["segments"]])
    window = np.zeros(len(g["r"]), bool)
    for edge in edges[1:-1]:
        window[edge:edge+6] = True
    err2 = (k["dr"] - g["dr"])**2
    share = float(100*err2[window].sum()/err2[start:].sum()) if err2[start:].sum() else 0.
    yaw = dict(k_izz=inertia["zz"], g_izz=izz_g, g_residual_rms=rms(g_balance[start:]),
               g_spin_corrected_rms=rms((g_balance - spin_reaction)[start:]),
               error_without_spin_rms=rms((k["dr"]-g["dr"]+spin_reaction/izz_g)[start:]),
               k_spin_corrected_rms=rms((k_balance-k_spin)[start:]),
               k_previous_moment_rms=rms(k_balance[start:]), edge_energy_pct=share,
               edge_steps=int(window.sum()), relative_rms_pct=100*rms((k["dr"]-g["dr"])[start:])/rms(g["dr"][start:]),
               max_spin_nm=float(max(abs(spin_reaction))),
               reversal=[dict(time_s=float(g["time_s"][i]), k_dr=float(k["dr"][i]), g_dr=float(g["dr"][i]),
                              g_spin=float(spin_reaction[i]), g_mz=float(g["mz"][i]),
                              k_prev_mz=float(k["mz"][i-1])) for i in range(edges[2]-1, edges[2]+5)])
    np.savetxt(dest / "yaw_balance.csv", np.column_stack([g["time_s"], g_balance, spin_reaction,
               g_balance - spin_reaction, k_balance, k_spin, k_balance-k_spin]), delimiter=",", comments="",
               header="time_s,g_izz_dr_minus_mz_Nm,g_spin_reaction_Nm,g_remainder_Nm,k_izz_dr_minus_prev_mz_Nm,k_spin_Nm,k_remainder_Nm")
    horizontal = {key: horizontal_balance(plan, key, pairs[key], (mass, m_g)) for key in ("D07", "D08")}
    hub = -audit["checks"]["M1.z_FRD"]["gazebo"]
    arm = audit["checks"]["M1.rolling"]["gazebo"]/audit["checks"]["M1.drag"]["gazebo"]
    coupling = {key: coupling_balance(plan, key, pairs[key], hub, arm) for key in ("D07", "D08")}
    moments = {}
    for name, key in (("D04", "mx"), ("D05", "my"), ("D06", "mz")):
        start = plan["cases"][name]["score_after_tick"]
        left, right = pairs[name]
        moments[name] = rms(left[key][start-1:-1] - right[key][start:])
    return dict(motors=motors, vertical=vertical, tilt=tilt, yaw=yaw, horizontal=horizontal,
                coupling=coupling, hub_height_m=hub, rolling_arm_m=arm,
                moment_one_tick_rmse=moments,
                k_mass_kg=mass, k_inertia_kg_m2=inertia, k_izz_slug_ft2=ic["inertia/izz-slugs_ft2"],
                k_rho_kg_m3=ic["atmosphere/rho-slugs_ft3"] * slugs_to_kg / .3048**3)


def check_repeat(manifest, repeat):
    alternate, plan, _ = verify(repeat)
    if alternate["plan_sha256"] != manifest["plan_sha256"]:
        raise ValueError("Cannot compare different plans")
    for name, case in plan["cases"].items():
        k, _, _ = pair(repeat / "raw" / name, plan, case)
        if alternate["cases"][name]["steps"] != len(k["step"]):
            raise ValueError(f"{name}: repeat manifest length mismatch")
    same = {name: alternate["raw_sha256"].get(name) == value for name, value in manifest["raw_sha256"].items()
            if name.endswith(".csv")}
    return dict(packages=alternate["packages"], dart=alternate["dart"], sha256_match=same,
                same_sources=alternate["source_sha256"] == manifest["source_sha256"],
                manifest_sha256=digest(repeat / "manifest.json"),
                identical=all(same.values()), started_utc=alternate["started_utc"])


def score(out, repeat=None):
    manifest, plan, audit = verify(out)
    raw = out / "raw"
    results = {"cases": {}, "plan_sha256": manifest["plan_sha256"], "samples": 0,
               "manifest_sha256": digest(out / "manifest.json"),
               "analysis_environment": {"python": platform.python_version(), "numpy": version("numpy")},
               "replay_max_abs": 0., "alignment_matches": audit["matched"]}
    if repeat is None and (out / "crosscheck" / "manifest.json").exists():
        repeat = out / "crosscheck"
    if repeat:
        results["repeat"] = check_repeat(manifest, repeat)
        match = results["repeat"]["sha256_match"]
        print(f"Repeat: {sum(match.values())}/{len(match)} identical CSV files; "
              f"identical collection sources: {results['repeat']['same_sources']}")
    dest = out / "traces"
    dest.mkdir(exist_ok=True)
    pairs, rows, decisions = {}, [], []
    for name in plan["cases"]:
        case = plan["cases"][name]
        k, g, delta = pair(raw / name, plan, case)
        pairs[name] = k, g
        results["replay_max_abs"] = max(results["replay_max_abs"], *delta.values())
        start = case.get("score_after_tick", 0)
        n = len(k["step"])
        if n != manifest["cases"][name]["steps"]:
            raise ValueError(f"{name}: manifest length mismatch")
        results["samples"] += n
        item = dict(steps=n, first_scored_step=start+1, stats={})
        for d in (k, g):
            derive(d, plan, case)
        channels = dict(CHANNELS)
        if name == "D15":
            # Rigid, direct drive propellers. Work is a reconstruction from
            # measured loads and speeds, independent of battery efficiency.
            channels.update(energy=("四桨旋转动能","J"), work=("气动阻力累计功","J"))
            for d in (k,g):
                d["energy"] = .5*case["prop_izz"]*sum(d[f"w{i}"]**2 for i in range(4))
                power = sum(.016*d[f"t{i}"]*d[f"w{i}"] for i in range(4))
                d["work"] = np.cumsum(power)*plan["dt_s"]
        data = {s: k[s] for s in TIME + COMMAND}
        for ch, (_, unit) in channels.items():
            data.update({f"k_{ch}": k[ch], f"g_{ch}": g[ch], f"err_{ch}": k[ch]-g[ch]})
            st = stats(k[ch][start:], g[ch][start:], g["time_s"][start:])
            item["stats"][ch] = st
            rows.append(dict(case=name, channel=ch, unit=unit, **st))
        np.savetxt(dest / f"{name}.csv", np.column_stack(list(data.values())), fmt="%.17g", delimiter=",",
                   header=",".join(data), comments="")
        if name == "D01":
            item["plateaus"], gates = static_test(plan, case, k, g)
            write_rows(out / "plateaus.csv", item["plateaus"])
        elif name == "D02":
            item["steps_response"], gates = motor_test(plan, case, k, g)
            write_rows(out / "motor_steps.csv", item["steps_response"])
        elif name in ("D07", "D08"):
            item["horizontal"], gates = deceleration(plan, name, k, g)
        else:
            gates = [gate(ch, item["stats"][ch]["nrmse_pct"], plan["limits"]["axis_nrmse_pct"])
                     for ch in case.get("gates", [])]
        if plan["version"] != "0.2":
            if name == "D03":
                for key in ("rmse", "peak"):
                    gates.append(gate("height_"+key, item["stats"]["dh"][key],
                                      plan["limits"][f"height_{key}_m"], "m"))
            elif name == "D06":
                gates.extend(yaw_edges(plan, case, k, g))
        if not gates and (name != "D03" or plan["version"] != "0.2"):
            raise ValueError(f"No acceptance criteria for {name}")
        item["gates"] = gates
        decisions.extend(dict(case=name, **g) for g in gates)
        item["status"] = ("pass" if all(g["passed"] for g in gates) else "fail") if gates else "observed"
        results["cases"][name] = item
        print(f"{name} {item['status']:8s} {n:4d} rows · {len(gates):2d} checks")
    results["diagnostics"] = physics_diagnostics(raw, plan, audit, pairs, dest)
    results["passed_checks"] = sum(d["passed"] for d in decisions)
    results["total_checks"] = len(decisions)
    results["analysis_sha256"] = {p.name: digest(p) for p in sorted(HERE.iterdir())
                                  if p.suffix in (".py", ".html", ".css", ".js", ".txt")}
    write_rows(out / "statistics.csv", rows)
    write_rows(out / "gates.csv", decisions)
    save(out / "metrics.json", results)
    return results, manifest, plan, pairs


def analyze(out, repeat=None, metrics_only=False, require_repeat=False):
    results, manifest, plan, pairs = score(out, repeat)
    if not metrics_only:
        if plan["version"] == "0.2.2":
            from report22 import render
            render(out, results, manifest, plan, pairs, CHANNELS, PLOTS | EXTENDED)
        else:
            from report import render
            render(out, results, manifest, plan, pairs, CHANNELS, PLOTS)
    if require_repeat and not (results.get("repeat", {}).get("identical") and results["repeat"]["same_sources"]):
        print("Strict repeat failed: missing repeat, different CSVs or collection sources")
        return False
    return results["passed_checks"] == results["total_checks"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="directory with manifest.json and raw/")
    parser.add_argument("--compare", type=Path, help="second evidence directory, same plan")
    parser.add_argument("--metrics-only", action="store_true")
    parser.add_argument("--check", action="store_true", help="return 2 for out-of-limit results")
    parser.add_argument("--require-repeat", action="store_true", help="require identical CSVs and sources")
    args = parser.parse_args()
    passed = analyze(args.out.resolve(), args.compare, args.metrics_only, args.require_repeat)
    sys.exit(2 if (args.check or args.require_repeat) and not passed else 0)
