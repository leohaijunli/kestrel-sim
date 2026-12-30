"""Steady longitudinal polars and level-flight trim. SI, radians, FRD.

The nonlinear preset is an engineering hypothesis. It shares the reference
model's stall scale and separated lift law, not measured aircraft data.
"""

import math


def nonlinear(p, alpha, elevator):
    """Quasi-steady attached/separated flow. No dynamic stall hysteresis."""
    stall = (p["cl_max"] - p["cl0"]) / p["cla"]
    # Smooth two-sided stall window. Retain pitch stiffness near trim and
    # progressively soften the static moment beyond either stall boundary.
    slope = 7.5
    attached = 0.5 * (
        math.tanh(slope * (stall - alpha)) + math.tanh(slope * (stall + alpha))
    )
    sa, ca = math.sin(alpha), math.cos(alpha)
    separated = 2 * sa * abs(sa) * ca
    cl = (
        attached * (p["cl0"] + p["cla"] * alpha)
        + (1 - attached) * separated
        - 0.22 * elevator
    )
    cd = attached * (p["cd0"] + p["induced"] * cl**2) + (1 - attached) * 1.7 * sa**2
    excess = max(0.0, abs(alpha) - stall)
    width = math.radians(25)
    effective = math.copysign(
        min(abs(alpha), stall) + width * math.tanh(excess / width), alpha
    )
    cm = p["cm_alpha"] * effective + p["cm_e"] * elevator
    return cl, cd, cm


def coefficients(p, model, alpha, elevator):
    if model == "nonlinear":
        cl, cd, cm = nonlinear(p, alpha, elevator)
    elif model == "linear":
        cl = max(
            -p["cl_max"],
            min(p["cl_max"], p["cl0"] + p["cla"] * alpha - 0.22 * elevator),
        )
        cd = p["cd0"] + p["induced"] * cl**2
        cm = p["cm_alpha"] * alpha + p["cm_e"] * elevator
    else:
        raise ValueError("Unknown fixed-wing polar")
    return cl, cd + 0.035 * elevator**2, cm


def root(fn, lo, hi):
    a, b = fn(lo), fn(hi)
    if not math.isfinite(a + b) or a * b > 0:
        raise ValueError("Unbracketed trim root")
    for _ in range(45):
        mid = (lo + hi) * 0.5
        y = fn(mid)
        if not math.isfinite(y):
            raise ValueError("Non-finite trim")
        if a * y <= 0:
            hi = mid
        else:
            lo, a = mid, y
    return (lo + hi) * 0.5


def level_trim(p, rho, gravity, model="nonlinear", *, polar=None):
    """First ascending level-flight root, constrained by elevator and thrust."""
    if polar is None:

        def polar(a, de):
            return coefficients(p, model, a, de)

    v = p["speed_mps"]
    if not all(math.isfinite(x) and x > 0 for x in (v, rho, gravity)):
        raise ValueError("Invalid trim condition")
    qs = 0.5 * rho * v * v * p["area_m2"]
    weight = p["mass_kg"] * gravity
    available = min(p["max_thrust_n"] * rho / 1.225, p["power_w"] * p["efficiency"] / v)
    limit = math.radians(p["throw_deg"])

    def evaluate(a):
        de = root(lambda x: polar(a, x)[2], -limit, limit)
        cl, cd, cm = polar(a, de)
        thrust = qs * cd / math.cos(a)
        return qs * cl + thrust * math.sin(a) - weight, thrust, de, cm

    # Scan instead of assuming monotonic lift across the stall.
    previous = None
    for i in range(-80, 161):
        a = math.radians(i / 8)
        try:
            residual = evaluate(a)[0]
        except ValueError:
            previous = None
            continue
        if previous is not None and previous[1] <= 0 <= residual:
            alpha = root(lambda x: evaluate(x)[0], previous[0], a)
            dz, thrust, de, cm = evaluate(alpha)
            if 0 <= thrust <= available and abs(dz) < 1e-7 and abs(cm) < 1e-9:
                return alpha, [thrust / available, 0.0, de / limit, 0.0]
        previous = (a, residual)
    raise ValueError("No feasible level-flight trim")


def feedforward_table(p):
    """Ascending lift branch for the internal pilot's level-turn feedforward."""
    table = []
    for i in range(-100, 241):
        a = math.radians(i / 20)
        de = -p["cm_alpha"] * a / p["cm_e"]
        cl, cd, _ = coefficients(p, "nonlinear", a, de)
        point = (cl + cd * math.tan(a), a, cd / math.cos(a))
        if table and point[0] <= table[-1][0]:
            break
        table.append(point)
    return table


def feedforward(table, target):
    from bisect import bisect_left

    i = bisect_left(table, (target,))
    if i == 0 or i == len(table):
        return table[0 if i == 0 else -1][1:]
    a, b = table[i - 1], table[i]
    fraction = (target - a[0]) / (b[0] - a[0])
    return a[1] + fraction * (b[1] - a[1]), a[2] + fraction * (b[2] - a[2])
