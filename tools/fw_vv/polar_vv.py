"""Run V&V 0.4 with identical targets and independently trimmed targets."""

import math
import sys
from pathlib import Path
from run import CASES, P, G, run, trim
from fw_aero import level_trim


def gazebo_static(a, de):
    """8.16.0 AdvancedLiftDrag steady equations for trim only, never flight."""
    stall = (P["cl_max"] - P["cl0"]) / P["cla"]
    x = math.exp(-15 * (a - stall))
    y = math.exp(15 * (a + stall))
    blend = (1 + x + y) / ((1 + x) * (1 + y))
    ar = P["span_m"] ** 2 / P["area_m2"]
    cd90 = 2 / (1 + math.exp(-0.224 - 0.115 * max(ar, 1 / ar)))
    cl = (
        (1 - blend) * (P["cl0"] + P["cla"] * a)
        + blend * 2 * math.copysign(math.sin(a) ** 2, a) * math.cos(a)
        - 0.22 * de
    )
    cd = (1 - blend) * (P["cd0"] + P["induced"] * cl**2) + blend * cd90 * math.sin(
        a
    ) ** 2
    return cl, cd, P["cm_alpha"] * a + P["cm_e"] * de


def suite(out):
    for group, model, solver, ald in [
        ("common", "linear", trim, "native"),
        (
            "gztrim",
            "nonlinear",
            lambda rho: level_trim(P, rho, G, polar=gazebo_static),
            "native",
        ),
        ("new", "nonlinear", trim, None),
        ("own", "nonlinear", lambda rho: level_trim(P, rho, G), None),
        ("old", "linear", lambda rho: level_trim(P, rho, G, "linear"), None),
    ]:
        for case in CASES:
            print(group, case, flush=True)
            run(
                out / group,
                case,
                250,
                steps=4,
                prime=True,
                ald=ald,
                model=model,
                trim_fn=solver,
            )


if __name__ == "__main__":
    suite(Path(sys.argv[1]).resolve())
