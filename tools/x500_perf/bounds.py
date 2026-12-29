"""Counterfactual density and shaft work checks on the archived V&V 0.2.2 traces."""

import argparse
import json
from pathlib import Path
import numpy as np


def audit(base):
    def data(case):
        return np.genfromtxt(base / "traces" / (case + ".csv"), names=True, delimiter=",")

    def rho(case):
        ic = json.loads((base / "raw" / case / "jsbsim_ic.json").read_text())
        return ic["atmosphere/rho-slugs_ft3"] * 14.59390294 / 0.3048**3

    a, b = data("D02"), data("D14")
    for i in range(4):
        if not np.array_equal(a[f"u{i}"], b[f"u{i}"]):
            raise ValueError("Mismatched inputs")
    ratio = rho("D14") / rho("D02")
    density = dict(
        standard_kg_m3=rho("D02"),
        low_kg_m3=rho("D14"),
        theoretical_T_and_Q_ratio=ratio,
        theoretical_hover_speed_ratio=ratio ** (-0.5),
        max_actual_delta_N={
            k: float(np.max(abs(b[k + "_thrust"] - a[k + "_thrust"]))) for k in "kg"
        },
    )
    d = data("D15")
    plan = json.loads((base / "raw/plan.json").read_text())
    J = plan["cases"]["D15"]["prop_izz"]
    dt = plan["dt_s"]
    # Reproduce 0.2.2's right-endpoint aerodynamic work convention. Treat
    # deceleration separately for every motor. This is not measured DC power.
    energy = {}
    for k in "kg":
        speed = np.array([d[f"{k}_w{i}"] for i in range(4)])
        force = np.array([d[f"{k}_t{i}"] for i in range(4)])
        rotational = 0.5 * J * speed**2
        work = dt * 0.016 * force * speed
        shaft = work + np.diff(rotational, axis=1, prepend=0.0)
        positive = np.maximum(shaft, 0.0).sum()
        braking = -np.minimum(shaft, 0.0).sum()
        energy[k] = dict(
            drag_J=float(work.sum()),
            storage_change_J=float(rotational[:, -1].sum()),
            peak_storage_J=float(rotational.sum(axis=0).max()),
            positive_shaft_J=float(positive),
            negative_shaft_abs_J=float(braking),
            net_shaft_J=float(positive - braking),
        )
    return dict(density=density, reconstructed_rotor_work=energy)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path)
    print(json.dumps(audit(parser.parse_args().base), indent=2))
