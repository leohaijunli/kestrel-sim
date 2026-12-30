"""F08 sensitivity test. Change only the static pitch moment curve."""

import csv
import sys
from pathlib import Path
from unittest.mock import patch
import numpy as np
from run import run, P, G, trim, powered
from fw_aero import nonlinear, level_trim


def linear_cm(p, a, de):
    cl, cd, _ = nonlinear(p, a, de)
    return cl, cd, p["cm_alpha"] * a + p["cm_e"] * de


def check(root):
    with (root / "moment.csv").open("w") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(
            [
                "group",
                "cm",
                "pitch_max_deg",
                "q_max_dps",
                "height_max_m",
                "speed_max_mps",
            ]
        )
        for label, solver, gz in [
            ("new", trim, "common"),
            ("own", lambda rho: level_trim(P, rho, G), "gztrim"),
        ]:
            alt = label + "_linear_cm"
            with patch.object(powered.fw_aero, "nonlinear", linear_cm):
                run(
                    root / alt,
                    "F08",
                    250,
                    steps=4,
                    prime=True,
                    model="nonlinear",
                    trim_fn=solver,
                )

            def folder(name):
                return root / name / "250" / "F08"

            assert (folder(alt) / "commands.txt").read_bytes() == (
                folder(label) / "commands.txt"
            ).read_bytes()
            g = np.loadtxt(folder(gz) / "gazebo.csv", skiprows=1, delimiter=",")
            for name in [label, alt]:
                k = np.loadtxt(folder(name) / "kestrel.csv", skiprows=1, delimiter=",")
                writer.writerow(
                    [
                        label,
                        "soft" if name == label else "linear",
                        *np.max(abs(k - g), axis=0)[[3, 6, 8, 1]],
                    ]
                )


if __name__ == "__main__":
    check(Path(sys.argv[1]).resolve())
