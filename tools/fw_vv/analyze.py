"""Compare synchronized samples, then separately replay loads at identical states."""

import csv, sys, math
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from run import CASES, P, FIELDS, powered, trim, V


def replay(g, commands):
    a, act = trim(g[0, 21])
    pilot = powered.Pilot(P)
    pilot.act = act
    prev = np.zeros(len(FIELDS))
    prev[3] = math.degrees(a)
    prev[8] = 60
    prev[22:] = [V * math.cos(a), 0, V * math.sin(a)]
    delta = []
    for row, cmd in zip(g, commands, strict=True):
        f = {
            "position/h-agl-ft": prev[8] / 0.3048,
            "atmosphere/rho-slugs_ft3": row[21] / 515.3788,
        }
        for j, key in enumerate(("phi", "theta", "psi")):
            f[f"attitude/{key}-rad"] = math.radians(prev[2 + j])
            f["velocities/" + "uvw"[j] + "-fps"] = prev[22 + j] / 0.3048
            f["velocities/" + "pqr"[j] + "-rad_sec"] = math.radians(prev[5 + j])
        pilot.external = cmd[1:]
        pilot.step(f, (cmd[0] - 1) * 0.004, 0.004)
        loads = [
            f[f"external_reactions/f{i}/magnitude"] * 4.44822161526 for i in "xyz"
        ] + [f[f"external_reactions/m{i}/magnitude-lbsft"] * 1.355817948 for i in "xyz"]
        delta.append(row[11:17] - loads)
        prev = row
    return np.max(np.abs(delta), axis=0)


def measure(root):
    traces = {}
    with (root / "metrics.csv").open("w") as out, (root / "replay.csv").open(
        "w"
    ) as audit:
        w = csv.writer(out, lineterminator="\n")
        w.writerow(
            [
                "group",
                "case",
                "channel",
                "rmse",
                "max_abs",
                "time_s",
                "k_at_max",
                "g_at_max",
                "k_max",
                "g_max",
            ]
        )
        r = csv.writer(audit, lineterminator="\n")
        r.writerow(["case", "samples", *FIELDS[11:17]])
        for group in ["250", "1000", "matched"]:
            for case in CASES:
                d = root / group / case
                k, g = [
                    np.loadtxt(d / (name + ".csv"), delimiter=",", skiprows=1)
                    for name in ("kestrel", "gazebo")
                ]
                hz = 1000 if group == "1000" else 250
                assert k.shape == g.shape == (6 * hz, len(FIELDS))
                assert np.isfinite([k, g]).all()
                np.testing.assert_allclose(
                    k[:, 0], np.arange(1, len(k) + 1) / hz, rtol=0, atol=1e-10
                )
                np.testing.assert_allclose(
                    k[:, [0, 17, 18, 19, 20]],
                    g[:, [0, 17, 18, 19, 20]],
                    rtol=0,
                    atol=1e-9,
                )
                if group == "250":
                    residual = replay(g, np.loadtxt(d / "commands.txt"))
                    r.writerow([case, len(k), *residual])
                    assert max(residual) < 1e-9, residual
                if group == "matched":
                    np.testing.assert_array_equal(k, traces["250", case][0])
                traces[group, case] = k, g
                for j, name in enumerate(FIELDS[1:], 1):
                    err = k[:, j] - g[:, j]
                    i = np.argmax(abs(err))
                    w.writerow(
                        [
                            group,
                            case,
                            name,
                            np.mean(err**2) ** 0.5,
                            abs(err[i]),
                            k[i, 0],
                            k[i, j],
                            g[i, j],
                            max(k[:, j]),
                            max(g[:, j]),
                        ]
                    )
    return traces


def chart(root, data, ids, name):
    titles = [
        "Trim hold",
        "Throttle +20 pp",
        "Throttle cut",
        "Elevator ±3°",
        "Aileron ±4°",
        "Rudder ±5°",
        "Combined controls",
        "Elevator +9°",
    ]
    units = [
        "AGL (m)",
        "Speed (m/s)",
        "Speed (m/s)",
        "Pitch rate (°/s)",
        "Roll rate (°/s)",
        "Yaw rate (°/s)",
        "Roll (°)",
        "Pitch (°)",
    ]
    fig = plt.figure(figsize=(13, 8.6))
    grid = fig.add_gridspec(
        2, 2, left=0.085, right=0.98, top=0.855, bottom=0.075, hspace=0.44, wspace=0.22
    )
    for cell, i in enumerate(ids):
        idx = i - 1
        case = f"F{i:02d}"
        j = [8, 1, 1, 6, 5, 7, 2, 3][idx]
        spec = grid[cell].subgridspec(2, 1, height_ratios=[2, 1], hspace=0.12)
        ax, err = [fig.add_subplot(s) for s in spec]
        for panel in (ax, err):
            panel.set_xlim(0, 6)
            panel.grid(color="#e6ecf1")
            panel.spines[:].set_visible(False)
            panel.tick_params(length=0, pad=5, labelsize=9)
            panel.ticklabel_format(useOffset=False)
            if CASES[case]:
                panel.axvspan(1, CASES[case][-1][1], color="#edf4fa")
        ax.set_title(
            case + "    " + titles[idx], loc="left", fontweight="bold", color="#183650"
        )
        ax.set_ylabel(units[idx])
        ax.tick_params(labelbottom=False)
        err.set_ylabel("K − G")
        err.set_xlabel("Time (s)")
        k, g = data["250", case]
        a, b = data["1000", case]
        lines = [
            ax.plot(
                k[:, 0], k[:, j], color="#047974", lw=2.8, label="Kestrel / JSBSim"
            )[0],
            ax.plot(
                g[:, 0], g[:, j], "--", color="#f18b25", lw=1.9, label="Gazebo / DART"
            )[0],
            err.plot(
                k[:, 0], k[:, j] - g[:, j], color="#6a48ab", label="Difference · 4 ms"
            )[0],
            err.plot(
                a[:, 0], a[:, j] - b[:, j], color="#2388ce", label="Difference · 1 ms"
            )[0],
        ]
    fig.text(
        0.065,
        0.945,
        "Kestrel-E    /    " + name.replace("_", " ").title(),
        fontsize=19,
        weight="bold",
        color="#183650",
    )
    fig.legend(
        handles=lines,
        ncol=4,
        frameon=False,
        loc="upper right",
        bbox_to_anchor=(0.99, 0.946),
    )
    fig.savefig(root / (name + ".png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    data = measure(root)
    chart(root, data, [4, 5, 6, 8], "control_response")
    chart(root, data, [1, 2, 3, 7], "trim_and_power")
