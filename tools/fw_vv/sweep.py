"""Pair independent, open-loop time histories on exactly the 250 Hz clock."""

from pathlib import Path
import sys, csv
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from run import CASES, FIELDS

N = (1, 2, 4, 8)
channels = [8, 1, 1, 6, 5, 7, 2, 3]
names = [
    "Trim / altitude (m)",
    "Throttle up / speed (m/s)",
    "Throttle cut / speed (m/s)",
    "Elevator / q (°/s)",
    "Aileron / p (°/s)",
    "Rudder / r (°/s)",
    "Combined / roll (°)",
    "Pull-up / pitch (°)",
]


def measure(root):
    data = {}
    with (root / "matrix.csv").open("w") as out, (root / "cost.csv").open("w") as stats:
        rows = csv.writer(out, lineterminator="\n")
        rows.writerow(
            [
                "case",
                "channel",
                "js_steps",
                "gz_steps",
                "rmse",
                "max_abs",
                "time_s",
                "js_vs_8",
                "gz_vs_8",
            ]
        )
        perf = csv.writer(stats, lineterminator="\n")
        perf.writerow(
            [
                "engine",
                "steps",
                "frames",
                "mean_us",
                "p50_us",
                "p99_us",
                "max_us",
                "over4ms",
                "all_over4ms",
            ]
        )
        for engine in ("kestrel", "gazebo"):
            for n in N:
                times = []
                for case in CASES:
                    d = root / str(n) / "250" / case
                    arr = np.loadtxt(d / (engine + ".csv"), delimiter=",", skiprows=1)
                    assert arr.shape == (1500, len(FIELDS)) and np.isfinite(arr).all()
                    np.testing.assert_allclose(
                        arr[:, 0], np.arange(1, 1501) / 250, atol=1e-10, rtol=0
                    )
                    base = root / "1" / "250" / case / "commands.txt"
                    assert base.read_bytes() == (d / "commands.txt").read_bytes()
                    data[engine, n, case] = arr
                    ns = np.loadtxt(d / (engine + ".ns"))
                    assert ns.shape == (1500,) and min(ns) > 0
                    times.append(ns / 1000)
                # Count cold starts separately. Retain the whole control transient.
                us = np.array(times)[:, 50:].ravel()
                perf.writerow(
                    [
                        engine,
                        n,
                        len(us),
                        us.mean(),
                        *np.percentile(us, [50, 99]),
                        max(us),
                        sum(us > 4000),
                        np.sum(np.array(times) > 4000),
                    ]
                )
        for case, c in zip(CASES, channels):
            for j in N:
                for g in N:
                    k, z = data["kestrel", j, case], data["gazebo", g, case]
                    np.testing.assert_allclose(
                        k[:, 17:21], z[:, 17:21], atol=1e-10, rtol=0
                    )
                    for col in range(1, 11):
                        err = k[:, col] - z[:, col]
                        i = np.argmax(abs(err))
                        rows.writerow(
                            [
                                case,
                                FIELDS[col],
                                j,
                                g,
                                np.mean(err**2) ** 0.5,
                                abs(err[i]),
                                k[i, 0],
                                max(abs(k[:, col] - data["kestrel", 8, case][:, col])),
                                max(abs(z[:, col] - data["gazebo", 8, case][:, col])),
                            ]
                        )
    return data


def plot(root, data, idx, filename):
    fig = plt.figure(figsize=(13, 8.8))
    grid = fig.add_gridspec(
        2, 2, left=0.086, right=0.98, bottom=0.07, top=0.866, hspace=0.44, wspace=0.24
    )
    for cell, i in enumerate(idx):
        case = list(CASES)[i]
        c = channels[i]
        spec = grid[cell].subgridspec(2, 1, height_ratios=(2, 1), hspace=0.12)
        ax, delta = [fig.add_subplot(v) for v in spec]
        for panel in (ax, delta):
            panel.set_xlim(0, 6)
            panel.grid(color="#e3ebf0")
            panel.spines[:].set_visible(False)
            panel.tick_params(length=0, pad=4, labelsize=9)
            panel.ticklabel_format(useOffset=False)
            if CASES[case]:
                panel.axvspan(1, CASES[case][-1][1], color="#edf4fa")
        ax.set_title(
            case + "    " + names[i], loc="left", fontweight="bold", color="#183650"
        )
        ax.tick_params(labelbottom=False)
        delta.set_ylabel("K − G")
        delta.set_xlabel("Time (s)")
        lines = []
        for n, color, lw in [(1, "#ad5360", 3.7), (4, "#047974", 2.2)]:
            k, z = data["kestrel", n, case], data["gazebo", n, case]
            t = k[:, 0]
            lines.extend(
                ax.plot(t, k[:, c], color=color, lw=lw, label=f"Kestrel {4//n} ms")
            )
            lines.extend(
                delta.plot(
                    t, k[:, c] - z[:, c], color=color, lw=1.75, label=f"K − G {4//n} ms"
                )
            )
        lines.extend(
            ax.plot(t, z[:, c], "--", color="#f99c28", lw=1.7, label="Gazebo 1 ms")
        )
    fig.text(
        0.056,
        0.945,
        "Kestrel-E    /    250 Hz I/O",
        fontsize=19,
        weight="bold",
        color="#183650",
    )
    fig.legend(
        handles=lines,
        ncol=5,
        frameon=False,
        loc="upper right",
        bbox_to_anchor=(0.994, 0.949),
        fontsize=9,
    )
    fig.savefig(root / filename, dpi=125)
    plt.close(fig)


def diagnose(root, data):
    with (root / "startup.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "case",
                "channel",
                "steps",
                "baseline",
                "primed",
                "initial_down",
                "primed_down",
            ]
        )
        for case, c in zip(CASES, channels):
            for n in N:
                d = root / f"prime{n}" / "250" / case
                a = np.loadtxt(d / "kestrel.csv", skiprows=1, delimiter=",")
                k, g = data["kestrel", n, case], data["gazebo", n, case]
                assert (d / "commands.txt").read_bytes() == (
                    root / str(n) / "250" / case / "commands.txt"
                ).read_bytes()
                assert a.shape == k.shape and np.isfinite(a).all()
                np.testing.assert_allclose(
                    a[:, [0, 17, 18, 19, 20]],
                    k[:, [0, 17, 18, 19, 20]],
                    rtol=0,
                    atol=1e-10,
                )

                def down(row):
                    phi, theta = np.deg2rad(row[2:4])
                    return np.dot(
                        row[22:],
                        [
                            -np.sin(theta),
                            np.sin(phi) * np.cos(theta),
                            np.cos(phi) * np.cos(theta),
                        ],
                    )

                w.writerow(
                    [
                        case,
                        FIELDS[c],
                        n,
                        max(abs(k[:, c] - g[:, c])),
                        max(abs(a[:, c] - g[:, c])),
                        down(k[0]),
                        down(a[0]),
                    ]
                )
    fig, axs = plt.subplots(1, 3, figsize=(12, 4.25), layout="constrained")
    for ax, i in zip(axs, [3, 4, 7]):
        case = list(CASES)[i]
        c = channels[i]
        m = np.array(
            [
                [
                    max(
                        abs(
                            data["kestrel", j, case][:, c]
                            - data["gazebo", g, case][:, c]
                        )
                    )
                    for g in N
                ]
                for j in N
            ]
        )
        ax.imshow(m, cmap="Blues", vmin=0)
        for (r, col), v in np.ndenumerate(m):
            ax.text(
                col,
                r,
                f"{v:.3f}",
                ha="center",
                va="center",
                color="white" if v > 0.55 * m.max() else "#153454",
            )
        ax.set_title(case + "  " + names[i])
        ax.set_xticks(range(4), ["4", "2", "1", "0.5"])
        ax.set_yticks(range(4), ["4", "2", "1", "0.5"])
        ax.set_xlabel("Gazebo step (ms)")
        ax.set_ylabel("JSBSim step (ms)")
    fig.suptitle("Peak absolute difference   /   250 Hz output", weight="bold")
    fig.savefig(root / "sensitivity.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    data = measure(root)
    diagnose(root, data)
    plot(root, data, [3, 4, 5, 7], "control.png")
    plot(root, data, [0, 1, 2, 6], "power.png")
