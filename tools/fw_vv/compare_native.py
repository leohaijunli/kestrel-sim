"""Compare stock AdvancedLiftDrag with JSBSim on the shared command clock."""

import csv, sys
from pathlib import Path
from sweep import channels, names, plt, np
from run import P, CASES, FIELDS


def audit(d, g):
    # Independent check of effective hinge angles, signs, damping and phase.
    # First internal step AFTER each recorded state, no feedback to simulation.
    import xml.etree.ElementTree as ET

    rho = float(ET.parse(d / "world.sdf").findtext("./world/model/plugin/air_density"))
    u, v, w = g[:-1, 22:].T
    p, q, r = np.deg2rad(g[:-1, 5:8]).T
    speed = np.hypot(u, w)
    alpha = np.arctan2(w, u)
    beta = np.arctan2(v, u)
    qs = 0.5 * rho * speed**2 * P["area_m2"]
    b = P["span_m"]
    c = P["area_m2"] / b
    cmd = np.loadtxt(d / "commands.txt")[1:, 2:]
    act = g[:-1, 18:21]
    da, de, dr = np.deg2rad(
        P["throw_deg"] * (act + (cmd - act) * (-np.expm1(-0.001 / P["servo_tau_s"])))
    ).T
    predicted = np.array(
        [
            qs * b * (-0.065 * beta - 0.5 * p * b / (2 * speed) + P["cl_a"] * da),
            qs
            * c
            * (P["cm_alpha"] * alpha - 10 * q * c / (2 * speed) + P["cm_e"] * de),
            qs * b * (0.1 * beta - 0.22 * r * b / (2 * speed) + P["cn_r"] * dr),
        ]
    ).T
    wrench = np.loadtxt(d / "wrench.csv", delimiter=",")
    residual = np.max(abs(predicted - wrench[4::4, 4:]), axis=0)
    np.testing.assert_allclose(residual, 0, atol=1e-8)
    return residual


def measure(root):
    data = {}
    with (root / "metrics.csv").open("w") as f, (root / "audit.csv").open("w") as h:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(
            [
                "case",
                "mode",
                "channel",
                "rmse",
                "max_abs",
                "time_s",
                "k_at_max",
                "gz_at_max",
                "increment_rmse",
                "increment_max",
            ]
        )
        check = csv.writer(h, lineterminator="\n")
        check.writerow(
            [
                "case",
                "mode",
                "mx_error",
                "my_error",
                "mz_error",
                "k_alpha_max_deg",
                "g_alpha_max_deg",
            ]
        )
        for case in CASES:
            for mode in ["native", "delayed"]:
                d = root / mode / "250" / case
                k, g = [
                    np.loadtxt(d / (n + ".csv"), delimiter=",", skiprows=1)
                    for n in ("kestrel", "gazebo")
                ]
                assert (
                    k.shape == g.shape == (1500, len(FIELDS))
                    and np.isfinite([k, g]).all()
                )
                np.testing.assert_allclose(
                    k[:, 0], np.arange(1, 1501) / 250, atol=1e-10, rtol=0
                )
                np.testing.assert_allclose(
                    k[:, [0, 17, 18, 19, 20]],
                    g[:, [0, 17, 18, 19, 20]],
                    atol=1e-10,
                    rtol=0,
                )
                if mode == "delayed":
                    np.testing.assert_array_equal(data["native", case][0], k)
                    assert (d / "commands.txt").read_bytes() == (
                        root / "native" / "250" / case / "commands.txt"
                    ).read_bytes()
                check.writerow(
                    [
                        case,
                        mode,
                        *audit(d, g),
                        *[
                            np.rad2deg(np.arctan2(a[:, 24], a[:, 22])).max()
                            for a in (k, g)
                        ],
                    ]
                )
                data[mode, case] = k, g
                k0, g0 = data[mode, "F01"]
                for i in range(1, 11):
                    err = k[:, i] - g[:, i]
                    inc = err - (k0[:, i] - g0[:, i])
                    loc = np.argmax(abs(err))
                    out.writerow(
                        [
                            case,
                            mode,
                            FIELDS[i],
                            np.mean(err**2) ** 0.5,
                            abs(err[loc]),
                            k[loc, 0],
                            k[loc, i],
                            g[loc, i],
                            np.mean(inc**2) ** 0.5,
                            max(abs(inc)),
                        ]
                    )
    return data


def plot(root, data, indices, filename):
    fig = plt.figure(figsize=(13, 8.6))
    grid = fig.add_gridspec(
        2, 2, left=0.08, right=0.98, top=0.855, bottom=0.075, hspace=0.43, wspace=0.22
    )
    for cell, i in enumerate(indices):
        case = list(CASES)[i]
        j = channels[i]
        spec = grid[cell].subgridspec(2, 1, height_ratios=[2, 1], hspace=0.13)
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
            case + "    " + names[i], loc="left", fontweight="bold", color="#183650"
        )
        ax.tick_params(labelbottom=False)
        err.set_ylabel("K − G")
        err.set_xlabel("Time (s)")
        k, g = data["native", case]
        z = data["delayed", case][1]
        lines = [
            ax.plot(
                k[:, 0], k[:, j], color="#047974", lw=2.8, label="Kestrel / JSBSim"
            )[0],
            ax.plot(
                g[:, 0],
                g[:, j],
                color="#cf6021",
                lw=2,
                label="Gazebo / AdvancedLiftDrag",
            )[0],
            ax.plot(
                z[:, 0],
                z[:, j],
                "--",
                color="#5775ba",
                lw=1.5,
                label="Gazebo / 80° diagnostic",
            )[0],
            err.plot(
                k[:, 0], k[:, j] - g[:, j], color="#6a48ab", label="Native difference"
            )[0],
        ]
        err.axhline(0, color="#7d8697", lw=0.6)
    fig.text(
        0.065,
        0.945,
        "Kestrel-E    /    Native aerodynamics",
        fontsize=18,
        weight="bold",
        color="#183650",
    )
    fig.legend(
        handles=lines,
        ncol=4,
        frameon=False,
        loc="upper right",
        bbox_to_anchor=(0.99, 0.94),
    )
    fig.savefig(root / filename, dpi=125)
    plt.close(fig)


def stall_plot(root, data):
    # Static slice at trim elevator, zero rates and sideslip. Gazebo 8.16.0
    # AdvancedLiftDrag.cc defines M=15. This is explanatory, not a flight input.
    k, g = data["native", "F08"]
    a = np.deg2rad(np.linspace(-2, 30, 501))
    stall = (P["cl_max"] - P["cl0"]) / P["cla"]
    x, y = np.exp(-15 * (a - stall)), np.exp(15 * (a + stall))
    sigma = (1 + x + y) / ((1 + x) * (1 + y))
    linear = P["cl0"] + P["cla"] * a
    de = np.deg2rad(k[0, 19] * P["throw_deg"])
    cl = np.clip(linear - 0.22 * de, -P["cl_max"], P["cl_max"])
    gz = (
        (1 - sigma) * linear
        + sigma * 2 * np.sign(a) * np.sin(a) ** 2 * np.cos(a)
        - 0.22 * de
    )
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), layout="constrained")
    for ax in axes:
        ax.grid(color="#e6ecf1")
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=5)
    for arr, coeff, label, color in [
        (k, cl, "Kestrel", "#047974"),
        (g, gz, "AdvancedLiftDrag", "#cf6021"),
    ]:
        axes[0].plot(np.rad2deg(a), coeff, color=color, lw=2.4, label=label)
        axes[1].plot(
            arr[:, 0],
            np.rad2deg(np.arctan2(arr[:, 24], arr[:, 22])),
            color=color,
            lw=2.4,
        )
    axes[0].axvline(np.rad2deg(stall), ls="--", color="#687483")
    axes[0].axvline(2.5291, ls=":", color="#687483")
    axes[0].set(
        title="Static lift at trim elevator",
        xlabel="Angle of attack (°)",
        ylabel="Lift coefficient",
    )
    axes[0].legend(frameon=False)
    axes[1].axhline(np.rad2deg(stall), ls="--", color="#687483")
    axes[1].text(3, 12.6, "11.81°  model setting", color="#687483")
    axes[1].axvspan(1, 1.6, color="#edf4fa")
    axes[1].set(
        title="F08   /   measured angle of attack",
        xlabel="Time (s)",
        ylabel="Angle of attack (°)",
    )
    fig.savefig(root / "stall.png", dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    data = measure(root)
    stall_plot(root, data)
    plot(root, data, [3, 4, 5, 7], "control.png")
    plot(root, data, [0, 1, 2, 6], "power.png")
