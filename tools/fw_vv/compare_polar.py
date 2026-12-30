"""V&V 0.4 paired errors, including separate absolute and incremental results."""

import csv, sys, json
from pathlib import Path
from sweep import plt, np, names, channels
from compare_native import audit
from run import FIELDS, CASES, P
from fw_aero import coefficients
from polar_vv import gazebo_static


def load(root):
    data = {}
    with (root / "metrics.csv").open("w") as file:
        w = csv.writer(file, lineterminator="\n")
        w.writerow(
            [
                "case",
                "condition",
                "model",
                "channel",
                "rmse",
                "max_abs",
                "time_s",
                "k_at_max",
                "gz_at_max",
                "delta_rmse",
                "delta_max",
            ]
        )
        for case in CASES:
            for group, folders in [
                ("same", ("common", "new", "common")),
                ("trim", ("old", "own", "gztrim")),
            ]:
                traces = []
                for folder, engine in zip(folders, ["kestrel", "kestrel", "gazebo"]):
                    d = root / folder / "250" / case
                    a = np.loadtxt(d / (engine + ".csv"), delimiter=",", skiprows=1)
                    assert a.shape == (1500, len(FIELDS)) and np.isfinite(a).all()
                    np.testing.assert_allclose(
                        a[:, 0], np.arange(1, 1501) / 250, atol=1e-10, rtol=0
                    )
                    if engine == "gazebo":
                        audit(d, a)
                    cmd = np.loadtxt(d / "commands.txt")[:, 1:]
                    control = json.loads((d / "trim.json").read_text())["targets"]
                    if not traces:
                        delta = cmd - control
                    expected = delta + control
                    if case == "F03":
                        expected[250:750, 0] = 0  # absolute throttle cut
                    np.testing.assert_allclose(cmd, expected, atol=1e-12, rtol=0)
                    if group == "same" and traces:
                        np.testing.assert_allclose(
                            a[:, 17:21], traces[0][:, 17:21], atol=1e-10, rtol=0
                        )
                    traces.append(a)
                data[group, case] = traces
                old, new, g = traces
                for idx, k in enumerate((old, new)):
                    for j in range(1, 11):
                        err = k[:, j] - g[:, j]
                        ref = data[group, "F01"]
                        de = err - (ref[idx][:, j] - ref[2][:, j])
                        loc = np.argmax(abs(err))
                        w.writerow(
                            [
                                case,
                                group,
                                ["linear", "nonlinear"][idx],
                                FIELDS[j],
                                np.mean(err**2) ** 0.5,
                                max(abs(err)),
                                k[loc, 0],
                                k[loc, j],
                                g[loc, j],
                                np.mean(de**2) ** 0.5,
                                max(abs(de)),
                            ]
                        )
    return data


def style(ax):
    ax.grid(color="#e4eaef")
    ax.ticklabel_format(useOffset=False)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0, pad=4, labelsize=9)


def curves(root, data, ids, group):
    fig = plt.figure(figsize=(13, 8.2))
    grid = fig.add_gridspec(
        2, 2, left=0.081, right=0.976, top=0.859, bottom=0.075, hspace=0.45, wspace=0.21
    )
    for cell, i in enumerate(ids):
        case = list(CASES)[i]
        j = channels[i]
        spec = grid[cell].subgridspec(2, 1, height_ratios=[2, 1], hspace=0.12)
        ax, err = [fig.add_subplot(s) for s in spec]
        for panel in (ax, err):
            style(panel)
            panel.set_xlim(0, 6)
            if CASES[case]:
                panel.axvspan(1, CASES[case][-1][1], color="#edf4fa")
        ax.set_title(
            case + "    " + names[i], loc="left", fontweight="bold", color="#183650"
        )
        ax.tick_params(labelbottom=False)
        err.set_ylabel("K − G")
        err.set_xlabel("Time (s)")
        before, after, g = data[group, case]
        lines = []
        t = g[:, 0]
        for a, col, label, lw in [
            (before, "#b75044", "Kestrel 0.3", 1.8),
            (after, "#037d76", "Kestrel 0.4", 3.2),
        ]:
            lines += ax.plot(t, a[:, j], color=col, lw=lw, label=label)
            err.plot(t, a[:, j] - g[:, j], color=col, lw=1.6)
        lines += ax.plot(
            t, g[:, j], "--", color="#193157", lw=1.8, label="Gazebo AdvancedLiftDrag"
        )
    title = "Common commands" if group == "same" else "Independent level trim"
    fig.text(
        0.056,
        0.934,
        "Kestrel-E    /    " + title,
        fontsize=18,
        weight="bold",
        color="#183650",
    )
    fig.legend(
        handles=lines,
        ncol=3,
        frameon=False,
        loc="upper right",
        bbox_to_anchor=(0.99, 0.973),
    )
    fig.savefig(
        root / (group + ("_control.png" if ids[0] == 3 else "_power.png")), dpi=125
    )
    plt.close(fig)


def polars(root):
    fig, axs = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    x = np.linspace(-12, 32, 441)
    de = np.deg2rad(2.05)
    for label, fn, color, ls, lw in [
        (
            "Kestrel 0.3",
            lambda a: coefficients(P, "linear", a, de),
            "#b75044",
            "-",
            1.7,
        ),
        (
            "Kestrel 0.4",
            lambda a: coefficients(P, "nonlinear", a, de),
            "#037d76",
            "-",
            3.4,
        ),
        ("Gazebo", lambda a: gazebo_static(a, de), "#193157", "--", 1.7),
    ]:
        vals = np.array([fn(t) for t in np.deg2rad(x)])
        for ax, series in zip(axs, vals.T):
            ax.plot(x, series, ls, color=color, lw=lw, label=label)
    for ax, title in zip(axs, ["Lift  /  CL", "Drag  /  CD", "Pitch moment  /  Cm"]):
        style(ax)
        ax.set_title(title, weight="bold", color="#183650")
        ax.set_xlabel("Angle of attack (°)")
        ax.axvline(
            np.rad2deg((P["cl_max"] - P["cl0"]) / P["cla"]), color="#687483", ls=":"
        )
    axs[0].legend(frameon=False)
    fig.savefig(root / "polar.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    data = load(root)
    for group in ("same", "trim"):
        curves(root, data, [3, 4, 5, 7], group)
        curves(root, data, [0, 1, 2, 6], group)
    polars(root)
