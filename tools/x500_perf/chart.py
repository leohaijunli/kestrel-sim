"""Plot completed, verified profiles, using disjoint two-second simulation bins."""

import argparse
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x500_vv"))
from charts import fonts, plt, K, G


def plot(folders, target, title_sub=None):
    fonts()
    fig, axes = plt.subplots(2, 2, figsize=(12.4, 7.3))
    fig.subplots_adjust(left=0.08, right=0.97, bottom=0.10, top=0.82, wspace=0.21, hspace=0.43)
    fig.text(0.06, 0.935, "X500   /   60 m 飞行任务", fontsize=19, weight="bold")
    fig.text(
        0.06,
        0.886,
        title_sub or "PX4 SITL 1.18    ·    250 Hz    ·    无界面运行    ·    每组 1 次",
        fontsize=10,
    )
    for path, color, name in zip(folders, [K, G], ["KestrelSim", "Gazebo Harmonic"]):
        data = json.loads((path / "performance.json").read_text())
        t, n, e, h, _ = np.loadtxt(path / "track.csv", delimiter=",", skiprows=1).T
        axes[0, 0].plot(t, h, color=color, lw=1.5, label=name, ls="--" if color == G else "-")
        elapsed, ns, _ = np.loadtxt(path / "cadence.csv", delimiter=",", skiprows=1).T
        wall, cpu = np.loadtxt(path / "resources.csv", delimiter=",", usecols=(0, 1)).T
        arm = float((path / "arm_time").read_text())
        edges = np.arange(0, int(t[-1]) + 1, 2)
        i = np.searchsorted(elapsed / 1e6, edges)
        seconds = arm + np.r_[0.0, np.cumsum(ns) / 1e9][i]
        mid = edges[:-1] + 1
        axes[0, 1].plot(mid, 2 / np.diff(seconds), color=color, lw=1.1)
        axes[1, 0].plot(
            mid,
            100 * np.diff(np.interp(seconds, wall, cpu)) / np.diff(seconds),
            color=color,
            lw=1.1,
        )
        axes[1, 1].plot(
            mid,
            [np.percentile(abs(ns[a:b] / 1e6 - 4), 99) for a, b in zip(i, i[1:])],
            color=color,
            lw=1.1,
        )
    for ax, title in zip(
        axes.flat,
        ["相对起飞高度  /  m", "实时因子 RTF", "总 CPU 占用  /  单核 %", "周期绝对偏差 P99  /  ms"],
    ):
        ax.grid(color="#dce6ee", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_title(title, loc="left", weight="bold", fontsize=12)
        ax.set_xlabel("仿真时间  /  s", fontsize=9)
        ax.set_xlim(left=0, right=max(line.get_xdata()[-1] for line in axes[0, 0].lines) + 1)
    axes[0, 1].axhline(0.98, color="#637487", ls=":", lw=1)
    axes[1, 0].set_ylim(bottom=0)
    axes[1, 1].set_ylim(bottom=0)
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.975, 0.97),
        frameon=False,
        ncol=2
    )
    fig.text(
        0.08,
        0.018,
        "性能曲线按 2 秒仿真时间分组，尾段不足 2 秒省略。虚线参考值为 RTF 0.98。CPU 包含 PX4 与后端进程组。",
        fontsize=9,
    )
    fig.savefig(target, dpi=155)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folders", nargs=2, type=Path)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--subtitle", default=None)
    args = cli.parse_args()
    plot(args.folders, args.out, args.subtitle)
