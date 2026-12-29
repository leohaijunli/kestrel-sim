"""Inspect local wall time for one-second simulation windows and a specific Kestrel trace."""

from pathlib import Path
import sys
import json
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x500_vv"))
from charts import fonts, plt, K, G


def diagnostics(folder):
    p = json.loads((folder / "performance.json").read_text())
    start = p["window_us"][0]
    samples = np.loadtxt(folder / "cadence.csv", delimiter=",", skiprows=1, dtype=np.int64)
    wall = np.r_[0, samples[:, 1].cumsum()]
    times = (samples[:-249, 0] - 4000) / 1e6
    rtf = 1e9 / (wall[250:] - wall[:-250])
    return start, samples, times, rtf


def detail(folder):
    start, samples, times, rtf = diagnostics(folder)
    i = int(rtf.argmin())
    j = i + int(samples[i : i + 250, 1].argmax())
    stamp = start + int(samples[j, 0]) - 4000
    matched = np.loadtxt(folder / "matched.csv", delimiter=",", skiprows=1, dtype=np.int64)
    mask = (matched[:, 0] >= start + samples[i, 0] - 4000) & (
        matched[:, 0] < start + samples[i + 249, 0]
    )
    hil = matched[mask]
    if not np.array_equal(hil[:, 0], start + samples[i : i + 250, 0] - 4000):
        raise ValueError("Window lacks full matched control data")
    stages = {}
    for f in folder.glob("stage_*.bin"):
        a = np.fromfile(f, dtype="<i8").reshape(-1, 4)
        x = a[a[:, 0] == stamp]
        if len(x) == 1:
            stages[f.stem[6:]] = int(x[0, 1])
    result = dict(
        window_s=float(times[i]),
        rtf=float(rtf[i]),
        wall_s=float(1 / rtf[i]),
        over_4=int((hil[:, 4] > 4000000).sum()),
        over_24=int((hil[:, 4] > 24000000).sum()),
        peak_start_s=(stamp - start) / 1e6,
        peak_ms=float(samples[j, 1] / 1e6),
        hil_ms=float(hil[j - i, 4] / 1e6),
        backend_ms=float(samples[j, 2] / 1e6),
        relative_ms={
            k: (v - stages["imu_begin"]) / 1e6
            for k, v in sorted(stages.items(), key=lambda e: e[1])
        },
    )
    return result, samples[i : i + 250], hil


def chart(base):
    fonts()
    fig, axes = plt.subplots(2, 1, figsize=(12, 6.8))
    fig.subplots_adjust(left=0.09, right=0.965, bottom=0.12, top=0.82, hspace=0.58)
    fig.text(0.065, 0.93, "第 1 组    /    短时实时性", fontsize=18, weight="bold")
    for tag, label, color in [("g1", "Gazebo Harmonic", G), ("k1", "KestrelSim", K)]:
        _, _, t, rtf = diagnostics(base / tag)
        axes[0].plot(t, rtf, color=color, lw=1.25, label=label)
    axes[0].legend(frameon=False, ncol=2, loc="upper left")
    axes[0].set_xlim(0, 220)
    axes[0].set_xlabel("窗口起点距解锁时间  /  s")
    axes[0].set_title("每 4 ms 滑动一次的 1 仿真秒窗口 RTF", loc="left", weight="bold")
    info, a, h = detail(base / "k1")
    t = (a[:, 0] - 4000) / 1e6
    axes[0].scatter([info["window_s"]], [info["rtf"]], c=K, s=35)
    axes[1].bar(t, h[:, 4] / 1e6, width=0.0036, color=K, label="HIL 往返")
    axes[1].bar(
        t, a[:, 2] / 1e6, bottom=h[:, 4] / 1e6, width=0.0036, color="#edab4e", label="JSBSim 调用"
    )
    axes[1].axhline(24, color="#a55648", ls=":", label="24 ms")
    axes[1].legend(frameon=False, ncol=3, loc="upper left")
    axes[1].set_title("KestrelSim 最慢窗口    /    各步耗时分解  (ms)", loc="left", weight="bold")
    axes[1].set_xlabel("距解锁时间  /  s")
    axes[1].set_xlim(t[0] - 0.003, t[0] + 1)
    for ax in axes:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=0.2)
    fig.savefig(base / "stall.png", dpi=160)


if __name__ == "__main__":
    base = Path(sys.argv[1])
    chart(base)
    data = {
        p.name: detail(p)[0]
        for p in sorted(base.glob("k[1-5]"))
        if (p / "performance.json").exists()
    }
    (base / "stalls.json").write_text(json.dumps(data, indent=2))
