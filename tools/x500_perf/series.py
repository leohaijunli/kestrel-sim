"""Summarise five paired Release Box60 flights. Run after measure.py and truth.py."""

import csv
import json
import sys
import numpy as np
from pathlib import Path
from statistics import mean, median


def load(path):
    return json.loads(path.read_text())


def row(folder):
    p = load(folder / "performance.json")
    m, imu, motor, sim = (p[k] for k in ("mission", "px4_imu", "imu_to_output", "simulator"))
    if m["mission_id"] != 377191504 or sim["invalid_pairs"]:
        raise ValueError(folder)
    data = dict(
        run=folder.name,
        backend=m["backend"],
        sim_s=m["duration_s"],
        wall_s=m["wall_s"],
        rtf=m["rtf"],
        cpu_pct=m["cpu_pct_core"],
        cpu_s_per_sim_s=m["cpu_s_per_sim_s"],
        tick_jitter_p99_ms=sim["jitter"]["p99_ms"],
        tick_jitter_p999_ms=sim["jitter"]["p999_ms"],
        tick_gt8=sim["period"]["gt8"],
        tick_gt24=sim["period"]["gt24"],
        imu_jitter_p99_ms=imu["jitter"]["p99_ms"],
        imu_gaps=imu["invalid_pairs"],
        px4_pairs=motor["n"],
        px4_p99_ms=motor["p99_ms"],
        px4_gt4=motor["gt4"],
        px4_gt24=motor["gt24"],
        track_rmse_m=m["track_rmse_m"],
        alt_rmse_m=m["altitude_rmse_m"],
        circle_rmse_m=m["circle_rmse_m"],
        box_rmse_m=m["box_rmse_m"],
        landing_m=m["landing_m"],
        ekf_xy_m=m["ekf_relative_horizontal_rmse_m"],
        ekf_z_m=m["ekf_relative_vertical_rmse_m"],
    )
    # Sliding window across 250 intervals. Index i ends at cadence[i,0].
    cadence = np.loadtxt(folder / "cadence.csv", delimiter=",", skiprows=1, dtype=np.int64)
    wall = np.r_[0, cadence[:, 1].cumsum()]
    spans = wall[250:] - wall[:-250]
    i = int(spans.argmax())
    j = i + int(cadence[i : i + 250, 1].argmax())
    data.update(
        slowest_begin_s=(int(cadence[i, 0]) - 4000) / 1e6,
        slowest_wall_s=int(spans[i]) / 1e9,
        slowest_rtf=1e9 / int(spans[i]),
        slowest_peak_tick_s=(int(cadence[j, 0]) - 4000) / 1e6,
        slowest_peak_ms=int(cadence[j, 1]) / 1e6,
        tick_max_ms=sim["period"]["max_ms"],
    )
    if "hil" in p:
        h = p["hil"]
        t = load(folder / "truth.json")
        data.update(
            tx_hz=t["tx_hz"],
            tx=t["sent"],
            hil_frames=h["frames"],
            matched=h["matched"],
            unmatched=h["no_matching_stamp"],
            premature=h["premature_steps"],
            holds=h["deadline_holds"],
            misses=h["watchdog_misses"],
            hil_gt4=h["round_trip"]["over_4ms"],
            hil_gt24=h["roundtrip_tails"]["over_24ms"]["total"],
            hil_p99_ms=h["round_trip"]["p99"] / 1000,
        )
        if not t["grid_verified"] or h["deadline_holds"] is None:
            raise ValueError(folder)
    return data


def summarize(rows):
    stats = {}
    for k in list(rows[0])[2:]:
        v = [r[k] for r in rows]
        stats[k] = dict(
            mean=mean(v), median=median(v), minimum=min(v), maximum=max(v), total=sum(v)
        )
    stats["rtf_pass"] = sum(r["rtf"] >= 0.98 for r in rows)
    stats["px4_gt4_per_10k"] = 10000 * stats["px4_gt4"]["total"] / stats["px4_pairs"]["total"]
    return stats


def plot(rows, base):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x500_vv"))
    from charts import fonts, plt, K, G

    fonts()
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    fig.subplots_adjust(left=0.065, right=0.98, bottom=0.12, top=0.81, hspace=0.44, wspace=0.25)
    fig.text(0.055, 0.92, "X500   /   60 m 任务    ·    5 组配对飞行", weight="bold", fontsize=18)
    fig.text(
        0.055,
        0.864,
        "PX4 SITL 1.18     /     Release     /     250 Hz     /     Kestrel 真值 200 Hz",
        fontsize=10,
    )
    specs = [
        ("rtf", "实时因子 RTF"),
        ("cpu_pct", "总 CPU  /  单核 %"),
        ("imu_jitter_p99_ms", "PX4 IMU 周期抖动 P99  /  ms"),
        ("px4_gt4", "PX4 IMU 至输出 > 4 ms  /  次"),
        ("track_rmse_m", "水平航迹 RMSE  /  m"),
        ("alt_rmse_m", "巡航高度 RMSE  /  m"),
    ]
    for ax, (key, title) in zip(axes.flat, specs):
        for i, color, label in [(0, K, "KestrelSim"), (1, G, "Gazebo Harmonic")]:
            y = [r[key] for r in rows[i::2]]
            ax.plot(range(1, 6), y, color=color, marker="os"[i], label=label, linewidth=1.6)
        if key == "rtf":
            ax.axhline(0.98, color="#5f7189", ls=":")
        else:
            ax.set_ylim(bottom=0)
        ax.set_xticks(range(1, 6))
        ax.set_title(title, loc="left", fontsize=11, weight="bold")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(color="#dce6ee", lw=0.6)
    fig.legend(
        *axes.flat[0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.98, 0.97),
        frameon=False,
        ncol=2,
    )
    fig.text(
        0.065,
        0.038,
        "横轴为配对编号。虚线为 RTF 0.98 目标。两端共用 PX4 内部计时点，图中超期次数不含 HIL 通信。",
        fontsize=10,
    )
    fig.savefig(base / "series.png", dpi=160)


if __name__ == "__main__":
    base = Path(sys.argv[1])
    rows = []
    for j in range(1, 6):
        pair = load(base / f"pair{j}.json")
        for i, prefix in enumerate("kg"):
            r = row(base / f"{prefix}{j}")
            if pair[i]["backend"] != r["backend"] or pair[i]["rtf"] != r["rtf"]:
                raise ValueError(j)
            rows.append(r)
    with (base / "runs.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (base / "summary.json").write_text(
        json.dumps(
            {k: summarize(rows[i::2]) for i, k in enumerate("kg")}, indent=2, allow_nan=False
        )
    )
    plot(rows, base)
