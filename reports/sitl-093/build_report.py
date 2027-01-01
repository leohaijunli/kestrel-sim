"""Build v0.9.3 paired dual-backend + ULog-truth alignment report, figures, and manifest."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys

import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tools" / "x500_vv"))
from charts import ERR, G, INK, K, MUTED, fonts  # noqa: E402
from ulog_align import align_run  # noqa: E402


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def plot_paired_flight(k_dir: Path, g_dir: Path, out_png: Path) -> None:
    """Plot 2x2 paired KestrelSim vs Gazebo Saanich continuous-Orbit flight & performance."""
    fonts()
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 7.6))
    fig.subplots_adjust(left=0.075, right=0.97, bottom=0.10, top=0.82, wspace=0.22, hspace=0.40)
    fig.text(0.06, 0.935, "X500  ·  Saanich 60 m 连续 Orbit 双后端配对飞行", fontsize=17, weight="bold")
    fig.text(
        0.06,
        0.885,
        "PX4 SITL v1.18.0 (Release)  ·  250 Hz  ·  共用连续 Orbit 助手与 Saanich 原点  ·  关闭 3D 渲染",
        fontsize=10,
        color=MUTED,
    )

    for folder, color, label, ls in [
        (k_dir, K, "KestrelSim / JSBSim", "-"),
        (g_dir, G, "Gazebo Harmonic 8.15 / DART", "--"),
    ]:
        t, n, e, h, err = np.loadtxt(folder / "track.csv", delimiter=",", skiprows=1).T
        axes[0, 0].plot(e, n, color=color, lw=1.6, ls=ls, label=label)
        axes[0, 1].plot(t, h, color=color, lw=1.5, ls=ls)

        elapsed, ns, _ = np.loadtxt(folder / "cadence.csv", delimiter=",", skiprows=1).T
        wall, cpu = np.loadtxt(folder / "resources.csv", delimiter=",", usecols=(0, 1)).T
        arm = float((folder / "arm_time").read_text())
        edges = np.arange(0, int(t[-1]) + 1, 2)
        idx = np.searchsorted(elapsed / 1e6, edges)
        seconds = arm + np.r_[0.0, np.cumsum(ns) / 1e9][idx]
        mid = edges[:-1] + 1
        axes[1, 0].plot(mid, 2.0 / np.diff(seconds), color=color, lw=1.2, ls=ls)
        axes[1, 1].plot(
            mid,
            100.0 * np.diff(np.interp(seconds, wall, cpu)) / np.diff(seconds),
            color=color,
            lw=1.2,
            ls=ls,
        )

    # Reference geometry on top-left panel
    theta = np.linspace(0, 2 * np.pi, 180)
    axes[0, 0].plot(30 + 30 * np.cos(theta), 30 * np.sin(theta), color="#90a4b4", lw=0.9, ls=":")
    axes[0, 0].plot([0, 0, -80, -80, 0], [0, 120, 120, 0, 0], color="#90a4b4", lw=0.9, ls=":")
    axes[0, 0].set_aspect("equal", adjustable="datalim")
    axes[0, 0].set_xlabel("东向位置  /  m", fontsize=9)
    axes[0, 0].set_ylabel("北向位置  /  m", fontsize=9)

    axes[0, 1].axhline(60.0, color="#90a4b4", lw=0.9, ls=":")
    axes[0, 1].set_xlabel("仿真时间  /  s", fontsize=9)
    axes[0, 1].set_ylabel("相对起飞高度  /  m", fontsize=9)

    axes[1, 0].axhline(0.98, color="#637487", lw=0.9, ls=":")
    axes[1, 0].set_xlabel("仿真时间  /  s", fontsize=9)
    axes[1, 0].set_ylabel("2 s 窗口 RTF", fontsize=9)
    axes[1, 0].set_ylim(0.85, 1.08)

    axes[1, 1].set_xlabel("仿真时间  /  s", fontsize=9)
    axes[1, 1].set_ylabel("进程组总 CPU  /  单核 %", fontsize=9)
    axes[1, 1].set_ylim(bottom=0)

    titles = [
        "水平航迹（Orbit + 120×80 m Box）",
        "高度剖面（目标 60 m）",
        "实时因子 RTF（2 s 仿真窗）",
        "进程组总 CPU 占用（含 PX4 + 后端）",
    ]
    for ax, title in zip(axes.flat, titles):
        ax.set_title(title, loc="left", weight="bold", fontsize=11.5)
        ax.grid(color="#dce6ee", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)

    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.97, 0.965),
        frameon=False,
        ncol=2,
        fontsize=10.5,
    )
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def plot_alignment_curves(x_csv: Path, fw_csv: Path, out_png: Path) -> None:
    """Plot ULog EKF-vs-truth position & attitude alignment errors for X500 and Kestrel-E."""
    fonts()
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 7.2))
    fig.subplots_adjust(left=0.075, right=0.97, bottom=0.10, top=0.82, wspace=0.22, hspace=0.40)
    fig.text(0.06, 0.935, "ULog 估计值与仿真真值统一时基对齐误差", fontsize=17, weight="bold")
    fig.text(
        0.06,
        0.885,
        "统一 50 Hz 仿真微秒时基  ·  左列：X500 连续 Orbit  ·  右列：Kestrel-E 8 项弹射至草带着陆",
        fontsize=10,
        color=MUTED,
    )

    for col, (csv_path, title_prefix) in enumerate(
        [(x_csv, "X500 (4001)"), (fw_csv, "Kestrel-E (1032)")]
    ):
        data = np.genfromtxt(csv_path, delimiter=",", names=True)
        t = data["elapsed_s"]
        dn = (data["ekf_n_m"] - data["ekf_n_m"][0]) - (data["truth_n_m"] - data["truth_n_m"][0])
        de = (data["ekf_e_m"] - data["ekf_e_m"][0]) - (data["truth_e_m"] - data["truth_e_m"][0])
        dd = (data["ekf_d_m"] - data["ekf_d_m"][0]) - (data["truth_d_m"] - data["truth_d_m"][0])
        dxy = np.hypot(dn, de)

        dr = ((data["ekf_roll_deg"] - data["truth_roll_deg"] + 180) % 360) - 180
        dp = ((data["ekf_pitch_deg"] - data["truth_pitch_deg"] + 180) % 360) - 180

        ax_pos = axes[0, col]
        ax_pos.plot(t, dxy, color=K, lw=1.4, label="水平相对误差 |ΔXY|")
        ax_pos.plot(t, np.abs(dd), color=G, lw=1.2, ls="--", label="垂直相对误差 |ΔZ|")
        ax_pos.set_title(f"{title_prefix}  ·  EKF 相对位置误差  /  m", loc="left", weight="bold", fontsize=11)
        ax_pos.set_xlabel("解锁后仿真时间  /  s", fontsize=9)
        ax_pos.set_ylim(bottom=0)
        ax_pos.legend(frameon=False, fontsize=9, loc="upper right")

        ax_att = axes[1, col]
        ax_att.plot(t, dr, color=K, lw=1.2, label="横滚误差 ΔRoll")
        ax_att.plot(t, dp, color=ERR, lw=1.1, ls="--", label="俯仰误差 ΔPitch")
        ax_att.axhline(0, color="#8597a6", lw=0.8)
        ax_att.set_title(f"{title_prefix}  ·  EKF 横滚/俯仰姿态误差  /  °", loc="left", weight="bold", fontsize=11)
        ax_att.set_xlabel("解锁后仿真时间  /  s", fontsize=9)
        ax_att.legend(frameon=False, fontsize=9, loc="upper right")

    for ax in axes.flat:
        ax.grid(color="#dce6ee", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)

    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--k1", type=Path, required=True)
    parser.add_argument("--g1", type=Path, required=True)
    parser.add_argument("--g2", type=Path, required=True)
    parser.add_argument("--k2", type=Path, required=True)
    parser.add_argument("--fw-landing", type=Path, required=True)
    parser.add_argument("--fw-local-2lap", type=Path, required=True)
    parser.add_argument("--fw-local-1lap", type=Path, required=True)
    parser.add_argument("--x500-ci", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=ROOT / "reports" / "sitl-093")
    args = parser.parse_args()

    out = args.out.resolve()
    traces = out / "traces"
    if traces.exists():
        shutil.rmtree(traces)
    traces.mkdir(parents=True)

    # Run unified alignment on every archive and export 50 Hz aligned CSVs for key flights
    x_align_csv = traces / "k1/aligned_50hz.csv"
    fw_align_csv = traces / "fw-landing/aligned_50hz.csv"

    records = {}
    paired_runs = [
        ("k1", args.k1, x_align_csv),
        ("g1", args.g1, None),
        ("g2", args.g2, None),
        ("k2", args.k2, None),
    ]
    for tag, folder, exp_csv in paired_runs:
        dst = traces / tag
        dst.mkdir(parents=True, exist_ok=True)
        aligned = align_run(folder, exp_csv)
        perf = json.loads((folder / "performance.json").read_text())
        for name in ("performance.json", "orbit-evidence.json", "run-meta.json", "track.csv"):
            src = folder / name
            if src.is_file():
                shutil.copyfile(src, dst / name)
        if (folder / "truth.json").is_file():
            shutil.copyfile(folder / "truth.json", dst / "truth.json")
        (dst / "aligned.json").write_text(json.dumps(aligned, indent=2, ensure_ascii=False) + chr(10), encoding="utf-8")
        records[tag] = dict(aligned=aligned, performance=perf)

    for tag, folder, exp_csv in [
        ("fw-landing", args.fw_landing, fw_align_csv),
        ("fw-local-2lap", args.fw_local_2lap, None),
        ("fw-local-1lap", args.fw_local_1lap, None),
        ("x500-ci", args.x500_ci, None),
    ]:
        dst = traces / tag
        dst.mkdir(parents=True, exist_ok=True)
        aligned = align_run(folder, exp_csv)
        work = folder / "flight" if (folder / "flight" / "release.json").is_file() else folder
        for name in ("release.json", "metrics.json", "launch.json", "orbit-evidence.json", "final-checks.txt"):
            for base in (folder, work):
                src = base / name
                if src.is_file():
                    shutil.copyfile(src, dst / name)
                    break
        (dst / "aligned.json").write_text(json.dumps(aligned, indent=2, ensure_ascii=False) + chr(10), encoding="utf-8")
        records[tag] = dict(aligned=aligned)

    # Generate figures
    plot_paired_flight(args.k1, args.g1, out / "x500-saanich-paired.png")
    plot_alignment_curves(x_align_csv, fw_align_csv, out / "ulog-truth-alignment.png")

    # Summary JSON
    summary = dict(
        site=dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11),
        px4_revision="935addf1d6bec6e955b155494a52e7eb4b750eb3",
        paired_abba_order=["k1", "g1", "g2", "k2"],
        paired={tag: records[tag] for tag in ("k1", "g1", "g2", "k2")},
        ci_and_fixed_wing={
            tag: records[tag]["aligned"] for tag in ("x500-ci", "fw-landing", "fw-local-2lap", "fw-local-1lap")
        },
    )
    (out / "results.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + chr(10),
        encoding="utf-8",
        newline=chr(10),
    )

    # Manifest
    manifest = {"files": {}}
    for p in sorted(out.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(out).as_posix()
        if rel in ("media.json", "README.md", "build_report.py", "verify.py") or "__pycache__" in rel:
            continue
        kind = "results" if rel == "results.json" else ("image" if p.suffix == ".png" else "trace")
        manifest["files"][rel] = dict(kind=kind, bytes=p.stat().st_size, sha256=sha256(p))
    (out / "media.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + chr(10),
        encoding="utf-8",
        newline=chr(10),
    )
    print("Built reports/sitl-093 with", len(manifest["files"]), "manifest files")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
