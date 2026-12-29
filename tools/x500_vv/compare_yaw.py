"""Compare the two frozen X500 plans using unshifted, unfiltered samples."""
import argparse
from pathlib import Path

import numpy as np

from analyze import derive, stats, verify, yaw_edges
from common import digest, pair, write_rows
from charts import fonts, plt


def compare(before, after):
    runs = []
    for folder in (before, after):
        _, plan, _ = verify(folder)
        case = plan["cases"]["D06"]
        k, g, _ = pair(folder / "raw/D06", plan, case)
        for d in (k, g):
            derive(d, plan, case)
        runs.append((k, g))
    for name in plan["cases"]:
        for file in ("commands.csv", "gazebo.csv"):
            if digest(before/"raw"/name/file) != digest(after/"raw"/name/file):
                raise ValueError(f"Reference changed: {name}/{file}")
    start = case["score_after_tick"]
    t = g["time_s"]
    rows = []
    for k, ref in runs:
        row = {}
        for ch in ("dr", "r", "mz"):
            numbers = stats(k[ch][start:], ref[ch][start:], t[start:])
            row.update({ch+"_"+m: numbers[m] for m in ("nrmse_pct", "peak", "rmse")})
        row.update({a["metric"]: a["value"] for a in yaw_edges(plan, case, k, ref)})
        rows.append(row)
    old, new = rows
    write_rows(after/"yaw_comparison.csv", [dict(metric=m, before=old.get(m), after=new.get(m))
                                           for m in dict.fromkeys([*old, *new])])
    fonts()
    fig, axes = plt.subplots(2, 2, figsize=(11, 6))
    fig.subplots_adjust(left=.09, right=.98, bottom=.10, top=.82, hspace=.48, wspace=.24)
    fig.suptitle("X500   /   D06   偏航换向响应     ·     250 Hz", fontsize=16, weight="bold", y=.985)
    for ax, ch, title, left, right in zip(axes.flat, ["r","dr","dr","dr"],
            ["偏航角速度  (rad/s)", "偏航角加速度  (rad/s²)", "第一次换向  (rad/s²)", "第二次换向  (rad/s²)"],
            [start,start,135,255], [len(t),len(t),155,275]):
        part = slice(left,right)
        for d, label, color, ls, w in [(g,"Gazebo","#23364d","-",3),
                                       (runs[0][0],"Kestrel 0.2","#ce601e","-",1.6),
                                       (runs[1][0],"Kestrel 0.2.1","#00bfa0","--",1.8)]:
            ax.plot(t[part],d[ch][part],ls,color=color,lw=w,label=label,
                    marker="o" if left > start else None,ms=3)
        ax.set_title(title,loc="left",fontsize=11)
        ax.set_xlabel("t  (s)")
        ax.grid(color="#d6dfe8",lw=.55)
        ax.spines[["top","right"]].set_visible(False)
    fig.legend(*axes[0,0].get_legend_handles_labels(), loc="upper center",
               bbox_to_anchor=(.5,.935), ncol=3, frameon=False)
    fig.savefig(after/"yaw_comparison.png",dpi=160)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("before", type=Path)
    cli.add_argument("after", type=Path)
    args = cli.parse_args()
    compare(args.before, args.after)
