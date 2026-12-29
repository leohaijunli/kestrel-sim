"""Plot the native step samples. Return the plot bounds for the HTML cursor."""

import os
from pathlib import Path

import matplotlib as mpl

mpl.use("Agg")
from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import FuncFormatter, MaxNLocator
import numpy as np


K, G, ERR = "#145ea5", "#cb570c", "#8c3783"
INK, MUTED, GRID, SHADE = "#152f45", "#456073", "#dfE7ed", "#e4f3f3"


def fonts():
    """A CJK font is necessary for both the figures and the PDF."""
    if os.environ.get("X500_VV_FONT"):
        regular = Path(os.environ["X500_VV_FONT"]).expanduser().resolve(strict=True)
    else:
        options = [Path.home()/".cache/kestrel-vv/NotoSansCJKsc-Regular.otf",
                   Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
                   Path("/mnt/c/Windows/Fonts/msyh.ttc"), Path("C:/Windows/Fonts/msyh.ttc")]
        regular = next((p for p in options if p.exists()), None)
        if not regular:
            raise RuntimeError("Install fonts-noto-cjk or set X500_VV_FONT to a Chinese font file")
    bold = regular.with_name(regular.name.replace("Regular", "Bold"))
    bold = bold if bold.is_file() else regular
    for path in {regular, bold}:
        font_manager.fontManager.addfont(path)
    family = font_manager.FontProperties(fname=regular).get_name()
    mpl.rcParams.update({"font.family": family, "font.size": 10, "axes.unicode_minus": True,
                         "text.color": INK, "xtick.color": MUTED, "ytick.color": MUTED,
                         "path.simplify": False, "savefig.dpi": 190})
    return regular, bold


def legend(fig, y, right=.98, labels=("Kestrel / JSBSim", "Gazebo", "误差  K − G")):
    lines = [Line2D([], [], color=K, lw=2.2), Line2D([], [], color=G, lw=2, ls=(0, (4, 2))),
             Line2D([], [], color=ERR, lw=1.6)]
    fig.legend(lines, labels, loc="center right",
               bbox_to_anchor=(right, y), frameon=False, borderaxespad=0, handlelength=2.4,
               ncol=3, fontsize=10, columnspacing=1.6, handletextpad=.6)


def tick(value, _):
    if abs(value) < 1e-14:
        return "0"
    return f"{value:.4g}".replace("-", "−")


def frame(ax, limits, labels=True, small=False, error=False):
    ax.set_axisbelow(True)
    ax.grid(True, axis="y", lw=.65, color=GRID)
    ax.grid(True, axis="x", lw=.45, color="#e9eef2")
    for side in ("left", "right", "top"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color("#b9cbd5")
    ax.tick_params(axis="both", length=0, pad=4, labelsize=8.7 if small else 9.3)
    ax.tick_params(axis="x", labelbottom=labels)
    ax.set_xlim(*limits)
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6 if small else 7, steps=[1, 2, 2.5, 4, 5, 10]))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=2 if small and error else 4, steps=[1, 2, 2.5, 4, 5, 10]))
    ax.yaxis.set_major_formatter(FuncFormatter(tick))
    ax.xaxis.set_major_formatter(FuncFormatter(tick))
    if error:
        ax.axhline(0, color="#8597a6", lw=.9, zorder=1.6)
        ax.set_facecolor("#fcfafd")
    ax.margins(y=.12)


def lines(ax, error_ax, time, k, g, dots=False):
    ax.plot(time, k, color=K, lw=2.15, marker="o" if dots else None, ms=3.5, zorder=2.5)
    ax.plot(time, g, color=G, lw=1.65, ls=(0, (4.6, 2.9)), marker="s" if dots else None,
            ms=3.2, markerfacecolor="white", zorder=3)
    error_ax.plot(time, k-g, color=ERR, lw=1.4, marker="o" if dots else None, ms=2.8)
    error_ax.fill_between(time, k-g, 0, color=ERR, alpha=.085, lw=0)


def case_chart(path, name, case, plan, pair, item, channels, fields):
    k, g = pair
    t = g["time_s"]
    dt = plan["dt_s"]
    edges = np.cumsum([s[0] for s in case["segments"]])*dt
    height = .95 + 1.71*len(fields)
    fig, grid = plt.subplots(len(fields), 2, figsize=(10.3, height),
                             gridspec_kw={"width_ratios": [1.52, 1], "wspace": .205, "hspace": .54})
    fig.subplots_adjust(left=.073, right=.975, top=1-.91/height, bottom=.48/height)
    fig.text(.019, 1-.24/height, name + "   " + case["name"], size=14, weight="bold", va="center")
    legend(fig, 1-.24/height)
    for row, (field, (a, b)) in enumerate(zip(fields, grid)):
        label, unit = channels[field]
        for ax in (a, b):
            frame(ax, (0., t[-1]), labels=row == len(fields)-1, error=ax is b)
            for x in edges[:-1]:
                ax.axvline(x, color="#9cadba", ls=(0, (2, 3)), lw=.8, zorder=1)
            if name == "D01":
                for end in edges[1:-1]:
                    ax.axvspan(end-plan["metrics"]["static_tail_ticks"]*dt, end, color=SHADE, lw=0)
            elif name in ("D07", "D08"):
                ax.axvspan(*np.array(plan["metrics"]["deceleration_ticks"])*dt, color=SHADE, lw=0)
            if case.get("score_after_tick"):
                ax.axvspan(0, dt*case["score_after_tick"], color="#eef1f4", lw=0)
        if name == "D02" and field == "w0":
            a.stairs(k["u0"], np.r_[0., t], color="#69818e", lw=1, ls=":", baseline=None)
        lines(a, b, t, k[field], g[field])
        a.set_title(f"{label}  /  {unit}", loc="left", weight="bold", pad=6, fontsize=10.8)
        b.set_title(f"误差  /  {unit}", loc="left", color=ERR, pad=6, fontsize=10.5)
        st = item["stats"][field]
        b.set_title(f"峰值  {st['peak']:.4g}", loc="right", pad=6, color=MUTED, fontsize=9.5)
        b.scatter(st["peak_s"], st["k_at_peak"]-st["g_at_peak"], s=21, facecolor="white",
                  edgecolor=ERR, lw=1.3, clip_on=False, zorder=4)
    for ax in grid[-1]:
        ax.set_xlabel("仿真时间 / s", color=MUTED, labelpad=3, fontsize=9.3)
    boxes = [ax.get_position() for ax in grid[0]]
    bounds = dict(x=[[box.x0, box.x1] for box in boxes], top=1-boxes[0].y1, bottom=grid[-1, 0].get_position().y0)
    fig.savefig(path)
    plt.close(fig)
    return bounds


def panels(path, pairs, channels, panels, title, row_height=2.79, diagnostic=False):
    rows = len(panels)//2
    height = .68 + rows*row_height
    fig = plt.figure(figsize=(10.7, height))
    fig.text(.02, 1-.25/height, title, size=14.5, weight="bold", va="center")
    if diagnostic:
        legend(fig, 1-.25/height, labels=("同拍误差  K − G", "变惯量贡献估算", "剩余误差"))
    else:
        legend(fig, 1-.25/height)
    for i, (name, field, desc, zoom) in enumerate(panels):
        k, g = pairs[name]
        t = g["time_s"]
        low, high = zoom or (0., t[-1])
        select = (t >= low-1e-10) & (t <= high+1e-10)
        x = .078 + .488*(i % 2)
        y = height - .97 - (i//2)*row_height
        h = row_height - 1.01
        a = fig.add_axes([x, (y-.65*h)/height, .408, .65*h/height])
        b = fig.add_axes([x, (y-h-.095)/height, .408, .35*h/height])
        frame(a, (low, high), labels=False, small=True)
        frame(b, (low, high), small=True, error=True)
        lines(a, b, t[select], k[field][select], g[field][select], dots=bool(zoom))
        a.set_title(f"{name}   {desc}  /  {channels[field][1]}", loc="left", fontsize=10.8, weight="bold", pad=7)
        if not diagnostic:
            b.set_ylabel("差", color=ERR, rotation=0, ha="center", va="center", fontsize=9.3)
            b.yaxis.set_label_coords(-.145, .5)
        b.set_xlabel("仿真时间 / s", color=MUTED, fontsize=8.7, labelpad=1.4)
        if zoom:
            edge = {"D02": .48 if low < .6 else .88, "D06": .56}[name]
            for ax in (a, b):
                ax.axvline(edge, ls=":", lw=1, color=MUTED)
    fig.savefig(path)
    plt.close(fig)


def draw(out, results, plan, pairs, channels, plots):
    folder = out/"curves"
    folder.mkdir(exist_ok=True)
    bounds = {key: case_chart(folder/f"{key}.png", key, plan["cases"][key], plan, pairs[key],
                              results["cases"][key], channels, fields) for key, fields in plots.items()}
    focus = [("D02", "thrust", "升速时的总推力", (.46, .56)), ("D06", "dr", "换向时的偏航角加速度", (.54, .64))]
    panels(folder/"transients.png", pairs, channels, focus, "阶跃与换向   /   逐拍放大", 3.32)
    panels(folder/"motor_edges.png", pairs, channels, [focus[0], ("D02", "thrust", "降速时的总推力", (.86, .96))],
           "D02   /   推力响应", 2.9)
    panels(folder/"yaw_edge.png", pairs, channels, [("D06", "r", "偏航角速度", (.54, .64)), focus[1]],
           "D06   /   第一次差动换向", 3.35)
    tilt = {}
    for name, field in (("D04", "dp"), ("D05", "dq")):
        rows = np.genfromtxt(out/"traces"/f"{name}_inertia.csv", delimiter=",", names=True)
        tilt[name] = ({field: rows["error_rad_s2"]},
                      {field: rows["estimate_rad_s2"], "time_s": rows["time_s"]})
    panels(folder/"inertia.png", tilt, channels,
           [("D04", "dp", "滚转角加速度差", None), ("D05", "dq", "俯仰角加速度差", None)],
           "旋翼转动惯量   /   诊断", 3.65, diagnostic=True)
    panels(folder/"coupling.png", pairs, channels,
           [("D07", "roll_deg", "前飞时的滚转角", None), ("D08", "pitch_deg", "侧飞时的俯仰角", None),
            ("D07", "ve", "前飞时的东向速度", None), ("D08", "vn", "侧飞时的北向速度", None)],
           "前飞与侧飞   /   交叉轴响应", 3.0)
    overview = [("D01", "thrust", "静态台架总推力", None), focus[0],
                ("D03", "dh", "高度变化", None), ("D04", "p", "滚转角速度", None),
                ("D05", "q", "俯仰角速度", None), ("D06", "dr", "偏航角加速度", None),
                ("D07", "vn", "前飞时的北向速度", None), ("D08", "fy", "侧飞时的桨盘阻力", None)]
    panels(folder/"overview.png", pairs, channels, overview, "X500   /   八组开环响应与误差")
    return bounds
