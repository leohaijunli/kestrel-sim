"""Portable flight debrief. Rebuild from ULog and simulator truth without a browser service."""
import argparse
import csv
import html
import json
import math
from pathlib import Path
import sys
import tempfile

from ulog_align import align_run

LABELS = {
    "duration_s": "解锁时长 (s)", "xy_m": "EKF 相对水平 RMSE (m)",
    "z_m": "EKF 相对垂直 RMSE (m)", "velocity_mps": "EKF 速度 RMSE (m/s)",
    "orbit_m": "盘旋半径 RMSE (m)", "box_m": "矩形横向 RMSE (m)",
    "entry_m": "矩形前 20 s RMSE (m)", "rest_m": "矩形其余航段 RMSE (m)",
    "height_m": "巡航高度 RMSE (m)", "landing_m": "落点偏差 (m)",
    "resume_ms": "盘旋完成至恢复指令返回 (ms)", "rollout_m": "接地滑行 (m)",
    "sink_mps": "接地前下沉速度 (m/s)", "bounces": "弹跳次数",
}
CSS = """
*{box-sizing:border-box}body{background:#eff3f6;color:#17324a;font:15px/1.55 system-ui,'Microsoft YaHei',sans-serif;margin:0}
main{max-width:1150px;margin:auto;padding:30px 22px}header{background:#102e46;color:white;padding:25px 30px;border-radius:13px}
h1{font-size:29px;line-height:1.22;margin:14px 0}h2{font-size:18px;margin:0 0 12px}
header small{letter-spacing:2px;color:#7bdece}section,article{background:white;border:1px solid #dae5ec;border-radius:12px;padding:20px;overflow:auto}
section,.grid{margin:16px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,224px),1fr));gap:12px}
b{display:block;font-size:26px;color:#08766c}table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;white-space:nowrap}
td,th{text-align:left;padding:8px;border-bottom:1px solid #e1eaee}th{color:#40627a;font-size:13px}
.bad{color:#ad3826;background:#fff2e9}.ok{color:#096555}svg{width:100%;max-height:360px}a{color:#006989}
p{overflow-wrap:anywhere;margin:7px 0}article,section{break-inside:avoid}
@media print{body{background:white}main{padding:0}header{color:#122d42;background:white}header small{color:#126e67}}
"""
esc = html.escape


def save_json(path, obj):
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def read_optional(path):
    return json.loads(path.read_text(encoding="utf-8-sig")) if path.is_file() else {}


def page(title, subtitle, body):
    return f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>{esc(title)}</title>
<style>{CSS}</style><main><header><small>KESTREL SIM　 /　 PX4 SITL</small>
<h1>{esc(title)}</h1>{esc(subtitle)}</header>{body}</main></html>"""


def chart(title, points, equal=False, guide=None):
    """Min/max decimation preserves narrow peaks on time series."""
    if not points:
        return ""
    xs, ys = zip(*(points + (guide or [])))
    x0, y0 = min(xs), min(ys)
    dx, dy = max(max(xs) - x0, 1e-5), max(max(ys) - y0, 1e-5)
    sx, sy = 434 / dx, 204 / dy
    if equal:
        sx = sy = min(sx, sy)
    def x(v):
        return 275 + (v - x0 - dx/2)*sx
    def y(v):
        return 119 - (v - y0 - dy/2)*sy
    def line(pts, color, dash=""):
        coords = " ".join(f"{x(a):.2f},{y(b):.2f}" for a, b in pts)
        return f'<polyline points="{coords}" stroke="{color}" stroke-width="1.9" fill="none" {dash}/>'
    axes = []
    for i in range(5):
        a, b = x0 + dx*i/4, y0 + dy*i/4
        axes.append(f'<path stroke="#deeaed" d="M{x(a)} 14V224 M54 {y(b)}H496"/>'
                    f'<text x="{x(a)}" y="243" text-anchor="middle">{a:.1f}</text>'
                    f'<text x="48" y="{y(b)+4}" text-anchor="end">{b:.2f}</text>')
    step = max(1, len(points)//400)
    if equal:
        path = points[::step] + [points[-1]]
    else:
        path = []
        for i in range(0, len(points), step):
            chunk = points[i:i+step]
            path.extend(sorted([f(chunk, key=lambda p: p[1]) for f in (min, max)]))
    drawing = (line(guide, "#e39034", 'stroke-dasharray="5 4"') if guide else "") + line(path, "#087b81")
    return (f'<article><h2>{esc(title)}</h2><svg viewBox="0 0 515 253" fill="#547188" font-size="11">'
            + "".join(axes) + drawing + "</svg></article>")


def read_series(path, start_us):
    points = []
    with path.open(encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            t = (int(row["sim_us"]) - start_us) / 1e6
            n, e, d, en, ee = (float(row[k]) for k in
                                ("truth_n_m", "truth_e_m", "truth_d_m", "ekf_n_m", "ekf_e_m"))
            if not all(map(math.isfinite, (t, n, e, d, en, ee))) or (points and t <= points[-1][0]):
                raise ValueError("Invalid or non-monotone aligned signal")
            if not points:
                n0, e0, d0 = en-n, ee-e, d
            points.append((t, n, e, d0-d, math.hypot(en-n-n0, ee-e-e0)))
    if not points:
        raise ValueError("No aligned samples")
    return points


def box_error(n, e):
    if 0 <= n <= 120 and -80 <= e <= 0:
        return min(n, 120-n, -e, 80+e)
    return math.hypot(max(0, -n, n-120), max(0, e, -80-e))


def orbit_delay(evidence):
    events = {event["event"]: event for event in evidence.get("events", [])}
    if "mode_auto_mission" not in events or "orbit_complete" not in events:
        return None
    return (events["mode_auto_mission"]["mono_ns"] - events["orbit_complete"]["mono_ns"]) / 1e6


def assess(a, pts, evidence, launch):
    w, m = a["primary_window"], a["mission"]
    issues = []
    def check(ok, label):
        if not ok:
            issues.append(label)
    check(not w["failsafe_samples"], "飞行中触发失效保护")
    check(not w["gcs_lost_samples"], "地面站断联")
    check(not a["ulog_dropouts"], "ULog 记录中断")
    check(len(a["arming"]["intervals"]) == 1, "存在多个解锁时段")
    check(m["valid"] and not m["failed"] and len(m["ids"]) == 1, "任务无效、变更或执行失败")
    xy = a["alignment"]["estimator_vs_truth"]["position_velocity"]
    check(xy["xy_valid_all"] and xy["z_valid_all"], "位置估计存在无效样本")
    metrics = dict(duration_s=w["duration_s"], xy_m=xy["relative_xy_m"]["rms"],
                   z_m=xy["relative_z_m"]["rms"], velocity_mps=xy["velocity_3d_mps"]["rms"])
    phases = {p["name"]: (p["start_us"] - w["arm_us"])/1e6 for p in a["phases"]}
    is_box = a["vehicle"] == "x500"
    if is_box or m["counts"] != [3]:
        check(w["disarm_reason"] == 6 and m["finished"], "未确认任务完成并落地自动上锁")
    if is_box:
        continuous = "orbit_continuous" in phases
        home = a.get("origin", {}).get("config_home") or {}
        site = evidence.get("site", {})
        readback = (m["ids"] == [evidence.get("verified_mission_id")]
                    and all(k in home and home[k] == site.get(k) for k in ("lat_deg", "lon_deg")))
        if continuous and "orbit_epoch_us" in evidence:
            orbit_start = next(p["start_us"] for p in a["phases"] if p["name"] == "orbit_continuous")
            readback = readback and 0 <= orbit_start - evidence["orbit_epoch_us"] <= 250_000
        verified = (a["airframe"] == 4001 and m["counts"] == [31] and len(m["ids"]) == 1
                    and (readback or (not continuous and m.get("logged_box_route"))))
        check(verified, "无法核实 Box60 航线，仅提供通用指标")
        if launch.get("continuous_orbit") or evidence:
            check(continuous, "未进入连续盘旋")
            delay = orbit_delay(evidence)
            check(delay is not None and delay >= 0 and not evidence.get("error"), "缺少盘旋衔接记录或执行失败")
            if delay is not None:
                metrics["resume_ms"] = delay
            events = {event["event"]: event for event in evidence.get("events", [])}
            check(events.get("orbit_complete", {}).get("progress_deg", 0) >= 360
                  and events.get("mission_resume_seq", {}).get("seq") == 26
                  and any(e.get("event") == "command_ack" and e.get("command") == 34
                          and e.get("result") == 0 for e in evidence.get("events", [])),
                  "未确认盘旋指令、一整圈或恢复航点")
            check(readback, "回读任务或起点与日志不符")
        if not verified:
            return metrics, issues
        start = phases.get("orbit_continuous", phases.get("orbit_discrete"))
        box, rtl = phases.get("box_pattern"), phases.get("rtl_landing")
        if None in (start, box, rtl) or not start < box < rtl:
            issues.append("缺失盘旋、矩形或返航航段")
        else:
            errors = {k: [] for k in ("height_m", "box_m", "entry_m", "rest_m", "orbit_m")}
            for t, n, e, h, _ in pts:
                if start <= t < rtl:
                    errors["height_m"].append(h - 60)
                    if t >= box:
                        err = box_error(n, e)
                        errors["box_m"].append(err)
                        errors["entry_m" if t < box + 20 else "rest_m"].append(err)
                    elif continuous:
                        errors["orbit_m"].append(math.hypot(n, e-30) - 30)
            for key, values in errors.items():
                if values:
                    metrics[key] = math.sqrt(sum(x*x for x in values)/len(values))
                elif key != "orbit_m" or continuous:
                    issues.append(f"航段缺少采样点（{LABELS[key]}）")
            metrics["landing_m"] = math.hypot(*pts[-1][1:3])
            check(pts[0][0] <= .05 and w["duration_s"] - pts[-1][0] < .1, "真值未覆盖解锁时段")
    else:
        check(a["airframe"] == 1032 and m["counts"] in ([3], [8]), "未识别 Kestrel-E 任务")
        fw = a.get("fw_metrics", {})
        if m["counts"] == [8]:
            landing = fw.get("landing") or {}
            check(len(phases) == 8 and landing.get("disarm_reason") == 6, "缺少完整着陆记录")
            if landing:
                metrics.update(rollout_m=landing["rollout_m"], sink_mps=landing["sink_before_contact_mps"],
                               bounces=landing["bounces"])
        elif m["counts"] == [3]:
            check(fw.get("first_turn_s") is not None, "未确认固定翼盘旋完成")
            if launch.get("headless") and launch.get("route") in ("local", "east", "north"):
                check(fw.get("second_turn_s") is not None, "未确认脚本第二圈完成")
    return metrics, issues


def generate(run, dest, *, native=False):
    run, dest = Path(run).resolve(), Path(dest).resolve()
    dest.mkdir(exist_ok=True, parents=True)
    # A report is one set. Never let an older HTML page link to another flight's data.
    with tempfile.TemporaryDirectory(dir=dest, prefix=".debrief-") as tmp:
        stage = Path(tmp)
        result = _render(run, stage, native=True) if native else _render(run, stage)
        publish(stage, dest, native=native)
    print("Report", dest / ("summary.json" if native else "report.html"), flush=True)
    if result["issues"]:
        print("Review: " + " / ".join(result["issues"]), file=sys.stderr)
    return result


def publish(stage, dest, *, native=False):
    # Exclude concurrent publishers. Move the old page away first and publish it last.
    names = ("aligned_50hz.csv", "aligned.json", "summary.json", "report.html")
    backup = dest / ".debrief-backup"
    try:
        backup.mkdir()
    except FileExistsError:
        raise ValueError(f"Report busy or interrupted. Inspect {backup} before retrying.") from None
    saved, written = [], []
    try:
        for name in reversed(names):
            path = dest / name
            if path.is_file():
                path.replace(backup / name)
                saved.append(name)
            elif path.exists():
                raise ValueError(f"Expected a file at {path}")
        for name in names:
            if native and name == "report.html":
                continue
            (stage / name).replace(dest / name)
            written.append(name)
    except BaseException:
        for name in reversed(written):
            (dest / name).unlink()
        for name in reversed(saved):
            (backup / name).replace(dest / name)
        backup.rmdir()
        raise
    for name in saved:
        (backup / name).unlink()
    backup.rmdir()


def _render(run, dest, *, native=False):
    aligned = align_run(run, dest / "aligned_50hz.csv")
    save_json(dest / "aligned.json", aligned)
    w, m = aligned["primary_window"], aligned["mission"]
    pts = read_series(dest / "aligned_50hz.csv", w["arm_us"])
    launch = read_optional(run / "launch.json")
    evidence = read_optional(run / "orbit-evidence.json")
    metrics, issues = assess(aligned, pts, evidence, launch)
    home = aligned["origin"].get("config_home") or aligned["origin"].get("px4_home", {})
    summary = dict(vehicle=aligned["vehicle"], backend=aligned["backend"], mission=m, home=home,
                   px4=aligned["px4_version"], ulog_sha256=aligned["ulog_sha256"],
                   stamp=launch.get("stamp", "unknown"), metrics=metrics, issues=issues)
    save_json(dest / "summary.json", summary)
    if native:
        return summary
    title = f'{aligned["vehicle"].upper()}　/　飞行分析'
    subtitle = f'{aligned["backend"]}　·　{run.name}　·　PX4 {str(aligned["px4_version"])[:12]}　·　{summary["stamp"]}'
    status = "、".join(issues) if issues else "记录检查通过"
    body = f'<section class="{"bad" if issues else "ok"}">{esc(status)}</section>'
    body += '<div class="grid">' + "".join(
        f'<article>{LABELS[k]}<b>{v:.3f}</b></article>' for k, v in metrics.items()) + "</div>"
    route = [(e, n) for _, n, e, _, _ in pts]
    guide = None
    if "box_m" in metrics:
        guide = [(30*(1-math.cos(t/50*math.tau)), 30*math.sin(t/50*math.tau)) for t in range(51)]
        guide += [(0,120),(-80,120),(-80,0),(0,0)]
    body += '<div class="grid">' + chart("水平航迹  ·  东 / 北 (m)", route, True, guide)
    body += chart("相对高度 (m)  ·  时间 (s)", [(r[0], r[3]) for r in pts]) + "</div>"
    body += chart("EKF 相对水平误差 (m)  ·  时间 (s)", [(r[0], r[4]) for r in pts])
    phases = aligned["phases"] if aligned["vehicle"] != "x500" or "box_m" in metrics else []
    rows = "".join(f'<tr><td>{esc(p["name"])}</td><td>{(p["start_us"]-w["arm_us"])/1e6:.3f}</td>'
                   f'<td>{p["duration_s"]:.3f}</td></tr>' for p in phases)
    body += f'<section><h2>任务阶段</h2><table><tr><th>阶段</th><th>解锁后 (s)</th><th>时长 (s)</th></tr>{rows}</table></section>'
    body += (f'<section><h2>试验条件</h2><p>任务 ID　{esc(str(m["ids"]))}　·　解锁拒绝 {aligned["arming"]["denied_attempts"]} 次'
             f'　·　ULog 中断 {aligned["ulog_dropouts"]} 次</p><p>原点　{esc(str(home))}</p>'
             '<p>航迹采用仿真真值，高度相对首个对齐点。EKF 位置误差已扣除起始偏移。曲线按仿真时钟对齐至 50 Hz。</p>'
             '<p>记录检查仅覆盖任务与日志状态。误差数值供工程评估，未设置性能合格阈值。</p>'
             '<a href="aligned.json">完整指标</a>　<a href="aligned_50hz.csv">对齐数据</a></section>')
    (dest / "report.html").write_text(page(title, subtitle, body), encoding="utf-8")
    return summary


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--native", action="store_true", help="only write Studio data files")
    args = parser.parse_args(argv)
    try:
        if not args.run.is_dir():
            parser.error("Expected a flight archive directory")
        return int(bool(generate(args.run, args.out or args.run, native=args.native)["issues"]))
    except (OSError, KeyError, ValueError, RuntimeError, IndexError) as exc:
        print(f"Cannot analyze {args.run}: {exc}. No new report. Do not use previous results.", file=sys.stderr)
        return 1
