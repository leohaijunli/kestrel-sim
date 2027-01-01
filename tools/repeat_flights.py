"""Serial, isolated X500 trials. This command uploads and starts a mission on its own SITL only."""
import argparse
import csv
import hashlib
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time

from flight_report import LABELS, esc, generate, page, save_json
from sitl import ROOT, default_project, logs_root, main as sitl, read_home


def stats(rows):
    good = [r["summary"]["metrics"] for r in rows if r["ok"]]
    result = {}
    for name in LABELS:
        values = sorted(m[name] for m in good if name in m)
        if values:
            result[name] = dict(n=len(values), mean=statistics.mean(values),
                                sd=statistics.stdev(values) if len(values) > 1 else None,
                                min=values[0], max=values[-1])
    return result


def save_batch(out, rows, count):
    values = stats(rows)
    passed = sum(r["ok"] for r in rows)
    save_json(out / "batch.json", dict(requested=count, completed=len(rows), passed=passed,
                                       failed=len(rows)-passed, statistics=values, trials=rows))
    with (out / "batch.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, ["name", "ok", "error", *LABELS])
        writer.writeheader()
        for r in rows:
            writer.writerow(dict(name=r["name"], ok=r["ok"], error=r["error"],
                                 **r.get("summary", {}).get("metrics", {})))
    body = ('<section><h2>通过架次的离散程度</h2>标准差按样本计算。失败和缺测不作为零值。'
            '<table><tr><th>指标</th><th>样本</th><th>均值</th><th>标准差</th><th>最小</th><th>最大</th></tr>')
    for key, v in values.items():
        sd = "—" if v["sd"] is None else f'{v["sd"]:.4f}'
        body += (f'<tr><td>{LABELS[key]}</td><td>{v["n"]}</td><td>{v["mean"]:.4f}</td><td>{sd}</td>'
                 f'<td>{v["min"]:.4f}</td><td>{v["max"]:.4f}</td></tr>')
    body += ('</table></section><section><h2>逐次记录</h2><table><tr><th>架次</th><th>结果</th>'
             '<th>恢复 (ms)</th><th>矩形前 20 s (m)</th><th>其余矩形 (m)</th><th>诊断</th></tr>')
    for r in rows:
        name = r["name"]
        result = "通过" if r["ok"] else "失败"
        link = name + "/report.html" if (out/name/"report.html").is_file() else name + ".log"
        data = r.get("summary", {}).get("metrics", {})
        cells = "".join(f'<td>{data[k]:.3f}</td>' if k in data else "<td>—</td>"
                        for k in ("resume_ms", "entry_m", "rest_m"))
        body += (f'<tr><td><a href="{link}">{name}</a></td><td class="{"ok" if r["ok"] else "bad"}">{result}</td>'
                 f'{cells}<td>{esc(r["error"])}</td></tr>')
    body += '</table><p><a href="batch.csv">逐次数据</a>　<a href="batch.json">统计与任务记录</a></p></section>'
    title = f"X500　/　Box60 重复试飞　·　{passed} 次通过"
    subtitle = f"已结束 {len(rows)} / {count}　·　失败 {len(rows)-passed}　·　待执行 {count-len(rows)}"
    (out / "index.html").write_text(page(title, subtitle, body), encoding="utf-8")


def run_trials(out, count, fly):
    rows, seen, baseline = [], set(), None
    save_batch(out, rows, count)
    for i in range(1, count+1):
        name = f"run-{i:03}"
        row = dict(name=name, ok=False, error="")
        print(f"[{i}/{count}] {name}", flush=True)
        try:
            data = fly(out / name)
            row["summary"] = data
            if data["issues"]:
                raise ValueError(", ".join(data["issues"]))
            identity = (data["home"], data["mission"]["ids"], data["px4"], data["stamp"])
            if baseline is None:
                baseline = identity
            if baseline != identity:
                raise ValueError("Site, mission, PX4 version or clock mode changed")
            if data["ulog_sha256"] in seen:
                raise ValueError("Duplicate ULog")
            seen.add(data["ulog_sha256"])
            row["ok"] = True
        except KeyboardInterrupt:
            row["error"] = "Interrupted"
            raise
        except (OSError, subprocess.SubprocessError, ValueError, KeyError, IndexError, RuntimeError) as exc:
            row["error"] = str(exc)
            print(f"{name}: {exc}", file=sys.stderr)
        finally:
            rows.append(row)
            save_batch(out, rows, count)
    return 0 if all(r["ok"] for r in rows) else 1


def file_hash(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, default=os.getenv("PX4_BUILD"))
    parser.add_argument("--runs", type=int, default=20)
    parser.add_argument("--profile", choices=["debug", "release"], default="release")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--home-from", type=Path, default=default_project())
    parser.add_argument("--require-source-stamp", action="store_true")
    args = parser.parse_args(argv)
    if not args.px4 or args.runs < 1:
        parser.error("Supply --px4 BUILD or PX4_BUILD and positive --runs")
    out = (args.out or logs_root() / "repeat" / str(time.time_ns())).resolve()
    px4 = args.px4.expanduser().resolve()
    if (px4 / "build").is_dir() and not (px4 / "bin/px4").exists():
        px4 /= "build/px4_sitl_default"
    doctor = ["x500", "--profile", args.profile, "--px4", str(px4), "--continuous-orbit", "--home-from", str(args.home_from)]
    if args.require_source_stamp:
        doctor.append("--require-source-stamp")
    if sitl("doctor", doctor):
        return 1
    sim = Path(os.getenv("KESTREL_BIN_DIR", Path(os.getenv("CARGO_TARGET_DIR", ROOT / "target")) / args.profile))
    if not (sim / "kestrel_headless").is_file() and (ROOT / "bin/kestrel_headless").is_file():
        sim = ROOT / "bin"
    exe = (sim / "kestrel_headless").resolve()
    inputs = [exe, px4 / "bin/px4", ROOT / "config/x500_px4_gps.json", ROOT / "python/jsbsim_bridge.py"]
    try:
        out.mkdir(parents=True, exist_ok=False)
        save_json(out / "home.json", dict(home=read_home(args.home_from)))
        inputs.append(out / "home.json")
        hashes = {str(p): file_hash(p) for p in inputs}
        save_json(out / "inputs.json", hashes)
        print("Batch", out, flush=True)

        def fly(folder):
            if any(file_hash(path) != hashes[str(path)] for path in inputs):
                raise ValueError("Inputs changed during batch")
            command = [sys.executable, "-u", ROOT / "tools/x500_ci_flight.py", "--px4", px4,
                       "--sim", exe, "--home-from", out / "home.json", "--continuous-orbit", "--out", folder]
            with folder.with_suffix(".log").open("x", encoding="utf-8") as log:
                proc = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
            if proc.returncode:
                raise RuntimeError(f"Flight exited {proc.returncode}, see {folder.name}.log")
            return generate(folder, folder)

        return run_trials(out, args.runs, fly)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError) as exc:
        print(f"Cannot run batch: {exc}", file=sys.stderr)
        return 1
