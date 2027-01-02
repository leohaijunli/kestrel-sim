#!/usr/bin/env python3
"""Open CSV data in native Studio. --out or --no-open exports a file offline."""
import argparse
import json
import math
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

try:
    from .monitor_analysis import analyze, load_csv
except ImportError:  # run directly as a script: python monitor/monitor_gui.py
    from monitor_analysis import analyze, load_csv

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CSV = REPO_ROOT / "logs" / "kestrel_sim.csv"
TEMPLATE = Path(__file__).with_name("dashboard_template.html")


def _r(value, digits=3):
    return None if value is None else round(value, digits)


def _timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _sample_out(sample):
    return {
        "t": _r(sample["t"]),
        "n": _r(sample["n"]),
        "e": _r(sample["e"]),
        "alt": _r(sample["alt"]),
        "ground": _r(sample["ground"], 0),
        "armed": _r(sample["armed"], 0),
        "mode": sample.get("mode") or "",
        "vehicle": sample.get("vehicle") or "",
        "speed": _r(sample.get("speed"), 2),
        "vspeed": _r(sample.get("vspeed"), 2),
        "throttle": _r(sample.get("throttle"), 3),
    }


def _summary(stats):
    last = stats["last"]
    return {
        "rows": stats["rows"],
        "vehicles": stats["vehicles"],
        "duration_s": _r(stats["duration_s"]),
        "t_start": _r(stats["t_start"]) if math.isfinite(stats["t_start"]) else None,
        "t_end": _r(stats["t_end"]) if math.isfinite(stats["t_end"]) else None,
        "max_alt": {
            "t": _r(stats["max_alt"]["t"]),
            "alt": _r(stats["max_alt"]["alt"]),
        },
        "min_alt": _r(stats["min_alt"]["alt"]),
        "airborne_samples": stats["airborne_samples"],
        "ground_samples": stats["ground_samples"],
        "air_seconds": _r(stats["air_seconds"]),
        "armed_seconds": _r(stats["armed_seconds"]),
        "path_length": _r(stats["path_length"]),
        "max_speed": {
            "t": _r(stats["max_speed"]["t"]),
            "speed": _r(stats["max_speed"]["speed"]),
        },
        "max_climb": _r(stats["max_climb"]["vspeed"]),
        "max_sink": _r(stats["max_sink"]["vspeed"]),
        "throttle_avg": _r(stats["throttle_avg"], 4),
        "modes": stats["modes"],
        "cells_count": len(stats["cells"]),
        "bounds": {k: _r(v) for k, v in stats["bounds"].items()},
        "last": _sample_out(last),
    }


def make_payload(csv_path, live=None):
    """Analyze ``csv_path`` and return the JSON payload embedded/served."""
    path = Path(csv_path)
    data = load_csv(str(path))
    stats = analyze(data)
    stat = path.stat()
    payload = {
        "file": path.name,
        "generated": _timestamp(),
        "revision": f"{stat.st_mtime_ns}:{stat.st_size}",
        "stats": _summary(stats),
        "samples": [_sample_out(sample) for sample in data],
    }
    if live is not None:
        payload["live"] = live
    return payload


def empty_payload(csv_path, live=None):
    payload = {
        "file": Path(csv_path).name,
        "generated": _timestamp(),
        "revision": None,
        "stats": None,
        "samples": [],
    }
    if live is not None:
        payload["live"] = live
    return payload


def render_html(payload):
    blob = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
    # Keep the JSON safe inside <script> and avoid accidental HTML parsing.
    blob = blob.replace("</", "<\\/").replace("\u2028", "\\u2028").replace("\u2029", "\\u2029")
    template = TEMPLATE.read_text(encoding="utf-8")
    if "__INITIAL_DATA__" not in template:
        raise RuntimeError(f"template is missing __INITIAL_DATA__: {TEMPLATE}")
    return template.replace("__INITIAL_DATA__", blob)


def build_report(csv_path, out_path=None, open_browser=False):
    payload = make_payload(csv_path)
    html = render_html(payload)
    if out_path is None:
        out_path = Path(csv_path).with_name("monitor_report.html")
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html, encoding="utf-8")
    if open_browser:
        launch_studio(csv_path, live=False)
    return out_path


def launch_studio(csv_path, live):
    tools = str(REPO_ROOT / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    from kestrel import studio
    return studio(csv=csv_path, live=live)


def serve_live(csv_path, host=None, port=None, interval_ms=1000, open_browser=True):
    """Compatibility entry point. The Studio live monitor has no HTTP server."""
    if not open_browser:
        raise ValueError("Live monitoring requires a Studio window")
    return launch_studio(csv_path, live=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv", nargs="?", help="KestrelSim CSV")
    parser.add_argument("--live", action="store_true", help="auto-refresh in Studio")
    parser.add_argument("--out", help="export a standalone HTML report without opening it")
    parser.add_argument("--no-open", action="store_true", help="export offline instead of showing Studio")
    for name in ("--host", "--port", "--interval"):
        parser.add_argument(name, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.host or args.port or args.interval:
        print("Studio uses a one-second refresh. HTTP and interval flags are ignored.", file=sys.stderr)
    path = Path(args.csv) if args.csv else Path(os.environ.get("KESTREL_LOG_DIR", REPO_ROOT / "logs")) / "kestrel_sim.csv"
    if args.out or args.no_open:
        if args.live:
            parser.error("Use --live for Studio or --out/--no-open for an offline report")
        if not path.is_file():
            parser.error(f"CSV not found: {path}")
        print(f"wrote {build_report(path, args.out)}")
        return 0
    return launch_studio(path, args.live)


if __name__ == "__main__":
    sys.exit(main())
