#!/usr/bin/env python3
"""Build or serve the interactive HTML dashboard for a KestrelSim CSV log.

Usage:
    python monitor/monitor_gui.py [logs/kestrel_sim.csv] [--out report.html] [--no-open]
    python monitor/monitor_gui.py [logs/kestrel_sim.csv] --live [--host HOST] [--port PORT]
                                  [--interval MS] [--no-open]

Without ``--live`` the report is a single self-contained HTML file (no server,
no extra Python packages).  With ``--live`` a small local HTTP server serves
the dashboard and polls the CSV while the simulation is still running; the
page's Auto refresh toggle controls live updates.  Another CSV can always be
opened from the page (button or drag & drop) for client-side inspection.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import webbrowser
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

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


def open_target(uri, local_path=None):
    """Open a URI/file in the user's browser; prefer Windows browser from WSL."""
    is_wsl = False
    try:
        version = Path("/proc/version").read_text(encoding="utf-8", errors="ignore")
        is_wsl = "microsoft" in version.lower()
    except OSError:
        pass
    if is_wsl:
        try:
            target = uri
            if local_path is not None:
                target = subprocess.check_output(
                    ["wslpath", "-w", str(local_path)], text=True).strip()
            subprocess.Popen(
                ["cmd.exe", "/c", "start", "", target],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True
        except Exception:
            pass
    try:
        return webbrowser.open(uri)
    except Exception:
        return False


def build_report(csv_path, out_path=None, open_browser=False):
    payload = make_payload(csv_path)
    html = render_html(payload)
    if out_path is None:
        out_path = Path(csv_path).with_name("monitor_report.html")
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html, encoding="utf-8")
    if open_browser:
        open_target(out_path.resolve().as_uri(), local_path=out_path)
    return out_path


class LiveHandler(BaseHTTPRequestHandler):
    csv_path = ""
    live_config = {}
    server_version = "kestrel-sim-monitor/1.0"

    def log_message(self, fmt, *args):  # keep the terminal quiet
        pass

    def _send(self, code, body, content_type):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        route = urlsplit(self.path).path
        if route in ("/", "/index.html", "/monitor_report.html"):
            try:
                payload = make_payload(self.csv_path, self.live_config)
            except Exception:
                payload = empty_payload(self.csv_path, self.live_config)
            body = render_html(payload).encode("utf-8")
            self._send(200, body, "text/html; charset=utf-8")
        elif route == "/api/data":
            try:
                payload = make_payload(self.csv_path, self.live_config)
                body = json.dumps(payload, ensure_ascii=False,
                                  separators=(",", ":")).encode("utf-8")
                self._send(200, body, "application/json; charset=utf-8")
            except Exception as exc:
                body = json.dumps({"ok": False, "error": str(exc)}).encode("utf-8")
                self._send(503, body, "application/json; charset=utf-8")
        elif route == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self._send(404, b"not found", "text/plain; charset=utf-8")


def serve_live(csv_path, host, port, interval_ms, open_browser):
    live_config = {"endpoint": "/api/data", "interval_ms": max(250, interval_ms)}
    handler = type("BoundLiveHandler", (LiveHandler,), {
        "csv_path": str(Path(csv_path).resolve()),
        "live_config": live_config,
    })
    httpd = ThreadingHTTPServer((host, port), handler)
    actual_port = httpd.server_address[1]
    open_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    url = f"http://{open_host}:{actual_port}/"
    print(f"serving live dashboard at {url}")
    print(f"watching {csv_path} (refresh every {live_config['interval_ms']} ms); Ctrl+C to stop")
    if open_browser:
        open_target(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nlive dashboard stopped")
    finally:
        httpd.server_close()
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "csv", nargs="?",
        help="KestrelSim CSV (default: $KESTREL_LOG_DIR/kestrel_sim.csv, "
             "else logs/kestrel_sim.csv)",
    )
    parser.add_argument("--out", help="output HTML (default: <csv dir>/monitor_report.html)")
    parser.add_argument("--no-open", action="store_true",
                        help="do not open a browser window")
    parser.add_argument("--live", action="store_true",
                        help="serve a live-refreshing dashboard over local HTTP")
    parser.add_argument("--host", default="127.0.0.1",
                        help="live server bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8765,
                        help="live server port (default: 8765; 0 picks a free port)")
    parser.add_argument("--interval", type=int, default=1000,
                        help="live polling interval in ms (default: 1000)")
    args = parser.parse_args(argv)

    if args.csv:
        csv_path = Path(args.csv)
    else:
        log_dir = os.environ.get("KESTREL_LOG_DIR")
        csv_path = (Path(log_dir) if log_dir else REPO_ROOT / "logs") / "kestrel_sim.csv"
    if args.live:
        if args.out:
            parser.error("--out cannot be used with --live")
        return serve_live(csv_path, args.host, args.port, args.interval,
                          open_browser=not args.no_open)
    if not csv_path.is_file():
        parser.error(f"CSV not found: {csv_path}")
    out_path = build_report(csv_path, args.out, open_browser=not args.no_open)
    print(f"wrote {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
