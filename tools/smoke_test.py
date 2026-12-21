#!/usr/bin/env python3
"""Headless smoke test for KestrelSim.

Catches gross control-law regressions (e.g. the rate-control jitter that was
fixed by porting in the PX4 multirotor stack) before a human has to notice
them on screen. Intended to run in CI or right after touching anything under
`src/autopilot/`.

This script does not build anything itself - build `kestrel_headless` first:
    cargo build --release --bin kestrel_headless

It then runs that binary for a fixed duration against a config (defaulting
to the committed `config/kestrel_sim.json`, whose stock vehicle flies the
built-in "sweep" demo mission with no external ground station needed), and
checks the resulting CSV log for:

  1. the vehicle armed at some point;
  2. it left the ground (`on_ground` flipped to 0 at least once);
  3. the body rates over the tail of the run are not oscillating: the
     standard deviation of `p_rps`/`q_rps`/`r_rps` across the last
     `--tail-seconds` of simulated time stays under `--max-rate-std`
     (default 0.5 rad/s). A control-law regression that reintroduces a
     limit cycle shows up here as the std blowing up even though the mean
     rate is close to zero, which a human skimming a CSV can easily miss.

Usage:
    python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
    python tools/smoke_test.py --binary target/release/kestrel_headless.exe
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path


def default_binary() -> Path:
    exe = "kestrel_headless.exe" if sys.platform == "win32" else "kestrel_headless"
    for profile in ("release", "debug"):
        candidate = Path("target") / profile / exe
        if candidate.exists():
            return candidate
    return Path("target/release") / exe


def run_headless(binary: Path, config: Path, duration: float) -> None:
    cmd = [str(binary), "--config", str(config), "--duration", str(duration)]
    print(f"+ {' '.join(cmd)}", file=sys.stderr)
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=duration + 60.0)
    sys.stderr.write(result.stderr)
    if result.returncode != 0:
        raise SystemExit(f"kestrel_headless exited with code {result.returncode}")


def load_rows(log_path: Path) -> list[dict[str, str]]:
    if not log_path.exists():
        raise SystemExit(
            f"no CSV log found at {log_path} - does the config's \"log_csv\" "
            "field point here?"
        )
    with log_path.open(newline="") as f:
        return list(csv.DictReader(f))


def check_rows(rows: list[dict[str, str]], tail_seconds: float, max_rate_std: float) -> list[str]:
    failures: list[str] = []
    if not rows:
        return ["CSV log is empty"]

    if not any(row["armed"] == "1" for row in rows):
        failures.append("vehicle never armed during the run")

    if not any(row["on_ground"] == "0" for row in rows):
        failures.append("vehicle never left the ground (on_ground stayed 1)")

    last_time = float(rows[-1]["time_s"])
    tail = [row for row in rows if last_time - float(row["time_s"]) <= tail_seconds]
    for axis in ("p_rps", "q_rps", "r_rps"):
        values = [float(row[axis]) for row in tail]
        if len(values) < 2:
            continue
        std = statistics.pstdev(values)
        if std > max_rate_std:
            failures.append(
                f"{axis} standard deviation over the last {tail_seconds:.0f}s "
                f"is {std:.3f} rad/s, over the {max_rate_std:.3f} rad/s threshold "
                "(possible rate-loop oscillation / limit cycle)"
            )
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--config", type=Path, default=Path("config/kestrel_sim.json"))
    parser.add_argument("--binary", type=Path, default=None)
    parser.add_argument("--duration", type=float, default=90.0)
    parser.add_argument("--tail-seconds", type=float, default=15.0)
    parser.add_argument("--max-rate-std", type=float, default=0.5)
    args = parser.parse_args()

    binary = args.binary or default_binary()
    if not binary.exists():
        raise SystemExit(
            f"{binary} not found - build it first: "
            "cargo build --release --bin kestrel_headless"
        )
    if not args.config.exists():
        raise SystemExit(f"config not found: {args.config}")

    with tempfile.TemporaryDirectory() as tmp_dir:
        # Point the run at a throwaway log via a scratch config copy so the
        # committed config/kestrel_sim.json (and its log file) are never
        # touched by running this script.
        log_path = Path(tmp_dir) / "smoke_test.csv"
        cfg = json.loads(args.config.read_text())
        cfg["log_csv"] = str(log_path)
        tmp_config = Path(tmp_dir) / "smoke_test_config.json"
        tmp_config.write_text(json.dumps(cfg))

        run_headless(binary, tmp_config, args.duration)
        rows = load_rows(log_path)

    failures = check_rows(rows, args.tail_seconds, args.max_rate_std)
    if failures:
        print("SMOKE TEST FAILED:")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"SMOKE TEST PASSED ({len(rows)} rows, {args.duration:.0f}s simulated)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
