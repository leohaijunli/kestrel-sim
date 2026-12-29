"""V&V 0.3: measure actual timestamps, do not reconstruct releases from sleep times."""

import argparse
import csv
import json
from pathlib import Path
import re
import sys
import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import x500_hil_trace
import x500_metrics
import x500_timing

PERIOD = 4_000_000


def window(d):
    (log,) = d.glob("log/*/*.ulg")
    v = ULog(str(log), ["vehicle_status"]).get_dataset("vehicle_status").data
    armed = v["arming_state"] == 2
    start = int(v["armed_time"][armed][0])
    end = int(
        v["timestamp"][(v["timestamp"] > v["timestamp"][armed][-1]) & (v["arming_state"] == 1)][0]
    )
    return start, end


def timing(ns):
    if len(ns) == 0 or np.any(ns < 0):
        raise ValueError("Invalid wall-clock measurements")
    return dict(
        n=len(ns),
        mean_ms=float(ns.mean() / 1e6),
        max_ms=float(ns.max() / 1e6),
        **{
            k: float(np.percentile(ns, q) / 1e6)
            for k, q in (("p50_ms", 50), ("p95_ms", 95), ("p99_ms", 99), ("p999_ms", 99.9))
        },
        **{f"gt{v}": int(np.count_nonzero(ns > v * 1_000_000)) for v in (4, 5, 8, 24)},
    )


def intervals(sim, wall, strict=False):
    sim_step = np.diff(sim)
    gaps = int(np.sum(sim_step != 4000))
    if strict and gaps:
        raise ValueError("Non-sequential simulator clock")
    if not np.all(np.diff(wall) > 0):
        raise ValueError("Nonmonotonic event times")
    dt = np.diff(wall)[sim_step == 4000]
    return dict(
        invalid_pairs=gaps,
        period=timing(dt),
        jitter=timing(abs(dt - PERIOD)),
        rms_jitter_ms=float(np.sqrt(np.mean((dt / 1e6 - 4) ** 2))),
    )


def profile(d):
    mission = x500_metrics.analyze(d, export=True)
    mission["cpu_pct_core"] = mission["cpu_s"] / mission["wall_s"] * 100
    start, end = window(d)
    result = dict(mission=mission, window_us=[start, end])

    def stage(name):
        rows = np.fromfile(d / f"stage_{name}.bin", dtype="<i8").reshape(-1, 4)
        return rows[(rows[:, 0] >= start) & (rows[:, 0] < end)]

    imu, out = stage("imu_begin"), stage("output_end")
    result["px4_imu"] = intervals(imu[:, 0], imu[:, 1])

    def unique(a):
        _, ix, c = np.unique(a[:, 0], return_index=True, return_counts=True)
        return a[ix[c == 1]]

    a, b = unique(imu), unique(out)
    t, i, j = np.intersect1d(a[:, 0], b[:, 0], assume_unique=True, return_indices=True)
    delta = b[j, 1] - a[i, 1]
    result["imu_to_output"] = dict(
        imu_rows=len(imu),
        output_rows=len(out),
        reversed=int(sum(delta < 0)),
        **timing(delta[delta >= 0]),
    )
    if (d / "physics.csv").exists():
        rows = np.loadtxt(x500_timing.trace_rows(d / "physics.csv"), delimiter=",", dtype=np.int64)
        times, wall = rows[:, 1] // 1000, rows[:, 2]
        backend = rows[(times >= start) & (times < end), 3]
    else:
        with (d / "rust_hil.csv").open() as f:
            samples = [
                (int(row[2]), int(row[4]))
                for row in csv.reader(line for line in f if line.endswith("\n"))
                if len(row) == 5 and row[0] == "S" and row[1] == "0"
            ]
        times, wall = np.array(samples, dtype=np.int64).T
        rows = np.loadtxt(
            x500_timing.trace_rows(d / "scheduler.csv"), delimiter=",", dtype=np.int64
        )
        backend = rows[(rows[:, 0] * 4000 >= start) & (rows[:, 0] * 4000 < end), 3]
        result["hil"] = x500_hil_trace.analyze(d)
    mask = (times >= start) & (times < end)
    sim, stamp = times[mask], wall[mask]
    if sim[0] - start >= 4000 or end - sim[-1] > 4000 or len(backend) != len(sim):
        raise ValueError("Incomplete armed interval")
    result["simulator"] = intervals(sim, stamp, strict=True)
    result["simulator"]["backend"] = timing(backend)
    result["simulator"]["clock_rtf"] = (
        (int(sim[-1]) - int(sim[0])) * 1000 / (int(stamp[-1]) - int(stamp[0]))
    )
    result["detail_us"] = x500_timing.analyze(d)
    np.savetxt(
        d / "cadence.csv",
        np.column_stack((sim[1:] - start, np.diff(stamp), backend[1:])),
        fmt="%d",
        delimiter=",",
        header="elapsed_us,period_ns,backend_ns",
        comments="",
    )
    (d / "performance.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    for folder in parser.parse_args().folders:
        v = profile(folder)
        print(folder, v["mission"], v["simulator"])
