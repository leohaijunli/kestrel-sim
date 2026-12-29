"""Verify X500 truth sends against the complete 250 Hz armed tick grid and uORB snapshot."""

import argparse
import csv
import json
from pathlib import Path
import re
import numpy as np
from pyulog import ULog


def verify(folder):
    metrics = json.loads((folder / "performance.json").read_text())
    start, end = metrics["window_us"]
    if "vehicle=0 interval_us=Some(5000)" not in (folder / "simlog").read_text():
        raise ValueError("No 200 Hz request recorded")
    ticks = np.arange((start + 3999) // 4000, (end + 3999) // 4000)
    expected = ticks[ticks * 4000 // 5000 != (ticks - 1) * 4000 // 5000]
    # Ignore a potential unfinished final buffered line after SITL shutdown.
    with (folder / "hil_truth.csv").open() as stream:
        sent = [
            (int(r[1]), int(r[2]))
            for r in csv.reader(stream)
            if len(r) == 3 and r[0] == "0" and r[2] and start <= int(r[2]) < end
        ]
    actual, times = np.array(sent).T
    if not np.array_equal(actual, expected) or not np.array_equal(times, expected * 4000):
        raise ValueError("Missing, duplicate or mistimed truth sends")
    snapshot = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", (folder / "rates.txt").read_text())
    topics = [
        "vehicle_" + s + "_groundtruth"
        for s in ("attitude", "angular_velocity", "local_position", "global_position")
    ]
    rates = {}
    for name in topics + ["sensor_gyro", "sensor_accel"]:
        match = re.search(r"\b" + name + r"\s+0\s+\d+\s+(\d+)", snapshot)
        if not match:
            raise ValueError("Missing topic " + name)
        rates[name] = int(match[1])
    # PX4 logged_topics.cpp decimates each ULog topic separately.
    (log,) = folder.glob("log/*/*.ulg")
    logged = ULog(str(log), topics)
    seconds = (end - start) / 1e6
    log_rates = {}
    for name in topics:
        t = logged.get_dataset(name).data["timestamp"]
        log_rates[name] = np.count_nonzero((t >= start) & (t < end)) / seconds
    return dict(
        seconds=seconds,
        expected=len(expected),
        sent=len(sent),
        tx_hz=len(sent) / seconds,
        grid_verified=True,
        tx_gap_us={str(k): int(v) for k, v in zip(*np.unique(np.diff(times), return_counts=True))},
        uorb_snapshot_hz=rates,
        ulog_recorded_hz=log_rates,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    result = verify(cli.parse_args().folder)
    print(json.dumps(result, indent=2))
