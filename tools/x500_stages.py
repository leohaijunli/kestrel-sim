"""Compare PX4 SITL stages in host microseconds by unique simulation sample."""
from pathlib import Path
import argparse
import json
import numpy as np
from pyulog import ULog
from x500_timing import summary


def window(folder):
    log, = folder.glob("log/*/*.ulg")
    s = ULog(str(log), ["vehicle_status"]).get_dataset("vehicle_status").data
    armed = s["arming_state"] == 2
    end = s["timestamp"][(s["timestamp"] > s["timestamp"][armed][-1])
                         & (s["arming_state"] == 1)][0]
    return int(s["armed_time"][armed][0]), int(end)


def unique(rows):
    _, idx, counts = np.unique(rows[:, 0], return_index=True, return_counts=True)
    return rows[idx[counts == 1]]


def stats(ns):
    return dict(**summary(ns), over_24ms=int((ns > 24000000).sum())) if len(ns) else None


def analyze(folder):
    start, end = window(folder)
    stages, counts = {}, {}
    for path in sorted(folder.glob("stage_*.bin")):
        name = path.stem[6:]
        rows = np.fromfile(path, dtype="<i8").reshape(-1, 4)
        rows = rows[(rows[:, 0] >= start) & (rows[:, 0] < end)]
        stages[name] = unique(rows)
        counts[name] = dict(rows=len(rows), unique=len(stages[name]))
    chain = "imu_begin sensor_begin gyro_pub angular_pub rate_start torque_pub alloc_start motors_pub output_begin output_end".split()
    pairs = list(zip(chain, chain[1:])) + [
        ("imu_begin", "output_end"), ("pid_start", "pid_end"),
        ("pos_start", "pos_end"), ("att_start", "att_end")]
    if "sender_wake" in stages:
        pairs.append(("output_end", "sender_wake"))
    if "barrier_begin" in stages:
        pairs.extend([("output_end", "barrier_begin"), ("barrier_begin", "sender_wake")])
    spans = {}
    for first, last in pairs:
        a, b = stages[first], stages[last]
        _, i, j = np.intersect1d(a[:, 0], b[:, 0], assume_unique=True, return_indices=True)
        wall = b[j, 1] - a[i, 1]
        cpu = b[j, 2] - a[i, 2]
        same = (a[i, 3] == b[j, 3]) & (wall >= 0) & (cpu >= 0)
        spans[first + "-" + last] = dict(wall=stats(wall[wall >= 0]),
            reversed=int((wall < 0).sum()), thread_cpu=stats(cpu[same]),
            wall_minus_cpu=stats((wall-cpu)[same]))
    # Restrict attribution to fully matched, ordered chains.
    stamps = stages[chain[0]][:, 0]
    for name in chain[1:]:
        stamps = np.intersect1d(stamps, stages[name][:, 0], assume_unique=True)
    wall = np.array([stages[k][np.searchsorted(stages[k][:, 0], stamps), 1] for k in chain])
    delta = np.diff(wall, axis=0)
    valid = (delta >= 0).all(axis=0)
    slow = delta[:, valid & (delta.sum(axis=0) > 4000000)]
    if not valid.any():
        raise ValueError("No complete, ordered sample chains")
    longest = {k: int((slow.argmax(axis=0) == j).sum()) for j, k in enumerate(list(spans)[:len(delta)])}
    tx_order = None
    if (folder / "px_tx.csv").exists():
        # PX4 stamps controls with hrt_absolute_time(), not timestamp_sample.
        # Compare the first wall-clock send per stamp to that sample's mixer.
        tx = np.loadtxt(folder / "px_tx.csv", delimiter=",", dtype=np.int64)
        tx = tx[(tx[:, 0] >= start) & (tx[:, 0] < end) & (tx[:, 4] == tx[:, 5])]
        _, idx = np.unique(tx[:, 0], return_index=True)
        tx = tx[idx]
        tx_order = {"first_sends": len(tx)}
        for name in ("motors_pub", "output_begin", "output_end"):
            marks = stages[name]
            _, i, j = np.intersect1d(tx[:, 0], marks[:, 0], assume_unique=True, return_indices=True)
            delay = tx[i, 2] - marks[j, 1]
            tx_order[name] = dict(matched=len(i), sent_before=int((delay < 0).sum()),
                                  sent_after=stats(delay[delay >= 0]))
    return dict(first_tx_order=tx_order, unit="us", window_us=[start, end], counts=counts, spans=spans,
                complete=int(valid.sum()), over_4ms_longest=longest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(analyze(parser.parse_args().folder), indent=2))
