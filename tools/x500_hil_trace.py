"""Match Linux SITL HIL messages with host CLOCK_MONOTONIC timestamps."""

from pathlib import Path
import argparse
import csv
import json
import re
from collections import defaultdict, deque
import numpy as np
from x500_timing import summary, trace_rows


def analyze(folder):
    def rows(name):
        return csv.reader(line.decode() for line in trace_rows(folder / name))

    ticks = [int(row[0]) - 1 for row in rows("scheduler.csv") if row[1] == "1"]
    if not ticks or ticks != list(range(ticks[0], ticks[-1] + 1)):
        raise ValueError("Expected one continuous synchronized X500 flight")
    expected = {i * 4000 for i in ticks}
    tx = defaultdict(deque)
    for row in rows("px_tx.csv"):
        stamp, seq, begin, end, actual, size = map(int, row)
        if stamp in expected:
            if actual != size or end < begin:
                raise ValueError("Incomplete PX4 send or clock mismatch")
            tx[stamp, seq].append((begin, end))
    sensor = {int(k): int(ns) for k, ns in rows("px_sensor.csv") if int(k) in expected}
    rust = {}
    replies = defaultdict(list)
    for direction, vehicle, stamp, seq, ns in rows("rust_hil.csv"):
        key = int(stamp)
        if key not in expected or vehicle != "0":
            continue
        if direction == "S":
            rust[key] = int(ns)
        else:
            queue = tx[key, int(seq)]
            if not queue:
                raise ValueError(f"Unmatched response {key} seq {seq}")
            begin, end = queue.popleft()
            replies[key].append((begin, end, int(ns)))
    if set(rust) != expected or set(sensor) != expected:
        raise ValueError("Incomplete sensor trace")
    data = []
    for k in sorted(expected):
        if not replies[k]:
            continue
        begin, end, rx = min(replies[k])
        data.append(
            (k, sensor[k] - rust[k], begin - sensor[k], rx - begin, rx - rust[k], end - begin)
        )
    a = np.array(data, dtype=np.int64)
    if np.any(a[:, 1:] < 0):
        raise ValueError("Non-causal timestamp match")
    fields = ["sensor_to_px", "px_until_send", "send_to_rust", "round_trip", "send_syscall"]
    log = (folder / "simlog").read_text()
    missed = re.findall(r"disarmed: Timing .*?misses: (\d+)", log)
    holds = re.findall(r"disarmed: Timing .*?deadline_holds: (\d+)", log)
    # A strict step must never send the next sensor frame before the
    # matching actuator response has reached the Rust receive loop.
    premature = sum(
        not replies[k] or min(x[2] for x in replies[k]) > rust[k + 4000]
        for k in expected
        if k + 4000 in expected
    )
    if len(missed) != 1:
        raise ValueError("Missing final HIL counters")
    np.savetxt(
        folder / "matched.csv",
        a,
        delimiter=",",
        fmt="%d",
        comments="",
        header="sim_us," + ",".join(k + "_ns" for k in fields),
    )
    # Group packets by their longest segment. This is a timing observation,
    # not a claim about processor work or causality across the lockstep barrier.
    spans = ["sensor_to_px", "px_until_send", "send_to_rust"]
    tails = {}
    for limit in (4, 24):
        slow = a[a[:, 4] > limit * 1_000_000]
        labels = slow[:, 1:4].argmax(axis=1)
        tails[f"over_{limit}ms"] = dict(
            total=len(slow),
            longest_segment={name: int(np.sum(labels == j)) for j, name in enumerate(spans)},
        )
    return dict(
        roundtrip_tails=tails,
        unit="us",
        frames=len(expected),
        matched=len(data),
        no_matching_stamp=len(expected) - len(data),
        extra_replies=sum(max(0, len(x) - 1) for x in replies.values()),
        unmatched_tx=sum(map(len, tx.values())),
        watchdog_misses=int(missed[0]),
        deadline_holds=int(holds[0]) if len(holds) == 1 else None,
        premature_steps=premature,
        **{name: summary(a[:, i]) for i, name in enumerate(fields, 1)},
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(analyze(parser.parse_args().folder), indent=2))
