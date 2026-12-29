"""Correlate actual release gaps with Linux host counters. No rescaling of simulation time."""

import csv
import json
from pathlib import Path
import sys
import numpy as np
from series import row


def analyze(d):
    p = json.loads((d / "performance.json").read_text())
    start, end = p["window_us"]
    meta = json.loads((d / "host.json").read_text())
    a = np.loadtxt(d / "host.csv", delimiter=",", skiprows=1, dtype=np.int64)
    nc = len(meta["cpus"])
    t = a[:, 0]
    steal = a[:, 2 : 2 + nc]
    tasks = a[:, 2 + nc : -1].reshape(len(t), -1, 3)
    tick_ms = 1000 / meta["hz"]
    if (d / "physics.csv").exists():
        r = np.loadtxt(
            (line for line in (d / "physics.csv").open() if line.endswith("\n")),
            delimiter=",",
            dtype=np.int64,
        )
        ts, wall = r[:, 1] // 1000, r[:, 2]
    else:
        ts, wall = np.array(
            [
                (int(r[2]), int(r[4]))
                for r in csv.reader(
                    line for line in (d / "rust_hil.csv").open() if line.endswith("\n")
                )
                if r[:2] == ["S", "0"]
            ],
            dtype=np.int64,
        ).T
    mask = (ts >= start) & (ts < end)
    wall, ts = wall[mask], ts[mask]
    gaps = np.diff(wall)
    if len(gaps) != p["simulator"]["period"]["n"] or np.any(np.diff(ts) != 4000):
        raise ValueError("Incomplete timing trace")
    ix = np.searchsorted(t, wall)
    if ix[0] == 0 or ix[-1] >= len(t):
        raise ValueError("Observer did not cover armed period")
    left, right = ix[0] - 1, ix[-1]
    result = row(d)
    result.update(
        cpu_steal_ms=dict(
            zip(map(str, meta["cpus"]), ((steal[right] - steal[left]) * tick_ms).tolist())
        ),
        throttled_us=int(a[right, 1] - a[left, 1]),
        observer_max_gap_ms=float(np.diff(t[left : right + 1]).max() / 1e6),
        observer_period_ms=float(np.median(np.diff(t)) / 1e6),
        threads={},
    )
    for i, (tid, name) in enumerate(meta["tasks"].items()):
        data = tasks[left : right + 1, i, :]
        valid = data[data[:, 0] >= 0]
        if len(valid) > 1:
            result["threads"][tid] = dict(
                name=name,
                observed_switches=int(np.count_nonzero(np.diff(valid[:, 0]))),
                cpu_ids=np.unique(valid[:, 0]).tolist(),
                wait_ms=float(np.ptp(valid[:, 1]) / 1e6),
                max_wait_delta_ms=float(np.diff(valid[:, 1]).max() / 1e6),
            )
    if (d/"matched.csv").exists():
        matched=np.loadtxt(d/"matched.csv",delimiter=",",skiprows=1,dtype=np.int64)
        if not np.array_equal(matched[:,1:4].sum(axis=1),matched[:,4]):
            raise ValueError("Non-additive HIL timings")
        result["segments_us"]={}
        for name,x in (("outbound",matched[:,1]),("px4",matched[:,2]),("return",matched[:,3]),
                       ("edges",matched[:,1]+matched[:,3]),("rtt",matched[:,4]),("send_call",matched[:,5])):
            result["segments_us"][name]=dict(p50=float(np.median(x)/1000),p99=float(np.percentile(x,99)/1000),
                                             gt4=int((x>4e6).sum()),gt24=int((x>24e6).sum()))
        for limit in (4,24):
            slow=matched[matched[:,4]>limit*1e6]
            result[f"longest_segments_gt{limit}"]=np.bincount(slow[:,1:4].argmax(axis=1),minlength=3).tolist()
    events = []
    for j in np.flatnonzero(gaps > 24e6):
        l, r = ix[j] - 1, ix[j + 1]
        # Same duration, one second earlier. For early events use a later control.
        offset = 1_000_000_000 if wall[j] - t[0] <= 1e9 else -1_000_000_000
        u, v = np.searchsorted(t, wall[j : j + 2] + offset)
        ds = (steal[r] - steal[l]) * tick_ms
        dt = tasks[r, :, 1] - tasks[l, :, 1]
        events.append(
            dict(
                start_s=(int(ts[j]) - start) / 1e6,
                period_ms=float(gaps[j] / 1e6),
                max_steal_ms=float(ds.max()),
                control_max_steal_ms=float(((steal[v] - steal[u - 1]) * tick_ms).max()),
                all_steal=bool(np.all(ds > 0)),
                max_wait_ms=float(dt.max() / 1e6),
                throttled_us=int(a[r, 1] - a[l, 1]),
                observer_span_ms=float((t[r] - t[l]) / 1e6),
                **{f"cpu{k}_ms": float(value) for k, value in zip(meta["cpus"], ds)},
            )
        )
    for key in ("max_steal_ms", "control_max_steal_ms"):
        result[key + "_ge_half"] = sum(e[key] >= e["period_ms"] / 2 for e in events)
    result["all_steal_count"] = sum(e["all_steal"] for e in events)
    if events:
        with (d / "outliers.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(events[0]))
            w.writeheader()
            w.writerows(sorted(events, key=lambda e: -e["period_ms"]))
    (d / "latency.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    return result


if __name__ == "__main__":
    for folder in sys.argv[1:]:
        r = analyze(Path(folder))
        print({k: v for k, v in r.items() if k != "threads"})
