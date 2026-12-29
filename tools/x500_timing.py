"""Summarize KESTREL_TIMING traces from a single X500 JSBSim HIL run."""

import argparse
import json
from pathlib import Path
import numpy as np


def summary(values):
    us = values / 1000
    return dict(
        count=len(us),
        over_4ms=int((us > 4000).sum()),
        over_5ms=int((us > 5000).sum()),
        over_8ms=int((us > 8000).sum()),
        mean=float(us.mean()),
        p50=float(np.median(us)),
        p95=float(np.percentile(us, 95)),
        p99=float(np.percentile(us, 99)),
        max=float(us.max()),
    )


def trace_rows(path):
    # SIGINT after landing may leave a partial buffered line. Only use
    # terminated rows, then check completeness across the armed window.
    with path.open("rb") as stream:
        for row in stream:
            if row.endswith(b"\n"):
                yield row


def analyze(folder):
    if (folder / "physics.csv").is_file():
        from pyulog import ULog

        (log,) = folder.glob("log/*/*.ulg")
        status = ULog(str(log), ["vehicle_status"]).get_dataset("vehicle_status").data
        armed = status["arming_state"] == 2
        start = int(status["armed_time"][armed][0]) * 1000
        end = (
            int(
                status["timestamp"][
                    (status["timestamp"] > status["timestamp"][armed][-1])
                    & (status["arming_state"] == 1)
                ][0]
            )
            * 1000
        )
        data = np.loadtxt(trace_rows(folder / "physics.csv"), delimiter=",", dtype=np.int64)
        run = data[(data[:, 1] >= start) & (data[:, 1] < end)]
        if (
            len(run) < (end - start) // 4000000 - 1
            or not np.all(np.diff(run[:, 1]) == 4000000)
            or not np.all(np.diff(run[:, 0]) == 1)
            or (run[:, 3] <= 0).any()
        ):
            raise ValueError("Incomplete Gazebo trace or invalid plugin order")
        return dict(
            frames=len(run),
            unit="us",
            physics_update=summary(run[:, 3]),
            interval=summary(np.diff(run[:, 2])),
        )
    scheduler = np.loadtxt(
        trace_rows(folder / "scheduler.csv"), delimiter=",", dtype=np.int64, ndmin=2
    )
    bridge = np.loadtxt(trace_rows(folder / "bridge.csv"), delimiter=",", dtype=np.int64, ndmin=2)
    for trace in (scheduler, bridge):
        if not np.array_equal(trace[:, 0], np.arange(1, len(trace) + 1)):
            raise ValueError("Expected sequential trace from a fresh start")
    armed = scheduler[scheduler[:, 1] == 1]
    if (
        not len(armed)
        or scheduler[-1, 1] != 0
        or armed[-1, 0] > len(bridge)
        or not np.all(np.diff(armed[:, 0]) == 1)
    ):
        raise ValueError("Expected one complete armed interval and matching JSBSim trace")
    compute, integrate = bridge[armed[:, 0] - 1, 1:].T
    wait, roundtrip, pace, late = armed[:, 2:6].T
    residual = roundtrip - compute
    if (residual < 0).any() or (integrate > compute).any():
        raise ValueError("Inconsistent timings")
    if scheduler.shape[1] == 7:
        # P0.5 uses bounded catch-up. Measure actual transmit timestamps.
        tx = {}
        for row in trace_rows(folder / "rust_hil.csv"):
            if row.startswith(b"S,0,"):
                _, _, stamp, _, ns = row.split(b",")
                tx[int(stamp)] = int(ns)
        interval = np.diff([tx[(tick-1)*4000] for tick in armed[:, 0]])
        if not (interval > 0).all():
            raise ValueError("Non-monotonic transmit clock")
    else:
        # Historical P0.4 pacing rebased after 1 ms.
        interval = 4000000 + late[1:] - np.where(late[:-1] > 1000000, 0, late[:-1])
    return dict(
        frames=len(armed),
        interval=summary(interval),
        unit="us",
        reply_poll=summary(wait),
        backend_total=summary(roundtrip),
        fdm_run=summary(integrate),
        python_other=summary(compute - integrate),
        ipc_and_serialization=summary(residual),
        pacing=summary(pace),
        emission_late=summary(late),
        rebased=int(np.sum(late > 1000000)) if scheduler.shape[1] == 6 else None,
        backend_over_4ms=int(np.sum(roundtrip > 4000000)),
        reply_over_4ms=int(np.sum(wait > 4000000)),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(analyze(parser.parse_args().folder), indent=2))
