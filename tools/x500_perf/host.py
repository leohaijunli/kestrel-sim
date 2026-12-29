"""Linux SITL observer. Outside the measured process group, CLOCK_MONOTONIC ns."""

import csv
import json
import os
from pathlib import Path
import sys
import time


def observe(pid):
    proc = Path("/proc") / str(pid) / "task"
    cpus = sorted(os.sched_getaffinity(0))
    tasks = {}
    for path in proc.iterdir():
        try:
            name = (path / "comm").read_text().strip()
            if name.startswith(("wq:", "sim_", "gz_bridge", "px4_sim", "lockstep")):
                tasks[path] = name
        except FileNotFoundError:
            pass
    meta = dict(cpus=cpus, hz=os.sysconf("SC_CLK_TCK"), tasks={p.name: n for p, n in tasks.items()})
    Path("host.json").write_text(json.dumps(meta, indent=2))
    with open("host.csv", "w", buffering=131072) as out, open("/proc/stat") as stats, open(
        "/sys/fs/cgroup/cpu.stat"
    ) as cg:
        writer = csv.writer(out)
        writer.writerow(
            ["ns", "throttled_us"]
            + [f"steal{i}" for i in cpus]
            + [f"{p.name}_{x}" for p in tasks for x in ("cpu", "wait_ns", "run_ns")]
            + ["end_ns"]
        )
        handles = {p: ((p / "stat").open(), (p / "schedstat").open()) for p in tasks}
        while proc.exists() and not Path("end_time").exists():
            begin = time.monotonic_ns()
            stats.seek(0)
            steal = {
                int(a[0][3:]): int(a[8])
                for line in stats
                if (a := line.split()) and a[0].startswith("cpu") and a[0] != "cpu"
            }
            cg.seek(0)
            throttled = int(dict(line.split() for line in cg)["throttled_usec"])
            row = [begin, throttled] + [steal[c] for c in cpus]
            for stat, sched in handles.values():
                try:
                    stat.seek(0)
                    cpu = int(stat.read().rsplit(")", 1)[1].split()[36])
                    sched.seek(0)
                    run, wait, _ = map(int, sched.read().split())
                    row.extend([cpu, wait, run])
                except (OSError, IndexError, ValueError):
                    row.extend([-1] * 3)
            writer.writerow(row + [time.monotonic_ns()])
            time.sleep(max(0, 0.01 - (time.monotonic_ns() - begin) / 1e9))


if __name__ == "__main__":
    observe(int(sys.argv[1]))
