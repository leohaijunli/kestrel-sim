"""Linux SITL only. Launch with 1 us timer slack or tune live PX4 work queues."""

import ctypes
import json
import os
from pathlib import Path
import sys


def tune(pid, pin):
    proc = Path("/proc") / str(int(pid))
    if (proc / "comm").read_text().strip() != "px4":
        raise ValueError("Expected a PX4 SITL PID")
    cpus = sorted(os.sched_getaffinity(int(pid)))
    report = {"available": cpus, "threads": {}}
    for task in sorted((proc / "task").iterdir()):
        try:
            name = (task / "comm").read_text().strip()
            if name not in {"wq:rate_ctrl", "wq:nav_and_cont", "wq:INS0", "sim_send", "sim_rcv"}:
                continue
            tid = int(task.name)
            if pin and len(cpus) >= 4:
                os.sched_setaffinity(tid, cpus[1:3])
            report["threads"][task.name] = [name, sorted(os.sched_getaffinity(tid))]
        except (FileNotFoundError, ProcessLookupError):
            continue
    print(json.dumps(report))


def feedback_task(name):
    return name.startswith("wq:") or name in {"sim_rcv", "sim_send", "wkr_hrt", "hpwork"}


def place_lockstep(px, sim, cpus):
    """Only change this run's child threads before arming. Preserve normal priority."""
    group = os.getpgid(sim)
    if group != sim or os.getpgid(px) != group:
        raise ValueError("Expected isolated Kestrel SITL group")
    allowed = set(os.sched_getaffinity(0))
    other = allowed - cpus
    if not other or not cpus or not cpus <= allowed:
        raise ValueError("Invalid lockstep CPU")
    children = []
    for path in Path("/proc").glob("[0-9]*"):
        try:
            if os.getpgid(int(path.name)) != group:
                continue
            ppid = int((path / "stat").read_text().rsplit(")", 1)[1].split()[1])
            if ppid == sim:
                children.append(int(path.name))
        except (ProcessLookupError, FileNotFoundError):
            continue
    if len(children) != 1 or os.getpgid(int(children[0])) != group:
        raise ValueError("Expected one JSBSim child")
    report = []
    for pid in (px, sim, int(children[0])):
        for task in (Path("/proc") / str(pid) / "task").iterdir():
            tid = int(task.name)
            try:
                name = (task / "comm").read_text().strip()
                dest = cpus if pid != px or feedback_task(name) else other
                if not dest.issubset(os.sched_getaffinity(tid)):
                    raise ValueError(f"Would widen affinity for {tid}")
                os.sched_setaffinity(tid, dest)
                effective = os.sched_getaffinity(tid)
                if effective != dest:
                    raise RuntimeError(f"Incomplete CPU placement for {tid}")
                report.append(dict(pid=pid, tid=tid, name=name, cpus=sorted(effective)))
            except (ProcessLookupError, FileNotFoundError):
                continue
    if not {"sim_rcv", "sim_send", "wq:rate_ctrl", "wq:INS0"}.issubset({r["name"] for r in report}):
        raise ValueError("Incomplete X500 PX4 thread set")
    Path("placement.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    if sys.argv[1] in ("--tune", "--inspect"):
        tune(sys.argv[2], sys.argv[1] == "--tune")
    else:
        libc = ctypes.CDLL(None, use_errno=True)
        if libc.prctl(29, 1000, 0, 0, 0):  # PR_SET_TIMERSLACK
            raise OSError(ctypes.get_errno(), "prctl")
        print("timer slack ns", Path("/proc/self/timerslack_ns").read_text().strip(), flush=True)
        os.execvp(sys.argv[1], sys.argv[1:])
