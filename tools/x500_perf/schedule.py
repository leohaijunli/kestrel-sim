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


if __name__ == "__main__":
    if sys.argv[1] in ("--tune", "--inspect"):
        tune(sys.argv[2], sys.argv[1] == "--tune")
    else:
        libc = ctypes.CDLL(None, use_errno=True)
        if libc.prctl(29, 1000, 0, 0, 0):  # PR_SET_TIMERSLACK
            raise OSError(ctypes.get_errno(), "prctl")
        print("timer slack ns", Path("/proc/self/timerslack_ns").read_text().strip(), flush=True)
        os.execvp(sys.argv[1], sys.argv[1:])
