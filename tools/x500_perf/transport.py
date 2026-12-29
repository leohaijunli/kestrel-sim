"""Linux loopback transport microbenchmark, synthetic HIL-sized packets, no SITL."""

import json
import os
import socket
import struct
import sys
import time
from pathlib import Path
import numpy as np

ADDRESS = ("127.0.0.1", 0)
COUNT = 3000


def endpoints(name):
    if name == "unix":
        return socket.socketpair()
    if name == "udp":
        a, b = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
        a.bind(ADDRESS)
        b.bind(ADDRESS)
        a.connect(b.getsockname())
        b.connect(a.getsockname())
        return a, b
    with socket.socket() as listener:
        listener.bind(ADDRESS)
        listener.listen(1)
        a = socket.create_connection(listener.getsockname())
        b, _ = listener.accept()
    for s in (a, b):
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return a, b


def receive(s, size):
    msg = s.recv(size, socket.MSG_WAITALL)
    if len(msg) != size:
        raise ValueError("Incomplete frame")
    return msg


def run(name):
    a, b = endpoints(name)
    pid = os.fork()
    if pid == 0:
        a.close()
        try:
            for i in range(COUNT):
                packet = receive(b, 160)
                if struct.unpack_from("<Q", packet)[0] != i:
                    raise ValueError("Sequence")
                b.sendall(packet[:93])
        except BaseException:
            os._exit(1)
        os._exit(0)
    b.close()
    a.settimeout(2)
    results = []
    try:
        for i in range(COUNT):
            packet = struct.pack("<Q", i) + bytes(152)
            start = time.monotonic_ns()
            a.sendall(packet)
            parts = a.recv(93)
            while len(parts) < 93:
                tail = a.recv(93 - len(parts))
                if not tail:
                    raise EOFError
                parts += tail
            stop = time.monotonic_ns()
            if parts != packet[:93]:
                raise ValueError("Reply mismatch")
            results.append(stop - start)
            time.sleep(max(0, 0.004 - (stop - start) * 1e-9))
    finally:
        a.close()
        if len(results) < COUNT:
            os.kill(pid, 15)
        _, status = os.waitpid(pid, 0)
    if status:
        raise RuntimeError("Peer failure")
    return np.asarray(results) / 1000


if __name__ == "__main__":
    d = Path(sys.argv[1])
    # Reverse the order in the second pass.
    rows = {}
    for name in ["tcp", "udp", "unix", "unix", "udp", "tcp"]:
        rows.setdefault(name, []).extend(run(name))
    np.savetxt(
        d / "transport.csv",
        np.array(list(rows.values())).T,
        delimiter=",",
        header=",".join(rows),
        comments="",
        fmt="%.3f",
    )
    report = {
        name: dict(
            n=len(x),
            p50_us=float(np.median(x)),
            p99_us=float(np.percentile(x, 99)),
            max_us=float(max(x)),
            gt4ms=int(np.count_nonzero(np.array(x) > 4000)),
        )
        for name, x in rows.items()
    }
    (d / "transport.json").write_text(json.dumps(report, indent=2))
    print(report)
