"""Record X500 truth and Linux process-group costs without issuing flight commands.

Run in a clean case directory containing pxpid, and simpid for Kestrel.
Launch each test stack in its own process group, separate from this observer.
Gazebo needs gz-transport13 and gz-msgs10 Python bindings in its partition.
"""

import os
from pathlib import Path
import time


def stats(group):
    cpu = rss = 0
    ids = []
    for path in Path("/proc").glob("[0-9]*"):
        try:
            if os.getpgid(int(path.name)) != group:
                continue
            fields = (path / "stat").read_text().rsplit(")", 1)[1].split()
            cpu += int(fields[11]) + int(fields[12])
            rss += int(fields[21])
            ids.append(path.name)
        except (FileNotFoundError, ProcessLookupError):
            continue
    return (
        cpu / os.sysconf("SC_CLK_TCK"),
        rss * os.sysconf("SC_PAGE_SIZE") / 1048576,
        ":".join(sorted(ids)),
    )


def observe():
    pid = int(Path("pxpid").read_text())
    group = os.getpgid(pid)
    if group == os.getpgrp():
        raise ValueError("Observer must run separately from test stack")
    if Path("simpid").exists():
        if os.getpgid(int(Path("simpid").read_text())) != group:
            raise ValueError("Kestrel and PX4 must share an isolated process group")
    else:
        from gz.transport13 import Node
        from gz.msgs10.pose_v_pb2 import Pose_V

        node = Node()
        stream = open("truth.csv", "x", buffering=1)

        def pose(msg):
            for model in msg.pose:
                if model.name == "x500_0":
                    a, b = model.position, model.orientation
                    stamp = msg.header.stamp
                    print(
                        stamp.sec + stamp.nsec * 1e-9,
                        a.y,
                        a.x,
                        a.z,
                        b.w,
                        b.x,
                        b.y,
                        b.z,
                        time.monotonic(),
                        sep=",",
                        file=stream,
                    )

        if not node.subscribe(Pose_V, "/world/default/dynamic_pose/info", pose):
            raise RuntimeError("Cannot subscribe to Gazebo truth")
    with open("resources.csv", "x", buffering=1) as log:
        while Path(f"/proc/{pid}").exists():
            print(time.monotonic(), *stats(group), sep=",", file=log)
            time.sleep(0.25)


if __name__ == "__main__":
    observe()
