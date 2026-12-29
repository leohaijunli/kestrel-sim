"""Local synthetic HIL peer for Release lockstep fault tests. No autopilot required."""

import os, sys, socket, time, subprocess, tempfile, json
from pathlib import Path
from pymavlink.dialects.v20 import common

root = Path(__file__).resolve().parents[2]


def test(case):
    with tempfile.TemporaryDirectory() as tmp:
        cfg = json.loads((root / "config/x500_px4_gps.json").read_text())
        v = cfg["vehicles"][0]
        with socket.socket() as reserve:
            reserve.bind(("127.0.0.1", 0))
            addr = reserve.getsockname()
        v["hil_tcp"]["bind"] = "127.0.0.1:" + str(addr[1])
        v["udp_bind"] = "127.0.0.1:0"
        Path(tmp, "cfg.json").write_text(json.dumps(cfg))
        Path(tmp, "logs").mkdir()
        env = dict(
            os.environ,
            FLIGHT_SIM_BRIDGE=str(root / "python/jsbsim_bridge.py"),
            FLIGHT_SIM_PYTHON=sys.argv[2],
            JSBSIM_DEBUG="0",
        )
        p = subprocess.Popen(
            [
                str(Path(sys.argv[1]).resolve()),
                "--config",
                "cfg.json",
                "--duration",
                "10",
                "--realtime",
            ],
            cwd=tmp,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        try:

            def connect():
                for _ in range(200):
                    try:
                        return socket.create_connection(addr, timeout=1)
                    except ConnectionRefusedError:
                        time.sleep(0.01)
                raise RuntimeError(p.communicate(timeout=1)[0])

            peer = connect()
            mav = common.MAVLink(None, srcSystem=1, srcComponent=1)

            def sensor(timeout=1):
                end = time.monotonic() + timeout
                while True:
                    peer.settimeout(max(0.001, end - time.monotonic()))
                    b = peer.recv(1)
                    if not b:
                        raise EOFError
                    m = mav.parse_char(b)
                    if m and m.get_type() == "HIL_SENSOR":
                        return m.time_usec
                    if time.monotonic() > end:
                        raise TimeoutError

            def reply(t, arm=True, flag=1):
                peer.sendall(
                    common.MAVLink_hil_actuator_controls_message(
                        t, [0.0] * 16, 128 if arm else 0, flag
                    ).pack(mav)
                )

            t = sensor()
            if case == "flag":
                reply(t, False, 0)
                expected = "requires PX4 LOCKSTEP"
            else:
                reply(t, False)
                t = sensor()
                if case == "reconnect":
                    peer.close()
                    time.sleep(0.1)
                    peer = connect()
                    t = sensor()
                for _ in range(8):
                    reply(t, False)
                    t = sensor()
                reply(t)
                t = sensor()
                if case == "delay":
                    reply(t - 4000)
                    reply(t + 4000)
                    try:
                        sensor(0.080)
                    except TimeoutError:
                        pass
                    else:
                        raise AssertionError("clock advanced while stalled")
                    reply(t)
                    assert sensor() == t + 4000
                if case == "stall":
                    expected = "simulation frozen"
                else:
                    peer.close()
                    expected = "disconnected while armed"
            out = p.communicate(timeout=4)[0]
            assert p.returncode == 1 and expected in out, out[-500:]
            print(case, "PASS", out.splitlines()[-1])
        finally:
            if p.poll() is None:
                p.kill()
                p.wait()
            if "peer" in locals():
                peer.close()


if __name__ == "__main__":
    for case in ["flag", "delay", "reconnect", "stall"]:
        test(case)
