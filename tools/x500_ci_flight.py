"""Run one headless X500 Box60 mission (with optional continuous Orbit) using tools/sitl.py / PX4 1.18.

Designed for CI and local closed-loop regression without requiring QGC or a staged Gazebo probe.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "tools" / "x500_perf"))
from continuous_orbit import fly_circle  # noqa: E402
from sitl_runtime import X500_MOTOR_LOG_HZ, prepare_px4, terminate  # noqa: E402
from sitl import box_plan, read_home, stamp_mode
from prepare_px4_118 import x500_params


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, required=True, help="PX4 1.18 SITL build directory")
    parser.add_argument("--out", type=Path, required=True, help="New output directory")
    parser.add_argument("--sim", type=Path, default=Path(os.getenv("KESTREL_BIN_DIR", ROOT / "target/release")) / "kestrel_headless")
    parser.add_argument("--home-from", type=Path, default=ROOT / "config/powered.json")
    parser.add_argument("--continuous-orbit", action="store_true")
    args = parser.parse_args()

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / "logs").mkdir()
    px4_build = args.px4.expanduser().resolve()
    sim_bin = args.sim.expanduser().resolve()
    home_from = args.home_from.resolve()
    home = read_home(home_from)
    (out / "X500-Box60.plan").write_text(json.dumps(box_plan(home), allow_nan=False, indent=2))
    (out / "launch.json").write_text(json.dumps(dict(
        model="x500", home=home, px4=str(px4_build), sim=str(sim_bin),
        continuous_orbit=args.continuous_orbit, stamp=stamp_mode(px4_build / "bin/px4"),
        mission_launcher="automated_cli", motor_log_hz=X500_MOTOR_LOG_HZ), indent=2))

    cfg = json.loads((ROOT / "config/x500_px4_gps.json").read_text(encoding="utf-8-sig"))
    cfg["home"] = home
    cfg["log_csv"] = str(out / "logs/x500_gps.csv")
    cfg_path = out / "x500.json"
    cfg_path.write_text(json.dumps(cfg, indent=2) + chr(10), encoding="utf-8")

    env = dict(os.environ)
    env.update(
        FLIGHT_SIM_PYTHON=sys.executable,
        FLIGHT_SIM_BRIDGE=str(ROOT / "python/jsbsim_bridge.py"),
        JSBSIM_DEBUG="0",
        OPENBLAS_NUM_THREADS="1",
        PX4_SYS_AUTOSTART="4001",
        PX4_SIMULATOR="mavlink",
        HEADLESS="1",
        **{"PX4_PARAM_" + k: str(v) for k, v in x500_params().items()},
    )
    env["PATH"] = f"{px4_build / 'bin'}:{env.get('PATH', '')}"
    etc = prepare_px4(px4_build, out, env)

    jobs: list[sp.Popen] = []

    def start(name: str, argv: list[str], **kw) -> sp.Popen:
        with (out / f"{name}.log").open("w") as log:
            p = sp.Popen(argv, cwd=out, stdout=log, stderr=sp.STDOUT, env=env, **kw)
        jobs.append(p)
        return p

    def ctl(*params: str) -> str:
        return sp.check_output(
            ["px4-" + params[0], *params[1:]], cwd=out, env=env, text=True, timeout=10, stderr=sp.STDOUT
        )

    def wait_for(key: str, timeout: float) -> None:
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if px.poll() is not None:
                raise RuntimeError("PX4 exited unexpectedly")
            text = (out / "px.log").read_text(errors="ignore")
            if key in text:
                return
            if "Disarmed by" in text and key != "Disarmed by landing":
                raise RuntimeError("Unexpected disarm")
            time.sleep(0.1)
        raise TimeoutError(f"Timed out waiting for {key!r}")

    os.chdir(out)
    grp = None

    def expired(*_):
        raise TimeoutError("X500 SITL exceeded the 900 s flight budget")

    # Linux SITL only. Raise in the owner so its finally block reaps the whole group.
    previous_handler = signal.signal(signal.SIGALRM, expired)
    signal.alarm(900)
    try:
        sim = start("sim", [str(sim_bin), "--config", str(cfg_path), "--duration", "900", "--realtime"], process_group=0)
        grp = os.getpgid(sim.pid)
        time.sleep(1.0)
        if sim.poll() is not None:
            raise RuntimeError("kestrel_headless exited early")
        px = start("px", [str(px4_build / "bin/px4"), "-d", str(etc)], process_group=grp)
        hb = start(
            "heartbeat",
            [
                sys.executable,
                "-c",
                "from pymavlink import mavutil; import time; "
                "m=mavutil.mavlink_connection('udpout:127.0.0.1:18570',source_system=255,source_component=190); "
                "[(m.mav.heartbeat_send(6,8,0,0,4), time.sleep(0.8)) for _ in iter(int, 1)]",
            ],
        )
        wait_for("Ready for takeoff!", 90)
        time.sleep(3)
        if hb.poll() is not None:
            raise RuntimeError("GCS heartbeat sender exited")
        if (Path(f"/proc/{px.pid}/exe").resolve() != (px4_build / "bin/px4").resolve()
                or ctl("param", "show", "-q", "SYS_AUTOSTART").strip() != "4001"):
            raise RuntimeError("Expected the launched X500 SITL instance")
        sp.run([sys.executable, str(ROOT / "tools/px4_box60.py"), "--home-from", str(cfg_path)],
               check=True, timeout=40)
        time.sleep(1)
        if ctl("param", "show", "-q", "CAL_BARO0_OFF").strip() != "0.0000":
            ctl("param", "set", "CAL_BARO0_OFF", "0")
            time.sleep(2)
        mission = ctl("listener", "mission_result")
        (out / "mission.txt").write_text(mission)
        if not all(k in mission for k in ("valid: True", "seq_total: 31")):
            raise RuntimeError(f"Invalid mission: {mission}")
        ctl("commander", "mode", "auto:mission")
        time.sleep(1)
        if "check: OK" not in ctl("commander", "check"):
            raise RuntimeError("Preflight check failed")
        (out / "arm_time").write_text(str(time.monotonic()))
        print(ctl("commander", "arm"), flush=True)
        wait_for("Takeoff detected", 30)
        if args.continuous_orbit:
            fly_circle(ctl, home["lat_deg"], home["lon_deg"], verify=True)
        wait_for("Disarmed by landing", 420)
        (out / "end_time").write_text(str(time.monotonic()))
        time.sleep(4)
        final_status = ctl("commander", "status")
        final_mission = ctl("listener", "mission_result")
        (out / "final-checks.txt").write_text(final_status + chr(10) + final_mission)
        if "Disarmed" not in final_status or "finished: True" not in final_mission:
            raise RuntimeError("Landing or mission completion not confirmed")
        print("X500 headless closed-loop mission PASS", flush=True)
        return 0
    except TimeoutError as exc:
        (out / "timeout.txt").write_text(str(exc), encoding="utf-8")
        raise
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, previous_handler)
        if "px" in locals() and px.poll() is None:
            try:
                ctl("shutdown")
            except Exception:
                pass
            try:
                px.wait(5)
            except sp.TimeoutExpired:
                pass
        if grp is not None:
            try:
                os.killpg(grp, signal.SIGINT)
            except ProcessLookupError:
                pass
        for p in jobs:
            if p.poll() is None:
                try:
                    p.wait(2)
                except sp.TimeoutExpired:
                    terminate(p)


if __name__ == "__main__":
    raise SystemExit(main())
