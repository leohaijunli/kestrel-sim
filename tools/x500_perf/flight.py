"""One isolated local PX4 SITL benchmark. Uses a pre-staged PX4/Gazebo environment."""

import argparse
import json
import os
import signal
import subprocess as sp
import time
import sys
from pathlib import Path
from pymavlink import mavutil
from schedule import place_lockstep
from continuous_orbit import fly_circle

root = Path(__file__).resolve().parents[2]
cli = argparse.ArgumentParser()
cli.add_argument("stack", choices=["gazebo", "kestrel"])
cli.add_argument("out", type=Path)
cli.add_argument("stage", type=Path)
cli.add_argument("sim", type=Path)
cli.add_argument("bridge_python", type=Path)
cli.add_argument(
    "--lockstep-cpu",
    type=int,
    action="append",
    help="Linux CPU for Kestrel + PX4 feedback (repeat for a pool)",
)
cli.add_argument(
    "--continuous-orbit", action="store_true",
    help="replace the 24-waypoint circle with one native PX4 Orbit in local SITL (KestrelSim or Gazebo)",
)
cli.add_argument(
    "--home-from",
    type=Path,
    help="Align both KestrelSim and Gazebo world origin to home in a project JSON (e.g. config/powered.json)",
)
args = cli.parse_args()
if args.lockstep_cpu is not None:
    if args.stack != "kestrel" or not set(args.lockstep_cpu) <= os.sched_getaffinity(0):
        cli.error("expected a permitted CPU for Kestrel HIL")
    if not os.sched_getaffinity(0) - set(args.lockstep_cpu):
        cli.error("leave at least one CPU for background work")
d = args.out.resolve()
d.mkdir(parents=True)
(d / "logs").mkdir()
stage = args.stage.resolve()
home_from = args.home_from.resolve() if args.home_from else None
os.chdir(d)
env = dict(
    os.environ,
    KESTREL_HOLD_LOCKSTEP="1",
    KESTREL_TIMING="1",
    KESTREL_STAGES="1",
    GZ_SIM_SERVER_CONFIG_PATH=str(stage / "probed.config"),
    FLIGHT_SIM_PYTHON=str(args.bridge_python),
    FLIGHT_SIM_BRIDGE=str(root / "python/jsbsim_bridge.py"),
    PYTHONPATH="",
    JSBSIM_DEBUG="0",
)
env.update(
    dict(
        line.split(" ", 1)[1].split("=", 1)
        for line in (stage / "p06" / f"x500-{args.stack}.env").read_text().splitlines()
        if line.startswith("export ")
    )
)
env["PATH"] = env["PX4_BUILD"] + "/bin:" + env["PATH"]
if args.stack == "gazebo":
    px4_build = Path(env["PX4_BUILD"])
    gz_env = px4_build / "rootfs/gz_env.sh"
    if gz_env.is_file():
        for line in gz_env.read_text().splitlines():
            if line.startswith("export ") and "=" in line:
                k, v = line.split(" ", 1)[1].split("=", 1)
                if k in ("PX4_GZ_MODELS", "PX4_GZ_WORLDS", "PX4_GZ_PLUGINS"):
                    env.setdefault(k, v)
    if "PX4_GZ_MODELS" in env and "PX4_GZ_WORLDS" in env:
        env["GZ_SIM_RESOURCE_PATH"] = f"{env.get('GZ_SIM_RESOURCE_PATH', '')}:{env['PX4_GZ_MODELS']}:{env['PX4_GZ_WORLDS']}"
    if "PX4_GZ_PLUGINS" in env:
        env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}:{env['PX4_GZ_PLUGINS']}:{stage / 'plugins'}"
site_home = None
if home_from:
    site_home = json.loads(home_from.read_text(encoding="utf-8-sig"))["home"]
    cfg_data = json.loads((root / "config/x500_px4_gps.json").read_text(encoding="utf-8-sig"))
    cfg_data["home"] = site_home
    local_cfg = d / "x500.json"
    local_cfg.write_text(json.dumps(cfg_data, indent=2) + chr(10), encoding="utf-8")
    env["KS_CONFIG"] = str(local_cfg)
    if args.stack == "gazebo":
        env["PX4_HOME_LAT"] = str(site_home["lat_deg"])
        env["PX4_HOME_LON"] = str(site_home["lon_deg"])
        env["PX4_HOME_ALT"] = str(site_home["alt_msl"])
else:
    env["KS_CONFIG"] = str(root / "config/x500_px4_gps.json")
obs_py = env.get("R", "/usr") + "/lib/python3/dist-packages"
obs_exe = "/usr/bin/python3" if args.stack == "gazebo" else sys.executable
cmd = ["/usr/bin/python3", str(root / "tools/x500_perf/schedule.py")]
jobs = []


def start(name, argv, **kw):
    p = sp.Popen(argv, stdout=open(name + "log", "w"), stderr=sp.STDOUT, **kw)
    jobs.append(p)
    return p


def ctl(*params):
    return sp.check_output(
        ["px4-" + params[0], *params[1:]], env=env, text=True, timeout=8, stderr=sp.STDOUT
    )


def check(test, msg):
    if not test:
        raise RuntimeError(msg)


def wait_for(key, timeout):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        check(px.poll() is None, "SITL exited")
        log = Path("pxlog").read_text(errors="ignore")
        if key in log:
            return
        if "Disarmed by" in log:
            raise RuntimeError("Unexpected disarm")
        time.sleep(0.05)
    raise TimeoutError(key)


try:
    if args.stack == "kestrel":
        sim = start(
            "sim",
            cmd + [str(args.sim), "--config", env["KS_CONFIG"], "--duration", "900", "--realtime"],
            env=env,
            process_group=0,
        )
        Path("simpid").write_text(str(sim.pid))
        time.sleep(1)
        check(sim.poll() is None, "Simulator exited")
    px = start(
        "px",
        cmd + ["px4", "-d", env["PX4_TEST_ETC"]],
        env=env,
        process_group=jobs[0].pid if jobs else 0,
    )
    Path("pxpid").write_text(str(px.pid))
    grp = os.getpgid(px.pid)
    obs = start(
        "observer",
        [obs_exe, str(root / "tools/x500_observe.py")],
        env=dict(env, PYTHONPATH=obs_py),
    )
    hb = start(
        "heartbeat",
        [
            sys.executable,
            "-c",
            """
from pymavlink import mavutil
import time
m=mavutil.mavlink_connection("udpout:127.0.0.1:18570",source_system=255,source_component=190)
while True:
    m.mav.heartbeat_send(6,8,0,0,4)
    time.sleep(.8)
""",
        ],
        env=env,
    )
    wait_for("Ready for takeoff!", 90)
    time.sleep(3)
    check(obs.poll() is None and hb.poll() is None, "observer/heartbeat exited")
    check(
        Path(f"/proc/{px.pid}/exe").resolve() == Path(env["PX4_BUILD"] + "/bin/px4").resolve(),
        "Not staged SITL",
    )
    check(ctl("param", "show", "-q", "SYS_AUTOSTART").strip() == "4001", "airframe")
    check("Disarmed" in ctl("commander", "status"), "armed")
    telemetry = ctl("listener", "telemetry_status")
    Path("telemetry.txt").write_text(telemetry)
    check("heartbeat_type_gcs: True" in telemetry, "GCS heartbeat")
    upload_cmd = [sys.executable, str(root / "tools/px4_box60.py")]
    if home_from:
        upload_cmd += ["--home-from", str(home_from)]
    else:
        upload_cmd += ["--site", "x500"]
    sp.run(upload_cmd, check=True, timeout=40)
    time.sleep(1)
    if ctl("param", "show", "-q", "CAL_BARO0_OFF").strip() != "0.0000":
        ctl("param", "set", "CAL_BARO0_OFF", "0")
        time.sleep(2)
    mission = ctl("listener", "mission_result")
    Path("mission.txt").write_text(mission)
    expected_checks = ["valid: True", "seq_total: 31"]
    if not args.home_from:
        expected_checks.append("mission_id: 377191504")
    check(all(x in mission for x in expected_checks), mission)
    Path("params.txt").write_text(ctl("param", "show"))
    ctl("commander", "mode", "auto:mission")
    time.sleep(1)
    check("navigation mode: mission" in ctl("commander", "status").lower(), "mode")
    check("check: OK" in ctl("commander", "check"), "preflight")
    if args.lockstep_cpu is not None:
        place_lockstep(px.pid, sim.pid, set(args.lockstep_cpu))
    if os.getenv("X500_HOST_TRACE") == "1":
        host = start(
            "host", [sys.executable, str(root / "tools/x500_perf/host.py"), str(px.pid)], env=env
        )
        time.sleep(0.3)
        check(host.poll() is None, "host observer exited")
    Path("arm_time").write_text(str(time.monotonic()))
    Path("run-meta.json").write_text(
        json.dumps(
            dict(
                stack=args.stack,
                continuous_orbit=args.continuous_orbit,
                home=site_home or dict(lat_deg=47.3979711, lon_deg=8.5461637, alt_msl=0.0),
                mission_launcher="automated_cli",
                px4_build=env["PX4_BUILD"],
            ),
            indent=2,
        )
        + chr(10),
        encoding="utf-8",
    )
    print(ctl("commander", "arm"), flush=True)
    wait_for("Takeoff detected", 25)
    Path("rates.txt").write_text(ctl("uorb", "top", "-1"))
    if args.continuous_orbit:
        if site_home:
            fly_circle(ctl, site_home["lat_deg"], site_home["lon_deg"])
        else:
            fly_circle(ctl)
    wait_for("Disarmed by landing", 420)
    Path("end_time").write_text(str(time.monotonic()))
    time.sleep(4)
    if os.getenv("X500_HOST_TRACE") == "1":
        check(host.wait(timeout=5) == 0, "host trace incomplete")
    check("Disarmed" in ctl("commander", "status"), "not disarmed")
    Path("finish.txt").write_text(ctl("listener", "mission_result"))
    print("Landing verified", flush=True)
finally:
    if "px" in globals() and px.poll() is None:
        try:
            ctl("shutdown")
        except Exception:
            pass
        try:
            px.wait(5)
        except sp.TimeoutExpired:
            pass
    if "grp" in globals():
        try:
            os.killpg(grp, signal.SIGINT)
        except ProcessLookupError:
            pass
    for p in jobs:
        if p.poll() is None:
            try:
                p.wait(1)
            except sp.TimeoutExpired:
                p.terminate()
