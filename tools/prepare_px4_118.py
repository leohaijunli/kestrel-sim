"""Prepare paired X500 test cases offline. Never starts a simulator."""

import argparse
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from x500_alignment import audit
from px4_box60 import X500_ORIGIN, route
import math

ROOT = Path(__file__).resolve().parents[1]
REV = "935addf1d6bec6e955b155494a52e7eb4b750eb3"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def x500_params(native=False):
    common = dict(
        MPC_XY_CRUISE=5,
        MPC_TKO_SPEED=3,
        MPC_LAND_SPEED=0.7,
        MPC_Z_V_AUTO_DN=1.5,
        RTL_RETURN_ALT=60,
        RTL_DESCEND_ALT=10,
        RTL_LAND_DELAY=0,
        NAV_ACC_RAD=2,
        SIM_GPS_USED=10,
        SENS_GPS0_DELAY=10,
        SENS_GPS1_DELAY=10,
        EKF2_MULTI_IMU=0,
        SENS_IMU_MODE=1,
    )
    settings = dict(common, SIM_GZ_EN=int(native), SIM_BAT_DRAIN=1200, MPC_THR_HOVER=0.6)
    if not native:
        settings.update({f"PWM_MAIN_FUNC{i}": 100 + i for i in range(1, 5)})
    return settings


def prepare(px4, out, board, timing_patch=False, stages=False, lockstep=False):
    stages = stages or lockstep
    build = px4 / "build" / board
    gz = px4 / "Tools/simulation/gz"
    version = (build / "src/lib/version/build_git_version.h").read_text()
    require(
        subprocess.check_output(["git", "-C", px4, "rev-parse", "HEAD"], text=True).strip() == REV
        and REV in version
        and '"v1.18.0"' in version,
        "Expected PX4 v1.18.0 source and build",
    )
    subprocess.run(["git", "-C", gz, "diff", "--quiet", "HEAD", "--"], check=True)
    timing_patch = timing_patch or stages
    patch = ROOT / ("tools/px4-118-stages.patch" if stages else "tools/px4-118-timing.patch")
    if lockstep:
        patch = ROOT / "tools/px4-118-lockstep.patch"
        binary = (build / "bin/px4").read_bytes()
        require(all(k in binary for k in (b"KESTREL_SOURCE_STAMP", b"KESTREL_BODY_MG",
                                           b"stage_control_source.bin", b"stage_gps_rx.bin",
                                           b"stage_truth_rx.bin")), "Rebuild the lockstep SITL target")
    if timing_patch:
        diff = subprocess.check_output(["git", "-C", px4, "diff", "--no-color", "HEAD", "--"])
        if stages:
            header = "platforms/common/include/px4_platform_common/ks_stage.hpp"
            extra = subprocess.run(["git", "-C", px4, "diff", "--no-index", "/dev/null", header],
                                   stdout=subprocess.PIPE)
            require(extra.returncode == 1, "Missing stage header")
            diff += extra.stdout
            require(b"stage_imu_begin.bin" in (build / "bin/px4").read_bytes(), "Rebuild stages")
        require(diff == patch.read_bytes(), "Expected only the exact PX4 timing patch")
        binary = (build / "bin/px4").read_bytes()
        require(b"px_tx.csv" in binary and b"px_sensor.csv" in binary, "Rebuild traced SITL")
    else:
        subprocess.run(["git", "-C", px4, "diff", "--quiet", "HEAD", "--"], check=True)
    for name in ["px4", "px4-gz_bridge", "px4-simulator_mavlink"]:
        require((build / "bin" / name).is_file(), f"Missing {name}")
    check = audit(gz)
    require(check["pinned"] and check["matched"] == len(check["checks"]) == 57, "X500 audit failed")
    params = {p["name"] for p in json.loads((build / "parameters.json").read_text())["parameters"]}
    cases = {}
    for name, native in [("x500-kestrel", False), ("x500-gazebo", True)]:
        settings = x500_params(native)
        require(not settings.keys() - params, f"Unknown parameters {settings.keys()-params}")
        env = dict(
            PX4_BUILD=str(build),
            PX4_SYS_AUTOSTART=4001,
            PX4_SIMULATOR="gz" if native else "mavlink",
            HEADLESS=1,
        )
        if native:
            env.update(
                PX4_SIM_MODEL="gz_x500",
                PX4_GZ_WORLD="default",
                PX4_GZ_MODEL_POSE="0,0,0.24,0,0,1.57079632679",
            )
        else:
            file = ROOT / "config" / "x500_px4_gps.json"
            data = json.loads(file.read_text())
            v = data["vehicles"][0]
            require(
                data["dt"] == 0.004
                and v["hil_tcp"]["gz_navsat"]
                and v["hil_tcp"]["gz_x500_rates"]
                and v["hil_tcp"]["sync_actuators"],
                "Expected 250 Hz lockstep and Gazebo GPS",
            )
            home = data["home"]
            require(
                v["fdm"]["model"] == "X500"
                and "physics" not in v["fdm"]
                and v["hil_tcp"]["esc_idle_fraction"] == 0.15
                and v["sensors"]["gps"]["satellites"] == settings["SIM_GPS_USED"]
                and data["wind_ned_mps"] == [0, 0, 0]
                and home["alt_msl"] == 0
                and tuple(round(home[k] * 1e7) for k in ("lat_deg", "lon_deg")) == X500_ORIGIN,
                "X500 profile or test site mismatch",
            )
            env.update(KS_CONFIG=str(file))
            if lockstep:
                env.update(KESTREL_SOURCE_STAMP=1, KESTREL_BODY_MG=1, KESTREL_HOLD_LOCKSTEP=1)
        env.update({"PX4_PARAM_" + k: v for k, v in settings.items()})
        cases[name] = dict(
            site="x500",
            env=env,
            config_sha256=None if native else digest(file),
        )
    items = list(route(*(x / 1e7 for x in X500_ORIGIN)))
    require(
        [row[4] for row in items] == [22, 178] + [16] * 28 + [20]
        and all(row[-1] == 60 for row in items if row[4] in (22, 16)),
        "Unexpected Box60 mission",
    )
    mission = [[None if math.isnan(x) else x for x in row] for row in items]
    out.mkdir(exist_ok=True, parents=True)
    # rc.mavlinksim applies set-default after the PX4_PARAM_ overrides. If a
    # requested value equals the original default, this changes it again.
    staged = out / "kestrel-etc"
    if not staged.exists():
        shutil.copytree(build / "etc", staged)
    script = Path("init.d-posix/px4-rc.mavlinksim")
    body = (build / "etc" / script).read_text()
    for k, default in (("EKF2_MULTI_IMU", 3), ("SENS_IMU_MODE", 0)):
        pattern = f"param set-default {k} {default}"
        require(body.count(pattern) == 1, f"Unexpected {k} default")
        body = body.replace(pattern, f"param set-default {k} {settings[k]}")
    (staged / script).write_text(body)
    cases["x500-kestrel"]["env"]["PX4_TEST_ETC"] = str(staged)
    cases["x500-gazebo"]["env"]["PX4_TEST_ETC"] = str(build / "etc")
    for name, case in cases.items():
        (out / (name + ".env")).write_text(
            "".join(f"export {k}={shlex.quote(str(v))}\n" for k, v in case["env"].items())
        )
    (out / "box60.json").write_text(json.dumps(mission, indent=2) + "\n")
    manifest = dict(
        mission_items=len(items),
        route_sha256=digest(out / "box60.json"),
        status="offline only",
        timing_patch_sha256=digest(patch) if timing_patch else None,
        staged_mavlinksim_sha256=digest(staged / script),
        px4=REV,
        board=board,
        binary_sha256=digest(build / "bin/px4"),
        mission_sha256=digest(ROOT / "tools/px4_box60.py"),
        cases=cases,
        x500=check,
    )
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print("Validated 2 cases and 57 X500 checks. No simulation started.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, required=True)
    parser.add_argument("--board", default="px4_sitl_default")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timing-patch", action="store_true", help="Verify the exact P0 instrumentation diff")
    parser.add_argument("--stages", action="store_true", help="Verify combined P0 + P0.1 instrumentation")
    parser.add_argument("--lockstep", action="store_true", help="Verify P0.3/P0.4 SITL and enable source timestamps and body-mG conversion")
    args = parser.parse_args()
    prepare(args.px4.resolve(), args.output.resolve(), args.board, args.timing_patch, args.stages, args.lockstep)
