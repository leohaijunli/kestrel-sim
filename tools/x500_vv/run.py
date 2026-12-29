"""Collect a new X500 V&V evidence directory. No PX4, network commands or GUI."""

import argparse
import csv
from datetime import datetime, timezone
import inspect
import json
import math
import os
from pathlib import Path
import platform
import re
import shlex
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from common import (HERE, ROOT, COMMAND, MODEL_HASHES, MOTORS, STATE, TIME, WRENCH, commands,
                    digest, load, load_plan, pair, save)

sys.path.insert(0, str(ROOT / "tools"))
from x500_alignment import PIN, PROFILES, audit_sdf
from jsbsim_bridge import Vehicle, LBF_TO_N

SOURCES = [*MODEL_HASHES, "models/x500_base/LICENSE", "models/x500/LICENSE", "LICENSE"]
SCENARIO = ROOT / "config/x500_px4_gps.json"


def output(*args):
    return subprocess.check_output(args, text=True, cwd=ROOT).strip()


def snapshot(models, dest):
    """Read blobs from the pinned revision; never switch the user's PX4 checkout."""
    git = (models / ".git").exists()
    for filename in SOURCES:
        target = dest / filename
        target.parent.mkdir(parents=True, exist_ok=True)
        if git:
            target.write_bytes(subprocess.check_output(["git", "-C", models, "show", f"{PIN}:{filename}"]))
        else:
            shutil.copyfile(models / filename, target)
    if any(digest(dest / name) != sha for name, sha in MODEL_HASHES.items()):
        raise ValueError(f"X500 snapshot differs from PX4-gazebo-models {PIN}")
    audit = audit_sdf(dest, PIN)
    if audit["matched"] != len(audit["checks"]):
        raise ValueError(f"Stock X500 parameter mismatch: {audit['checks']}")
    return audit


def plugins():
    # The compiled-in /usr paths can take precedence over environment paths.
    # Resolve the exact stock plugins from the same prefix as the headers.
    sim = Path(output("pkg-config", "--variable=libdir", "gz-sim8")) / "gz-sim-8/plugins"
    engines = Path(output("pkg-config", "--variable=libdir", "gz-physics7")) / "gz-physics-7/engine-plugins"
    paths = {"gz-sim-physics-system": sim, "gz-sim-multicopter-motor-model-system": sim,
             "gz-physics-dartsim-plugin": engines}
    return {name: str((folder / f"lib{name}.so").resolve(strict=True)) for name, folder in paths.items()}


def make_world(folder, raw, plan, case, cg, paths):
    # Flatten the unrotated x500_base include. Keep all masses, joint limits,
    # collision and rotor physics elements. Do not load sensor/render plugins.
    root = ET.Element("sdf", version="1.9")
    world = ET.SubElement(root, "world", name="x500_vv")
    default = ET.parse(raw / "worlds/default.sdf").find("world")
    for name in ("physics", "gravity", "atmosphere", "spherical_coordinates"):
        world.append(default.find(name))
    world.find("physics/real_time_factor").text = "0"
    physics = ET.SubElement(world, "plugin", filename=paths["gz-sim-physics-system"],
                            name="gz::sim::systems::Physics")
    ET.SubElement(physics, "engine").set("filename", paths["gz-physics-dartsim-plugin"])
    base = ET.parse(raw / "models/x500_base/model.sdf").find("model")
    base.set("name", "x500")
    dx = dy = 0.
    if "load" in case:
        # Point load measured from original composite CG in body FRD.
        # Merge into base inertial frame in FLU; rotors remain independent.
        m = case["load"]["mass"]
        x,y,z = case["load"]["pos"]
        pos = (x,-y,cg-z)
        ratio = m/(PROFILES["X500"]["mass"]+m)
        dx,dy,cg = x*ratio,-y*ratio,cg-z*ratio
        body = base.find("link/inertial")
        body.find("mass").text = str(2+m)
        ET.SubElement(body,"pose").text = " ".join(str(v*m/(2+m)) for v in pos)+" 0 0 0"
        for i,a in enumerate("xyz"):
            for j,b in enumerate("xyz"):
                if j < i:
                    continue
                field = body.find("inertia/i"+a+b)
                delta = (sum(v*v for v in pos) if i==j else 0.) - pos[i]*pos[j]
                field.text = str(float(field.text)+2*m/(2+m)*delta)
    if "pressure_hpa" in case:
        ET.SubElement(world.find("atmosphere"),"pressure").text = str(case["pressure_hpa"]*100)
    base.find("pose").text = f"0 0 {plan['height_m'] - cg} 0 0 {math.pi/2}"
    for link in base.findall("link"):
        for skip in link.findall("visual") + link.findall("sensor"):
            link.remove(skip)
    if case.get("fixed"):
        weld = ET.SubElement(base, "joint", name="test_stand", type="fixed")
        ET.SubElement(weld, "parent").text = "world"
        ET.SubElement(weld, "child").text = "base_link"
    quad = ET.parse(raw / "models/x500/model.sdf").find("model")
    motors = quad.findall("plugin[motorNumber]")
    for motor in motors:
        motor.set("filename", paths[motor.get("filename")])
        if "prop_izz" in case:
            motor.find("rotorVelocitySlowdownSim").text = "1"
            iz = case["prop_izz"]
            link = base.find("link[@name='%s']" % motor.findtext("linkName"))
            for axis in "xyz":
                link.find(f"inertial/inertia/i{axis}{axis}").text = str(iz if axis=="z" else iz/2)
    slowdown, = {float(m.findtext("rotorVelocitySlowdownSim")) for m in motors}
    probe = ET.SubElement(base, "plugin", name="kestrel::OpenLoop", filename="libX500OpenLoop.so")
    for name, value in dict(cg_x=dx, cg_y=dy, cg_z=cg, slowdown=slowdown, vn=case.get("vn", 0), ve=case.get("ve", 0)).items():
        ET.SubElement(probe, name).text = str(value)
    base.extend(motors)
    world.append(base)
    ET.indent(root)
    ET.ElementTree(root).write(folder / "world.sdf", encoding="utf-8", xml_declaration=True)


def prepare(folder, raw, plan, case, cg, paths):
    folder.mkdir()
    scenario = load(SCENARIO)
    vehicle = scenario["vehicles"][0]
    if (scenario["dt"] != plan["dt_s"] or plan["dt_s"] != .004
            or plan["motor_limit_rad_s"] != PROFILES["X500"]["max_w"]
            or scenario["wind_ned_mps"] != [0, 0, 0] or any(cg[:2])):
        raise ValueError("Unexpected X500 reference settings")
    vehicle["initial"] = dict(pos_ned=[0, 0, -plan["height_m"]],
                              vel_ned=[case.get("vn", 0), case.get("ve", 0), 0])
    if case.get("fixed"):
        vehicle["fdm"]["init_properties"] = {"forces/hold-down": 1}
    if "load" in case or "prop_izz" in case:
        save(folder / "variant.json", {k:case[k] for k in ("load","prop_izz") if k in case})
    if "wind_east" in case:
        wind = [w for n,w in case["wind_east"] for _ in range(n)]
        if len(wind) != len(commands(case)):
            raise ValueError("Invalid wind duration")
        save(folder/"wind.json", wind)
        (folder/"wind.txt").write_text("".join(f"{w}\n" for w in wind))
    if "pressure_hpa" in case:
        scenario["weather"] = dict(pressure_hpa=case["pressure_hpa"])
    save(folder / "scenario.json", scenario)
    make_world(folder, raw, plan, case, cg[2], paths)
    with (folder / "commands.csv").open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["step", *COMMAND])
        inputs = commands(case)
        for step, u in enumerate(inputs, 1):
            writer.writerow([step, *u])
    return len(inputs)


def read_forces(folder):
    """Extra channels unavailable through the public 35-field Rust protocol."""
    import jsbsim
    request = load(folder / "request.json")
    dt = request["dt"]
    spec, = request["vehicles"]
    v = Vehicle(jsbsim, spec, dt)
    fdm = v.fdm
    if (spec["model"] != "X500" or bool(spec["physics"]) != (folder/"variant.json").exists() or spec["weather"]["gust_mps"]
            or spec["weather"]["turbulence_mps"] or not v.quad or v.quad.battery):
        raise ValueError("Unexpected Kestrel physics or wind overrides")
    wind = load(folder/"wind.json") if (folder/"wind.json").exists() else None
    keys = ["forces/hold-down", "simulation/gravity-model", "accelerations/gravity-ft_sec2",
            "atmosphere/rho-slugs_ft3", "inertia/mass-slugs"]
    keys += [f"simulation/integrator/{a}/{b}" for a in ("position", "rate")
             for b in ("translational", "rotational")]
    keys += [f"inertia/i{k}-slugs_ft2" for k in ("xx", "yy", "zz", "xy", "xz", "yz")]
    save(folder / "jsbsim_ic.json", {key: fdm[key] for key in keys})
    with (folder / "commands.csv").open() as stream, (folder / "jsbsim.csv").open("w", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(TIME + COMMAND + MOTORS + STATE + WRENCH)
        for row in csv.DictReader(stream):
            u = [float(row[key]) / PROFILES["X500"]["max_w"] for key in COMMAND]
            v.apply_wind([0., wind[int(row["step"])-1] if wind else 0., 0.])
            v.apply_controls(u)
            if not fdm.run():
                raise RuntimeError("JSBSim force replay failed")
            f = [fdm[f"forces/fb{a}-external-lbs"] * LBF_TO_N for a in "xyz"]
            m = [fdm[f"moments/{a}-external-lbsft"] * LBF_TO_N * .3048 for a in "lmn"]
            reaction = fdm["external_reactions/reaction/magnitude-lbsft"] * LBF_TO_N * .3048
            writer.writerow([row["step"], fdm.get_sim_time(), *[1000*x for x in u],
                             *v.quad.speed, *v.quad.force, *v.record()[2:12],
                             f[0], f[1], -f[2], reaction, *m])


def build(work):
    # Use Cargo's emitted path (also works with a shared CARGO_TARGET_DIR).
    lines = output("cargo", "build", "--locked", "--no-default-features", "--example",
                   "x500_open_loop", "--message-format=json-render-diagnostics").splitlines()
    exe, = [Path(m["executable"]) for m in map(json.loads, lines)
            if m.get("executable") and m["target"]["name"] == "x500_open_loop"]
    probe = work / "libX500OpenLoop.so"
    flags = shlex.split(output("pkg-config", "--cflags", "--libs", "gz-sim8", "gz-plugin2"))
    subprocess.run(["g++", "-fPIC", "-shared", "-Wall", "-Wextra", "-O1", HERE / "open_loop.cc",
                    "-o", probe, *flags], check=True)
    return exe, probe


def run_case(folder, n, exe, probe, seed):
    env = dict(os.environ, FLIGHT_SIM_PYTHON=sys.executable,
               FLIGHT_SIM_BRIDGE=str(ROOT / "python/jsbsim_bridge.py"), JSBSIM_DEBUG="0",
               GZ_SIM_SYSTEM_PLUGIN_PATH=str(probe.parent),
               GZ_PARTITION=f"kestrel_vv_{os.getpid()}_{folder.name}", GZ_IP="127.0.0.1")
    env.pop("KESTREL_TIMING", None)
    for name, cmd in [("kestrel", [exe]), ("gazebo", ["gz", "sim", "-s", "-r", "-v", "4",
                        "--seed", str(seed), "--iterations", str(n), str(folder / "world.sdf")])]:
        log = folder / f"{name}.log"
        # Gazebo buffers stdout, while stderr can interrupt a system name in
        # the middle of a line if both descriptors point to the same file.
        try:
            result = subprocess.run(cmd, env=env, cwd=folder, capture_output=True, timeout=90)
        except subprocess.TimeoutExpired as error:
            log.write_bytes((error.stdout or b"") + b"\n--- stderr ---\n" + (error.stderr or b""))
            raise
        log.write_bytes(result.stdout + b"\n--- stderr ---\n" + result.stderr)
        detail = re.sub(r"\x1b\[[0-9;]*m", "", log.read_text(encoding="utf-8", errors="replace"))
        gazebo_error = ("[Err]" in detail or "gz::physics::dartsim::Plugin" not in detail
                         or detail.count("gz::sim::systems::MulticopterMotorModel") != 4)
        if result.returncode or (name == "gazebo" and gazebo_error):
            motors = detail.count("gz::sim::systems::MulticopterMotorModel")
            raise RuntimeError(f"{name} run failed (exit {result.returncode}, motor systems {motors}); "
                               f"inspect {log}\n{detail[-2500:]}")
    read_forces(folder)


def loaded_libraries(folder):
    """Resolve the loaded Gazebo / DART libraries recorded by the in-process probe."""
    libs = {}
    for line in (folder / "libraries.txt").read_text().splitlines():
        path = Path(line).resolve(strict=True)
        libs[path.name] = digest(path)
    for required in ("libgz-sim8.so.", "libgz-sim8-physics-system.so.",
                     "libgz-sim8-multicopter-motor-model-system.so.",
                     "libgz-physics7-dartsim-plugin.so.", "libdart.so."):
        if sum(key.startswith(required) for key in libs) != 1:
            raise RuntimeError(f"Expected exactly one {required} in {folder}/libraries.txt")
    return libs


def collect(out, models, work):
    import jsbsim
    if jsbsim.__version__ != "1.3.3" or not output("pkg-config", "--modversion", "gz-sim8").startswith("8."):
        raise RuntimeError("Require JSBSim 1.3.3 and Gazebo Sim 8 (Harmonic)")
    out.mkdir(parents=True, exist_ok=False)
    raw = out / "raw"
    audit = snapshot(models, raw / "models_snapshot")
    save(raw / "alignment.json", audit)
    shutil.copyfile(HERE / "plan.json", raw / "plan.json")
    plan = load_plan(raw / "plan.json")
    sources = [ROOT / name for name in ("Cargo.lock", "Cargo.toml", "crates/config/Cargo.toml",
               "src/lib.rs", "crates/config/src/lib.rs", "crates/config/src/fdm.rs", "crates/config/src/config.rs",
               "crates/config/src/physics.rs", "crates/config/src/math.rs", "src/fdm/mod.rs", "src/fdm/jsbsim.rs",
               "examples/x500_open_loop.rs", "python/jsbsim_bridge.py", "python/quad_profiles.py", "python/rotor_dynamics.py",
               "tools/x500_alignment.py", "tools/x500_vv/open_loop.cc", "tools/x500_vv/common.py",
               "tools/x500_vv/run.py")] + [SCENARIO]
    source_hashes = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    paths = plugins()
    exe, probe = build(work)
    manifest = dict(started_utc=datetime.now(timezone.utc).isoformat(), plan_sha256=digest(raw / "plan.json"),
                    platform=platform.platform(), python=platform.python_version(), jsbsim=jsbsim.__version__,
                    jsbsim_native_sha256=digest(Path(inspect.getfile(jsbsim.FGFDMExec))),
                    rust=output("rustc", "--version"), compiler=output("g++", "-dumpfullversion"),
                    packages={p: output("pkg-config", "--modversion", p) for p in
                              ("gz-sim8", "gz-physics7", "gz-transport13", "sdformat14")},
                    gz_sim=output("gz", "sim", "--versions"), engine="gz-physics-dartsim-plugin",
                    model_revision=PIN, source_sha256=source_hashes, executable_sha256=digest(exe),
                    plugin_sha256=digest(probe), cases={})
    for key, case in plan["cases"].items():
        folder = raw / key
        n = prepare(folder, raw / "models_snapshot", plan, case, audit["cg_flu_m"], paths)
        print(f"{key} · {case['name']} · {n} steps", flush=True)
        run_case(folder, n, exe, probe, plan["seed"])
        libs = loaded_libraries(folder)
        if manifest.setdefault("loaded_sha256", libs) != libs:
            raise RuntimeError("Gazebo library set changed between cases")
        for library, package in (("libgz-sim8.so.", "gz-sim8"),
                                 ("libgz-sim8-physics-system.so.", "gz-sim8"),
                                 ("libgz-sim8-multicopter-motor-model-system.so.", "gz-sim8"),
                                 ("libgz-physics7.so.", "gz-physics7"),
                                 ("libgz-physics7-dartsim-plugin.so.", "gz-physics7")):
            if library + manifest["packages"][package] not in libs:
                raise RuntimeError(f"{key}: {library} runtime and development package versions differ")
        manifest["dart"] = next(re.sub(r"^libdart\.so\.", "", s) for s in libs if s.startswith("libdart.so."))
        _, _, delta = pair(folder, plan, case)
        manifest["cases"][key] = dict(steps=n, replay_max_abs=delta)
    if any(digest(ROOT / key) != value for key, value in source_hashes.items()):
        raise ValueError("Sources changed during collection")
    manifest["finished_utc"] = datetime.now(timezone.utc).isoformat()
    manifest["raw_sha256"] = {str(p.relative_to(raw)): digest(p) for p in sorted(raw.rglob("*")) if p.is_file()}
    save(out / "manifest.json", manifest)
    print(f"Validated all {len(manifest['cases'])} pairs. Raw data: {raw}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, required=True,
                        help="PX4-gazebo-models Git repository or archived raw/models_snapshot")
    parser.add_argument("--out", type=Path, required=True, help="new directory; existing evidence is never overwritten")
    parser.add_argument("--collect-only", action="store_true")
    parser.add_argument("--compare", type=Path, help="compare CSV hashes with another verified run")
    parser.add_argument("--check", action="store_true", help="return 2 on any failed gate")
    args = parser.parse_args()
    if args.collect_only and (args.check or args.compare):
        parser.error("--check and --compare require analysis")
    os.environ["JSBSIM_DEBUG"] = "0"
    with TemporaryDirectory(prefix="x500-vv-") as work:
        collect(args.out.resolve(), args.models.resolve(), Path(work))
    if not args.collect_only:
        from analyze import analyze
        passed = analyze(args.out.resolve(), args.compare)
        if args.check and not passed:
            return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
