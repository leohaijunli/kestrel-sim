"""Kestrel-E, still-air open loop, independent Gazebo and JSBSim integrations."""

import time
import csv, json, math, os, shlex, subprocess, sys, tempfile
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "python"))
import powered, jsbsim

CFG = json.loads((ROOT / "config/powered.json").read_text())
P = CFG["powered"]
HOME = CFG["home"]
V = P["speed_mps"]
LAT = math.radians(HOME["lat_deg"])
G = (
    9.7803253359
    * (1 + 0.00193185265241 * math.sin(LAT) ** 2)
    / math.sqrt(1 - 0.00669437999 * math.sin(LAT) ** 2)
    - 3.086e-6 * 79.11
)
DEN = 1 - 0.00669437999014 * math.sin(LAT) ** 2
RN = 6378137 * (1 - 0.00669437999014) / DEN**1.5 + 79.11
RE = 6378137 / math.sqrt(DEN) + 79.11
FIELDS = "t,v,roll,pitch,yaw,p,q,r,h,n,e,fx,fy,fz,mx,my,mz,throttle,ail,ele,rud,rho,u_body,v_body,w_body".split(
    ","
)
# offset from trim, in throttle fraction and physical degrees. Half-open intervals.
CASES = {
    "F01": [],
    "F02": [(1, 3, 0.2, 0, 0, 0)],
    "F03": [(1, 3, -1, 0, 0, 0)],
    "F04": [(1, 1.4, 0, 0, 3, 0), (1.4, 1.8, 0, 0, -3, 0)],
    "F05": [(1, 1.4, 0, 4, 0, 0), (1.4, 1.8, 0, -4, 0, 0)],
    "F06": [(1, 1.4, 0, 0, 0, 5), (1.4, 1.8, 0, 0, 0, -5)],
    "F07": [(1, 1.6, 0.12, 3, 1.5, 2), (1.6, 2.2, 0.12, -3, -1.5, -2)],
    "F08": [(1, 1.6, 0, 0, 9, 0)],
}


def initialize(f, a, dt):
    f.set_dt(dt)
    for name, x in [
        ("lat-geod-deg", HOME["lat_deg"]),
        ("long-gc-deg", HOME["lon_deg"]),
        ("terrain-elevation-ft", HOME["alt_msl"] / 0.3048),
        ("h-agl-ft", 60 / 0.3048),
        ("psi-true-deg", 0),
        ("theta-deg", math.degrees(a)),
        ("u-fps", V * math.cos(a) / 0.3048),
        ("v-fps", 0),
        ("w-fps", V * math.sin(a) / 0.3048),
    ]:
        f["ic/" + name] = x
    if not f.run_ic():
        raise RuntimeError("initialization failed")


def trim(rho):
    # Solve pitch moment, axial and normal balance including upward thrust.
    low, high = 0, 0.16
    qs = 0.5 * rho * V * V * P["area_m2"]
    for _ in range(64):
        a = (low + high) / 2
        de = -P["cm_alpha"] * a / P["cm_e"]
        cl = P["cl0"] + P["cla"] * a - 0.22 * de
        cd = P["cd0"] + P["induced"] * cl**2 + 0.035 * de**2
        if qs * (cl + cd * math.tan(a)) < G * P["mass_kg"]:
            low = a
        else:
            high = a
    available = min(P["max_thrust_n"] * rho / 1.225, P["power_w"] * P["efficiency"] / V)
    return a, [
        qs * cd / math.cos(a) / available,
        0,
        math.degrees(de) / P["throw_deg"],
        0,
    ]


def world(dt, rho, a, u):
    params = dict(P, dt=dt, rho0=rho, alpha=a, power=u[0], elevator=u[2])
    tags = "".join(f"      <{k}>{v}</{k}>\n" for k, v in params.items())
    return f"""<sdf version="1.9">
<world name="open_loop">
  <gravity>0 0 {-G}</gravity>
  <physics name="fixed" type="ignored"><max_step_size>{dt}</max_step_size><real_time_factor>0</real_time_factor></physics>
  <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system">
    <engine><filename>gz-physics-dartsim-plugin</filename></engine>
  </plugin>
  <model name="Kestrel-E">
    <pose>0 0 60 0 {-a} 0</pose>
    <link name="base_link">
      <inertial><mass>{P['mass_kg']}</mass>
        <inertia><ixx>{P['ixx']}</ixx><iyy>{P['iyy']}</iyy><izz>{P['izz']}</izz>
        <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="wing"><geometry><box><size>{P['area_m2']/P['span_m']} {P['span_m']} 0.025</size></box></geometry></visual>
    </link>
    <plugin name="kestrel::Wing" filename="libWing.so">
{tags}    </plugin>
  </model>
</world>
</sdf>
"""


def run(
    out,
    case,
    hz,
    match=False,
    steps=1,
    prime=False,
    ald=None,
    model="linear",
    trim_fn=trim,
):
    d = out / ("matched" if match else str(hz)) / case
    d.mkdir(parents=True, exist_ok=True)
    dt = 1 / hz
    internal = dt / steps
    timings = []
    count = 6 * hz
    with tempfile.TemporaryDirectory() as tmp:
        f = powered.aircraft(tmp, P)
        assert (
            math.isclose(P["altitude_m"], 60)
            and not any(CFG["wind_ned_mps"])
            and CFG["dt"] == 0.004
        )
        initialize(f, 0, internal)
        rho = f["atmosphere/rho-slugs_ft3"] * 515.3788
        a, u = trim_fn(rho)
        (d / "trim.json").write_text(
            json.dumps(dict(alpha_rad=a, targets=u, rho=rho, model=model))
        )
        initialize(f, a, internal)
        pilot = powered.Pilot(P, model)
        pilot.act = u.copy()
        if prime:
            # Populate external forces before JSBSim seeds integration history.
            pilot.external = u
            pilot.step(f, 0, 0)
            if not f.run_ic():
                raise RuntimeError("trim initialization failed")
        inertia = {
            k: f["inertia/" + k + "-slugs_ft2"] * 1.3558179483314
            for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        }
        measured = dict(
            inertia,
            mass=f["inertia/mass-slugs"] * 14.5939029372,
            cg=[f["inertia/cg-" + axis + "-in"] * 0.0254 for axis in "xyz"],
            area=f["metrics/Sw-sqft"] * 0.3048**2,
            span=f["metrics/bw-ft"] * 0.3048,
            chord=f["metrics/cbarw-ft"] * 0.3048,
        )
        (d / "jsbsim.json").write_text(json.dumps(measured, indent=2))
        xml = world(internal, rho, a, u)
        if steps > 1:
            xml = xml.replace("<dt>", f"<substeps>{steps}</substeps>\n      <dt>")
        if match:
            for name in ["ixx", "iyy", "izz"]:
                xml = xml.replace(
                    f"<{name}>{P[name]}</{name}>", f"<{name}>{measured[name]}</{name}>"
                )
        if ald:
            import native

            xml = native.world(xml, P, rho, ald)
        (d / "world.sdf").write_text(xml)
        with (d / "commands.txt").open("w") as inp, (d / "kestrel.csv").open(
            "w"
        ) as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(FIELDS)
            for k in range(count):
                cmd = u.copy()
                for start, end, th, ail, ele, rud in CASES[case]:
                    if round(hz * start) <= k < round(hz * end):
                        cmd = [
                            max(0, u[0] + th),
                            ail / P["throw_deg"],
                            u[2] + ele / P["throw_deg"],
                            rud / P["throw_deg"],
                        ]
                print(k + 1, *cmd, file=inp)
                pilot.external = cmd
                den = f["atmosphere/rho-slugs_ft3"] * 515.3788
                start = time.perf_counter_ns()
                pilot.advance(f, k * dt, dt, steps)
                timings.append(time.perf_counter_ns() - start)
                loads = [
                    f[f"external_reactions/f{i}/magnitude"] * 4.44822161526
                    for i in "xyz"
                ] + [
                    f[f"external_reactions/m{i}/magnitude-lbsft"] * 1.355817948
                    for i in "xyz"
                ]
                speed = math.hypot(
                    *(f["velocities/" + i + "-fps"] * 0.3048 for i in "uvw")
                )
                angles = [
                    math.degrees(math.remainder(f["attitude/" + i + "-rad"], math.tau))
                    for i in ["phi", "theta", "psi"]
                ]
                rates = [math.degrees(f["velocities/" + i + "-rad_sec"]) for i in "pqr"]
                north = math.radians(f["position/lat-geod-deg"] - HOME["lat_deg"]) * RN
                east = (
                    math.radians(f["position/long-gc-deg"] - HOME["lon_deg"])
                    * math.cos(LAT)
                    * RE
                )
                writer.writerow(
                    [
                        (k + 1) * dt,
                        speed,
                        *angles,
                        *rates,
                        f["position/h-agl-ft"] * 0.3048,
                        north,
                        east,
                        *loads,
                        *pilot.act,
                        den,
                        *(f["velocities/" + ax + "-fps"] * 0.3048 for ax in "uvw"),
                    ]
                )
    np.savetxt(d / "kestrel.ns", timings, fmt="%d")
    if prime and not ald:
        # Reuse the independent Gazebo runs. Only JSBSim startup changed.
        return
    env = dict(
        os.environ,
        GZ_SIM_SYSTEM_PLUGIN_PATH=str(
            out if (out / "libWing.so").exists() else out.parent
        )
        + os.pathsep
        + os.getenv("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
        GZ_IP="127.0.0.1",
        GZ_PARTITION=f"fw_{os.getpid()}_{case}_{hz}",
    )
    env.pop("GZ_SIM_SERVER_CONFIG_PATH", None)
    with (d / "gazebo.log").open("w") as log:
        subprocess.run(
            [
                "gz",
                "sim",
                "-s",
                "-r",
                "-v",
                "4",
                "--iterations",
                str(count * steps),
                "world.sdf",
            ],
            cwd=d,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
            timeout=70,
        )
    ns = np.loadtxt(d / "gazebo.ns")
    assert ns.shape == (count,) and np.all(ns > 0)
    readback = np.loadtxt(d / "gazebo.inertia")
    expected = [
        P["mass_kg"],
        *[(measured if match else P)[key] for key in ("ixx", "iyy", "izz")],
        *([0] * 6),
    ]
    if ald:
        readback[:4] += [3 * native.MASS, *([3 * native.INERTIA] * 3)]
    np.testing.assert_allclose(readback, expected, rtol=1e-10, atol=1e-12)
    logdata = (d / "gazebo.log").read_text()
    assert "gz::physics::dartsim::Plugin" in logdata and "kestrel::Wing" in logdata
    if ald:
        native.check(d, logdata, steps, count)
    k, g = [
        np.loadtxt(d / (n + ".csv"), skiprows=1, delimiter=",")
        for n in ["kestrel", "gazebo"]
    ]
    assert k.shape == g.shape == (count, len(FIELDS)) and np.isfinite([k, g]).all()
    assert np.max(np.abs(k[:, [0, 17, 18, 19, 20]] - g[:, [0, 17, 18, 19, 20]])) < 1e-9
    print(
        case,
        hz,
        "max abs [v,roll,pitch,yaw,p,q,r,h]",
        abs(k - g).max(axis=0)[1:9],
        flush=True,
    )


if __name__ == "__main__":
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if sys.argv[2:] == ["--prime"]:
        for case in CASES:
            for steps in (1, 2, 4, 8):
                run(out / f"prime{steps}", case, 250, steps=steps, prime=True)
        sys.exit(0)
    flags = shlex.split(
        subprocess.check_output(
            ["pkg-config", "--cflags", "--libs", "gz-sim8", "gz-plugin2"], text=True
        )
    )
    subprocess.run(
        [
            "g++",
            "-O2",
            "-fPIC",
            "-shared",
            str(HERE / "aero.cc"),
            "-o",
            str(out / "libWing.so"),
            *flags,
        ],
        check=True,
    )
    if sys.argv[2:] == ["--polar"]:
        from polar_vv import suite

        suite(out)
        sys.exit(0)
    if sys.argv[2:] == ["--native"]:
        for mode in ("native", "delayed"):
            for case in CASES:
                run(out / mode, case, 250, steps=4, prime=True, ald=mode)
        sys.exit(0)
    if sys.argv[2:] == ["--sweep"]:
        # Rotate the order to spread host load effects across the step sizes.
        for i, case in enumerate(CASES):
            for j in range(4):
                steps = 2 ** ((j + i) % 4)
                print("substeps", steps, case, flush=True)
                run(out / str(steps), case, 250, steps=steps)
        sys.exit(0)
    for hz in [250, 1000]:
        for case in CASES:
            run(out, case, hz)
    for case in CASES:
        run(out, case, 250, match=True)
