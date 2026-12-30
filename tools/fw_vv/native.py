"""Stock Gazebo Harmonic AdvancedLiftDrag parameter translation."""

import math
import xml.etree.ElementTree as ET
import numpy as np

MASS = 0.001
INERTIA = 1e-7


def world(xml, p, rho, mode):
    assert mode in ("native", "delayed")
    root = ET.fromstring(xml)
    model = root.find("world/model")
    wing = model.find("plugin")
    ET.SubElement(wing, "native_ald").text = "true"
    # Fixed links at the CG expose prescribed joint positions to the plugin.
    # Reserve their mass and inertia out of the original single rigid body.
    base = model.find("link/inertial")
    base.find("mass").text = str(p["mass_kg"] - 3 * MASS)
    for key in ("ixx", "iyy", "izz"):
        base.find("inertia/" + key).text = str(p[key] - 3 * INERTIA)
    ald = ET.SubElement(
        model,
        "plugin",
        name="gz::sim::systems::AdvancedLiftDrag",
        filename="gz-sim-advanced-lift-drag-system",
    )
    ar = p["span_m"] ** 2 / p["area_m2"]
    stall = (p["cl_max"] - p["cl0"]) / p["cla"]
    params = dict(
        link_name="base_link",
        cp="0 0 0",
        forward="1 0 0",
        upward="0 0 1",
        area=p["area_m2"],
        mac=p["area_m2"] / p["span_m"],
        AR=ar,
        air_density=rho,
        eff=1 / (math.pi * ar * p["induced"]),
        CL0=p["cl0"],
        CLa=p["cla"],
        CD0=p["cd0"],
        CYb=-0.65,
        Cellb=-0.065,
        Cenb=0.1,
        Cema=p["cm_alpha"],
        Cema_stall=p["cm_alpha"],
        Cellp=-0.5,
        Cemq=-10,
        Cenr=-0.22,
        alpha_stall=stall if mode == "native" else math.radians(80),
        num_ctrl_surfaces=3,
    )
    for key, val in params.items():
        ET.SubElement(ald, key).text = str(val)
    for i, deriv in enumerate(
        [
            dict(Cell=p["cl_a"]),
            dict(CL=-0.22, Cem=p["cm_e"]),
            dict(CY=-0.17, Cen=p["cn_r"]),
        ]
    ):
        name = f"surface{i}"
        model.append(
            ET.fromstring(f"""<link name="carrier{i}"><inertial><mass>{MASS}</mass>
            <inertia><ixx>{INERTIA}</ixx><iyy>{INERTIA}</iyy><izz>{INERTIA}</izz></inertia>
            </inertial></link>""")
        )
        model.append(
            ET.fromstring(
                f'<joint name="{name}" type="fixed"><parent>base_link</parent><child>carrier{i}</child></joint>'
            )
        )
        ctrl = ET.SubElement(ald, "control_surface")
        ET.SubElement(ctrl, "name").text = name
        ET.SubElement(ctrl, "direction").text = "1"
        for key in ("CD", "CY", "CL", "Cell", "Cem", "Cen"):
            ET.SubElement(ctrl, key + "_ctrl").text = str(
                math.radians(deriv.get(key, 0))
            )
    ET.SubElement(model, "plugin", name="kestrel::ReadLoads", filename="libWing.so")
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def check(d, log, steps, count):
    assert "gz::sim::systems::AdvancedLiftDrag" in log and "kestrel::ReadLoads" in log
    assert "[Err]" not in log
    loads = np.loadtxt(d / "wrench.csv", delimiter=",")
    np.testing.assert_array_equal(loads[:, 0], np.arange(1, count * steps + 1))
    assert np.isfinite(loads).all() and loads[0, 3] < -30
    raw = d / "gazebo.csv"
    values = np.loadtxt(raw, delimiter=",", skiprows=1)
    np.testing.assert_array_equal(values[:, 12:17], 0)
    header = raw.read_text().splitlines()[0]
    values[:, 11:17] = loads[steps - 1 :: steps, 1:]
    np.savetxt(raw, values, delimiter=",", header=header, comments="", fmt="%.17g")
