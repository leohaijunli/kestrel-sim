"""Audit the Gazebo X500 SDF against the stock JSBSim profile, before a paired run."""

from pathlib import Path
import argparse
import hashlib
import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from quad_profiles import PROFILES, LAYOUT

PIN = "bb0b9cf974acf4f1bcb5f5fcf80b88841562dea9"


def audit(root):
    revision = subprocess.check_output(
        ["git", "-C", str(root), "rev-parse", "HEAD"], text=True
    ).strip()
    return audit_sdf(root, revision)


def audit_sdf(root, revision):
    """Check either the working tree or a snapshot exported from a Git commit."""
    files = [root / f"{s}/model.sdf" for s in ("models/x500_base", "models/x500")]
    files.append(root / "worlds/default.sdf")
    base, quad, world = [ET.parse(f).getroot() for f in files]
    checks = {}

    def compare(key, actual, expected):
        checks[key] = dict(
            gazebo=actual,
            kestrel=expected,
            match=math.isclose(actual, expected, abs_tol=1e-10, rel_tol=1e-8),
        )

    p = PROFILES["X500"]
    links = base.findall("model/link")
    if [l.get("name") for l in links] != ["base_link"] + [f"rotor_{i}" for i in range(4)]:
        raise ValueError("Unexpected X500 links")
    masses = [float(l.findtext("inertial/mass")) for l in links]
    poses = [list(map(float, l.findtext("pose", "0 0 0 0 0 0").split())) for l in links]
    if any(any(pose[3:]) or l.find("inertial/pose") is not None for pose, l in zip(poses, links)):
        raise ValueError("Rotated or shifted inertial frame requires a fresh transformation")
    compare("mass_kg", sum(masses), p["mass"])
    cg = [sum(m * q[k] for m, q in zip(masses, poses)) / sum(masses) for k in range(3)]
    for k, axis in enumerate("xyz"):
        inertia = sum(
            float(l.findtext(f"inertial/inertia/i{axis}{axis}"))
            + m * sum((q[j] - cg[j]) ** 2 for j in range(3) if j != k)
            for m, l, q in zip(masses, links, poses)
        )
        compare(f"I{axis}{axis}", inertia, p["inertia"][k])
    plugins = [p for p in quad.findall("model/plugin") if p.find("motorNumber") is not None]
    if sorted(int(m.findtext("motorNumber")) for m in plugins) != list(range(4)):
        raise ValueError("Unexpected motor numbering")
    for motor in plugins:
        i = int(motor.findtext("motorNumber"))
        if motor.findtext("linkName") != f"rotor_{i}":
            raise ValueError("Incorrect motor link")
        for key, tag in [
            ("slowdown", "rotorVelocitySlowdownSim"),
            ("k", "motorConstant"),
            ("torque", "momentConstant"),
            ("drag", "rotorDragCoefficient"),
            ("rolling", "rollingMomentCoefficient"),
            ("max_w", "maxRotVelocity"),
            ("up", "timeConstantUp"),
            ("down", "timeConstantDown"),
        ]:
            compare(f"M{i+1}.{key}", float(motor.findtext(tag)), p[key])
        compare(f"M{i+1}.rotor_izz", float(links[i+1].findtext("inertial/inertia/izz")), p["rotor_izz"])
        a, b = LAYOUT[i]
        for j, expected in enumerate((a * p["xy"][0], b * p["xy"][1], -p["hub"])):
            compare(
                f'M{i+1}.{"xyz"[j]}_FRD',
                (poses[i + 1][j] - cg[j]) * (1 if j == 0 else -1),
                expected,
            )
        compare(f"M{i+1}.ccw", motor.findtext("turningDirection") == "ccw", i < 2)
    compare("step_s", float(world.findtext("world/physics/max_step_size")), 0.004)
    return dict(
        revision=revision,
        pinned=revision == PIN,
        sha256={
            str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest() for f in files
        },
        cg_flu_m=cg,
        checks=checks,
        matched=sum(x["match"] for x in checks.values()),
        gazebo_sensor_hz={
            x.get("type"): float(x.findtext("update_rate")) for x in base.findall(".//sensor")
        },
        pending=[
            "rotating transverse inertia and gyroscopic coupling",
            "contacts",
            "gravity and atmosphere",
            "sensor rates, noise, latency",
            "PX4 allocation and clock",
            "paired trajectories and CPU measurements",
        ],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("models_checkout", type=Path)
    result = audit(parser.parse_args().models_checkout)
    print(json.dumps(result, indent=2))
    if result["matched"] != len(result["checks"]) or not result["pinned"]:
        sys.exit(1)
