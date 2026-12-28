"""Picoban 90 x 70 x 55. Design units: mm, degrees, dimensionless gain."""

import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
XML = (ROOT / "hybrid.xml").read_text()
with np.load(ROOT / "hybrid.npz") as data:
    BASE = dict(data)

# nominal, min, max, initial sampling sigma
SPACE = {
    "shoulder_x": (2, -4, 6, 1.5),
    "shoulder_z": (0, -4, 4, 1.5),
    "battery_x": (1, -11, 3, 3),
    "battery_z": (27, 23, 39, 4),
    "head_side": (32, 24, 36, 3),
    "hip_x": (0, -4, 4, 1.5),
    "sole_dx": (0, -5, 5, 2),
}
for pose in ("back", "front"):
    for key in ("shoulder", "elbow", "hip", "knee", "ankle"):
        SPACE[pose + "_" + key] = (0, -10, 10, 3)
    SPACE[pose + "_imu"] = (1, 0.7, 1.3, 0.09)
NOM, LOW, HIGH, SIGMA = np.array(list(SPACE.values()), float).T


def vec(*v):
    return " ".join(str(x / 1000) for x in v)


def design(x):
    sx, sz, bx, bz, head, hip, foot = x[:7]
    tree = ET.fromstring(XML)
    torso = tree.find("worldbody/body")
    battery, _, _, skull = torso.findall("geom")
    battery.set("pos", vec(bx, 0, bz))
    skull.set("size", vec(*([head / 2] * 3)))
    skull.set("pos", vec(0, 0, 77.125 + head / 2))
    # Hollow shell, fixed wall thickness approximation.
    skull.set("mass", str(0.012 * (head / 32) ** 2))
    for side in ["1", "-1"]:
        for name, pos in [("sp", vec(sx, 0, sz)), ("yaw", vec(hip, 0, 0))]:
            torso.find(f"body[@name='{name + side}']").set("pos", pos)
        sole = torso.find(f".//body[@name='ar{side}']/geom")
        if foot:
            pos = sole.get("pos").split()
            pos[0] = str(float(pos[0]) + foot / 1000)
            sole.set("pos", " ".join(pos))
    return ET.tostring(tree, encoding="unicode")


def motion(x, m):
    p = BASE.copy()
    for i in range(2):
        a = x[7 + 6 * i : 13 + 6 * i]
        u = BASE[f"u{i}"].copy()
        # Smooth pulse through the push-off, preserving the final hold.
        phase = np.clip((np.arange(len(u)) - [340, 450][i]) / 360, 0, 1)
        pulse = np.sin(np.pi * phase) ** 2
        pulse[phase == 1] = 0
        for j in (0, 9):
            u[:, j + np.array([0, 2, 5, 6, 7])] += pulse[:, None] * np.radians(a[:5])
        p[f"u{i}"] = np.clip(u, *m.jnt_range[1:].T)
        p[f"g{i}"] = BASE[f"g{i}"] * a[5]
    return p


def build(x):
    m = mj.MjModel.from_xml_string(design(x))
    return m, motion(x, m)


def cases(seed, n):
    rng = np.random.default_rng(seed)
    return [
        (float(mu), float(kp), int(rng.integers(2**31)))
        for mu, kp in rng.uniform([0.75, 4.56], [0.95, 5.04], (n, 2))
    ]


def noise(seed, n):
    return np.random.default_rng(seed).normal(size=(n, 2)) * np.radians([0.5, 3])


def set_case(m, c):
    mu, kp, _ = c
    m.geom_friction[:, 0] = mu
    m.actuator_gainprm[:, 0] = kp
    m.actuator_biasprm[:, 1] = -kp
