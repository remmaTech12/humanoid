"""Picoban R97. Design coordinates are mm, masses g. MuJoCo uses SI."""

import itertools
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
GRAY = ".63 .72 .79 1"
BLACK = ".085 .13 .18 1"
HIDDEN = "0 0 0 0"
XYZ = {"x": "1 0 0", "y": "0 1 0", "z": "0 0 1"}


def mm(x):
    return " ".join(f"{n * 0.001:.9g}" for n in x)


def xml(visual=True, torque=0.32, friction=0.8, battery_g=29):
    if not all(np.isfinite(x) and x > 0 for x in (torque, friction, battery_g)):
        raise ValueError("Positive finite parameters required")
    root = ET.fromstring(f"""
    <mujoco model="Picoban R97">
      <compiler angle="degree" autolimits="true"/>
      <option timestep=".002" integrator="implicitfast" cone="elliptic" iterations="40"/>
      <visual><headlight ambient=".5 .5 .5" diffuse=".55 .55 .55"/><global offwidth="1280" offheight="720"/><map znear=".01"/></visual>
      <default>
        <joint damping=".03" armature=".00018"/>
        <geom friction="{friction} .002 .001" solref=".008 1" solimp=".95 .99 .001"/>
      </default>
      <asset>
        <texture type="skybox" builtin="gradient" rgb1=".12 .24 .38" rgb2=".62 .76 .85" width="256" height="1536"/>
        <texture name="tiles" type="2d" builtin="checker" rgb1=".21 .28 .34" rgb2=".28 .36 .42" width="256" height="256"/>
        <material name="floor" texture="tiles" texrepeat="10 10" texuniform="true"/>
      </asset>
      <worldbody>
        <light pos=".6 -.4 1.4" dir="-.4 .3 -1" directional="true"/>
        <geom name="floor" type="plane" material="floor" size="2 2 .05" contype="1" conaffinity="62"/>
        <body name="torso" pos="0 0 .1421">
          <freejoint name="base"/>
          <site name="imu" pos=".01 0 .08" size=".001" rgba="0 0 0 0"/>
        </body>
      </worldbody>
      <actuator/>
      <sensor><gyro site="imu" name="gyro"/><accelerometer site="imu" name="accel"/></sensor>
    </mujoco>""")
    torso = root.find("worldbody/body")
    origins = {torso: np.zeros(3)}
    motors = {}
    assets = {}

    def joint(parent, name, number, xyz, axis, limits):
        node = ET.SubElement(parent, "body", name=name, pos=mm(xyz - origins[parent]))
        origins[node] = np.array(xyz)
        ET.SubElement(
            node, "joint", name=name, axis=XYZ[axis], range="{} {}".format(*limits)
        )
        motors[number] = (name, limits)
        return node

    def box(body, center, size, mass, group=0, mask=0, color=HIDDEN, name=None):
        # Nonzero contype always interacts with the floor. Other bits select self contacts.
        geom = ET.SubElement(
            body,
            "geom",
            type="box",
            pos=mm(center - origins[body]),
            size=mm(np.array(size) / 2),
            mass=str(mass * 0.001),
            rgba=color,
            contype=str(group),
            conaffinity=str(mask),
            group="3" if color == HIDDEN else "0",
        )
        if name:
            geom.set("name", name)

    def mesh(body, path, shift=(0, 0, 0), quat="1 0 0 0"):
        if not visual:
            return
        if path not in assets:
            assets[path] = "mesh" + str(len(assets))
            ET.SubElement(
                root.find("asset"),
                "mesh",
                name=assets[path],
                file=str(ROOT.parent / "cad" / (path + ".stl")),
                scale=".001 .001 .001",
            )
        ET.SubElement(
            body,
            "geom",
            type="mesh",
            mesh=assets[path],
            rgba=GRAY,
            mass="0",
            pos=mm(shift - origins[body]),
            quat=quat,
            contype="0",
            conaffinity="0",
        )

    # Torso STLs are stored as they are printed. Turn and move them into place.
    for part, shift, quat in (
        ("frame", (-1, 0, 0), "1 0 0 0"),
        ("shoulder_bridge", (-0.1, 0, 62), "0 1 0 0"),
        ("head_cap", (3, 0, 97), "0 1 0 0"),
        ("battery_door", (36.8, 0, 31.5), "1 0 -1 0"),
        ("switch_guard", (0, 0, 0), "1 0 0 0"),
    ):
        mesh(torso, "body/" + part, shift, quat)
    # Contact shapes. The printed parts below carry the mass (solid PLA).
    box(torso, [-0.35, 0, 29.5], [74.3, 35.4, 63], 0, 2, name="trunk")
    box(torso, [3, 0, 79], [36, 35.4, 36], 12.6, 2, name="head")
    box(torso, [2, 0, 65], [6, 48.4, 6], 0, 2, name="head_screws")
    box(torso, [8.5, 0, 60], [38.6, 93, 4], 23, 2, name="shoulder_bridge")
    box(torso, [-5.4, 0, 25.2], [54, 80, 60], 39.9)
    box(torso, [33, 0, 31.8], [8, 35, 66], 10)
    box(torso, [-39.8, 0, 31.2], [15, 35, 63], 12.3)
    box(torso, [10, 0, 80], [16, 24, 24], 8, color=BLACK)
    box(torso, [18, 0, 80], [1, 18, 18], 0, color=".02 .42 .62 1")
    box(torso, [-2.8, 0, 49], [1.6, 30, 90], 30)
    box(torso, [24.7, 3.6, 23], [15, 24, 45], battery_g, name="battery")
    box(torso, [-37, 0, 12], [15, 21, 21], 12, color=BLACK)
    # Rear face at X=-47: capsules follow the edges of the flat switch cover.
    corners = [(-45, y, z) for y, z in ((-14, 1.5), (14, 1.5), (14, 57.5), (-14, 57.5))]
    for i, (a, b) in enumerate(itertools.pairwise([*corners, corners[0]])):
        ET.SubElement(
            torso,
            "geom",
            type="capsule",
            name=f"guard{i}",
            size=".002",
            fromto=mm([*a, *b]),
            mass=".0005",
            rgba=HIDDEN,
            contype="2",
            conaffinity="0",
        )
    for s, side, leg_id, arm_id, g, other in [
        (1, "left", 1, 16, 4, 8),
        (-1, "right", 7, 13, 8, 4),
    ]:
        y = s * 28
        # Limb STLs are shared and stored in left-side assembly coordinates.
        leg_shift = [0, y - 28, 0]
        arm_quat = "1 0 0 0" if s == 1 else "0 0 0 1"
        box(torso, [7.5, y, 13], [34, 20, 26], 18, 2, color=BLACK)
        box(torso, [9.5, s * 32.5, 46.7], [34, 26, 20], 18, 2, color=BLACK)
        yaw = joint(torso, side + "_hip_yaw", leg_id, [0, y, 0], "z", (-55, 55))
        box(yaw, [1, y, -5], [54, 18, 8], 11, g, other)
        mesh(yaw, "leg/hip", leg_shift)
        roll = joint(yaw, side + "_hip_roll", leg_id + 1, [0, y, -21.4], "x", (-25, 25))
        hip = joint(
            roll, side + "_hip_pitch", leg_id + 2, [12.75, y, -21.4], "y", (-100, 32)
        )
        box(hip, [21, y, -41], [21, 32, 38], 14.9, g, other | 2)
        mesh(hip, "leg/thigh", leg_shift)
        knee = joint(
            hip, side + "_knee", leg_id + 3, [30.75, y, -61.05], "y", (-30, 70)
        )
        box(knee, [30.75, y, -68.55], [20, 28, 34], 18, g, other | 2 | 16, BLACK)
        box(knee, [22, y, -102], [23, 31, 37], 17.4, g, other | 2 | 16)
        mesh(knee, "leg/shin_knee", leg_shift)
        ankle = joint(
            knee, side + "_ankle_pitch", leg_id + 4, [12.75, y, -119.05], "y", (-43, 43)
        )
        for link, z in ((roll, -28.9), (ankle, -111.55)):
            box(link, [-12.75, y, z], [26, 20, 34], 18, g, other, BLACK)
            box(link, [12.75, y, z], [20, 28, 34], 18, g, other, BLACK)
            box(link, [0, y, z], [49, 27, 34], 11.7, g, other)
            for part in ("servo_block", "servo_spacer"):
                if link is roll:
                    mesh(link, "leg/" + part, [0, y + 28, -140.45], "0 1 0 0")
                else:
                    mesh(link, "leg/" + part, leg_shift)
        foot = joint(
            ankle, side + "_ankle_roll", leg_id + 5, [0, y, -119.05], "x", (-28, 28)
        )
        box(
            foot,
            [2.25, y, -140.05],
            [62, 36, 4],
            15.7,
            g,
            other | 2 | 16,
            name=side + "_sole",
        )
        mesh(foot, "leg/foot", leg_shift)

        y = s * 67.5
        shift = [2, s * 2, 36.7]
        shoulder = joint(
            torso, side + "_shoulder_pitch", arm_id, [2, 47 * s, 46.7], "y", (-175, 175)
        )
        box(shoulder, [2, y, 39.7], [29, 22, 34], 12, 16, 12)
        mesh(shoulder, "arm/shoulder", shift, arm_quat)
        upper = joint(
            shoulder,
            side + "_shoulder_roll",
            arm_id + 1,
            [2, y, 46.7],
            "x",
            (-4, 135) if s == 1 else (-135, 4),
        )
        box(upper, [2, y, 39.2], [29, 20, 34], 18, 16, 12, BLACK)
        box(upper, [2, y, 2.7], [20, 26, 34], 18, 16, 14, BLACK)
        box(upper, [2, y, 20.7], [26, 26, 10], 10)
        mesh(upper, "arm/upper_arm", shift, arm_quat)
        elbow = joint(upper, side + "_elbow", arm_id + 2, [2, y, -4.8], "y", (-80, 45))
        box(elbow, [2, y, -29.3], [17, 31, 47], 10, 16, 14)
        # The tip leans inward to hold the pylon.
        box(elbow, [2, s * 53.5, -80.3], [16, 14, 10], 6, 16, 14, name=side + "_hand")
        mesh(elbow, "arm/forearm", shift, arm_quat)

    # XML actuator ranges are radians even though compiler joint ranges are degrees.
    for i in range(1, 19):
        name, limits = motors[i]
        lo, hi = np.radians(limits)
        ET.SubElement(
            root.find("actuator"),
            "position",
            name=f"id{i}",
            joint=name,
            kp="4",
            kv=".022",
            ctrlrange=f"{lo} {hi}",
            forcerange=f"{-torque} {torque}",
        )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def model(**kwargs):
    return mj.MjModel.from_xml_string(xml(**kwargs))
