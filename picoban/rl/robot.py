"""Definitions shared by training and playback. Joints always follow servo ID order."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

SIM = Path(__file__).resolve().parents[1] / "simulation"
sys.path.insert(0, str(SIM))
from model import xml  # noqa: E402

DT = 0.02  # policy period, s
PERIOD = 0.5  # gait cycle, s
STAND_Z = 0.138  # torso height in the default pose, m

LEG = [0, 0, -0.3, 0.6, -0.3, 0]  # yaw, roll, pitch, knee, ankle pitch, ankle roll
DEFAULT = np.array([*LEG, *LEG, 0, -0.1, 0, 0, 0.1, 0])
SCALE = {
    "walk": np.array([0.5] * 12 + [0.0] * 6),  # legs only; the arms are held still
    "getup": np.array([0.3] * 12 + [0.5, 0.5, 0.5] * 2),
}
# Arms slightly out while walking, clear of the legs.
WALK = DEFAULT + np.array([0] * 12 + [0, -0.15, 0, 0, 0.15, 0])
OBS = 65

# Left-right reflection: swap sides and flip roll and yaw.
MIRROR = np.array([*range(6, 12), *range(6), 15, 16, 17, 12, 13, 14])
_leg = [-1, -1, 1, 1, 1, -1]
SIGN = np.array([*_leg, *_leg, 1, -1, 1, 1, -1, 1], dtype=float)
OBS_MIRROR = np.concatenate([np.arange(11), *(11 + 18 * i + MIRROR for i in range(3))])
OBS_SIGN = np.concatenate(
    [[-1, 1, -1], [1, -1, 1], [1, -1, -1], [-1, -1], SIGN, SIGN, SIGN]
)


def build(dt=0.002, visual=False, **kwargs):
    """The simulation model with foot sensors added; physics is unchanged."""
    root = ET.fromstring(xml(visual=visual, **kwargs))
    root.find("option").set("timestep", str(dt))
    sensor = root.find("sensor")
    for side in ("left", "right"):
        foot = root.find(f".//body[@name='{side}_ankle_roll']")
        ET.SubElement(
            foot,
            "site",
            name=side + "_foot",
            type="box",
            pos=".00225 0 -.02105",
            size=".033 .020 .004",
            rgba="0 0 0 0",
        )
        ET.SubElement(sensor, "touch", name=side + "_touch", site=side + "_foot")
        for kind in ("framepos", "framelinvel"):
            ET.SubElement(
                sensor,
                kind,
                name=f"{side}_{kind}",
                objtype="site",
                objname=side + "_foot",
            )
    for name, a, b in (
        ("left_arm_leg", "left_shoulder_pitch", "left_hip_yaw"),
        ("right_arm_leg", "right_shoulder_pitch", "right_hip_yaw"),
        ("leg_leg", "left_hip_yaw", "right_hip_yaw"),
    ):
        ET.SubElement(sensor, "contact", name=name, subtree1=a, subtree2=b, num="1", data="found")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def randomize(m, rng, spread=1.0):
    """One robot with its own friction, masses, centre of mass and servos."""

    def draw(lo, hi, size=None, middle=1.0):
        return middle + spread * (rng.uniform(lo, hi, size) - middle)

    m.geom_friction[:, 0] = draw(0.5, 1.2, middle=0.8)
    scale = draw(0.9, 1.1, m.nbody)
    m.body_mass *= scale
    m.body_inertia *= scale[:, None]
    m.body_ipos[m.body("torso").id] += draw(-0.004, 0.004, 3, middle=0)
    k = draw(0.8, 1.2)
    m.actuator_gainprm[:, 0] *= k
    m.actuator_biasprm[:, 1] *= k
    m.actuator_forcerange *= draw(0.8, 1.05)
    m.dof_damping[6:] *= draw(0.8, 1.3)
    mj.mj_setConst(m, mj.MjData(m))
    return m


def indices(m):
    joints = m.actuator_trnid[:, 0]
    return m.jnt_qposadr[joints], m.jnt_dofadr[joints]


def up_vector(quat):
    """World up axis in the torso frame."""
    w, x, y, z = np.moveaxis(quat, -1, 0)
    return np.stack(
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1
    )


def yaw(quat):
    w, x, y, z = np.moveaxis(quat, -1, 0)
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def clock(phase, moving):
    a = 2 * np.pi * phase
    return np.stack([np.sin(a), np.cos(a)], -1) * np.asarray(moving)[..., None]


def observe(gyro, up, command, clk, q, qd, last):
    """Everything here is available on the robot (IMU, encoders, own commands)."""
    return np.concatenate(
        [gyro * 0.25, up, command * [5, 5, 1], clk, q - DEFAULT, qd * 0.1, last], -1
    )


class Policy:
    """Actor exported by train.py, evaluated with NumPy only."""

    def __init__(self, path):
        data = np.load(path)
        self.task = str(data["task"])
        self.mean, self.std = data["mean"], data["std"]
        n = sum(k.startswith("w") for k in data.files)
        if self.task == "getup":
            self.script = Script(data["rows"], data["ends"])
        self.layers = [(data[f"w{i}"], data[f"b{i}"]) for i in range(n)]

    def __call__(self, obs):
        mirrored = self.net(obs[..., OBS_MIRROR] * OBS_SIGN)[..., MIRROR] * SIGN
        return np.clip(0.5 * (self.net(obs) + mirrored), -4, 4)

    def net(self, obs):
        x = np.clip((obs - self.mean) / self.std, -10, 10)
        for i, (w, b) in enumerate(self.layers):
            x = x @ w.T + b
            if i < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return x


LEAD = 40  # steps to move from any pose into the first scripted pose
SETTLE = 50  # steps to go from the end of the script to the default pose


class Script:
    """Get-up reference: the motions in simulation/motions, one row per policy step.

    Clip 0 starts on the front, clip 1 on the back. Steps before 0 lead in from the current
    targets. The policy only adds corrections to this reference.
    """

    def __init__(self, rows, ends):
        self.rows, self.ends = rows, ends

    @classmethod
    def load(cls, stood):
        """stood: for each clip, the step from which the nominal robot keeps standing."""
        ends = np.array(stood) + SETTLE
        rows = np.zeros((2, max(ends) + 1, 18))
        for k, name in enumerate(("front", "back")):
            x = np.radians(np.loadtxt(SIM / "motions" / f"{name}.csv", delimiter=",")[:, 1:])
            t = np.arange(rows.shape[1])
            w = np.clip((t - stood[k]) / SETTLE, 0, 1)[:, None]
            rows[k] = (1 - w) * x[np.minimum(t, len(x) - 1)] + w * DEFAULT
        return cls(rows, ends)

    def choose(self, up):
        return (up[..., 0] > 0).astype(int)

    def reference(self, clip, step, first):
        rows = self.rows[clip, np.clip(step, 0, self.rows.shape[1] - 1)]
        w = np.clip((step + LEAD) / (LEAD - 10), 0, 1)[..., None]
        return (1 - w) * first + w * rows

    def signal(self, clip, step):
        """What the policy is told about the reference, in place of a walking command."""
        left = np.clip(1.2 - step / self.ends[clip], 0.2, 1.4)
        x = np.where(step >= self.ends[clip], 0, np.where(clip == 1, left, -left))
        return np.stack([x * 0.2, 0 * x, 0 * x], -1)


def target(task, reference, action, limits):
    return np.clip(reference + SCALE[task] * action, limits[:, 0], limits[:, 1])
