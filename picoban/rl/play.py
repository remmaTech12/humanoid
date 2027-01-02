"""Run the learned policies in the original 2 ms simulation; NumPy and MuJoCo only."""

import argparse
import json
from contextlib import nullcontext
from pathlib import Path

import mujoco as mj
import numpy as np

from robot import (
    DEFAULT, DT, LEAD, PERIOD, SCALE, WALK, Policy, build, clock, indices, observe, randomize, target,
    up_vector, yaw,
)
from run import initial, on_feet, video  # simulation/run.py

HERE = Path(__file__).resolve().parent


class Robot:
    def __init__(self, m, frame=None, delay=0.008, rng=None):
        self.m, self.d, self.frame = m, mj.MjData(m), frame
        self.qi, self.vi = indices(m)
        self.sub = round(DT / m.opt.timestep)
        self.delay = round(delay / m.opt.timestep)
        self.rng = rng
        self.policies = {
            k: Policy(HERE / "policies" / f"{k}.npz")
            for k in ("walk", "getup")
            if (HERE / "policies" / f"{k}.npz").exists()
        }
        self.place("stand")

    def place(self, pose):
        d = self.d = initial(self.m, pose)
        if pose == "stand":
            d.qpos[self.qi] = WALK
            d.qpos[2] = 0.141
        mj.mj_forward(self.m, d)
        self.tgt = d.qpos[self.qi].copy()
        self.task, self.last, self.phase, self.count = None, np.zeros(18), 0.0, 0

    def hold(self, seconds):
        """Let the robot settle with fixed targets."""
        for _ in range(round(seconds / self.m.opt.timestep)):
            self.d.ctrl[:] = self.tgt
            self.advance()

    def advance(self):
        mj.mj_step(self.m, self.d)
        self.count += 1
        if self.frame and self.count % 20 == 0:
            self.frame(self.d)

    def tilt(self):
        return np.degrees(np.arccos(np.clip(up_vector(self.d.qpos[3:7])[2], -1, 1)))

    def upright(self):
        """Standing height and attitude, with nothing but the soles on the floor."""
        floor = self.m.geom("floor").id
        soles = {floor, self.m.geom("left_sole").id, self.m.geom("right_sole").id}
        touching = {int(g) for pair in self.d.contact.geom if floor in pair for g in pair}
        return bool(self.d.qpos[2] > 0.13 and self.tilt() < 15 and touching <= soles)

    def begin(self, up):
        """Pick the front or back motion from the IMU and start from the current targets."""
        self.clip = int(self.policies["getup"].script.choose(up))
        self.at, self.first = -LEAD, self.tgt.copy()

    def act(self, task, command=(0, 0, 0)):
        """One 20 ms policy step."""
        d, command = self.d, np.asarray(command, float)
        up = up_vector(d.qpos[3:7])
        if task != self.task:
            self.task, self.last, self.phase = task, np.zeros(18), 0.0
            if task == "walk":
                # The current target becomes the walking policy's previous action.
                self.last[:12] = np.clip((self.tgt - WALK)[:12] / SCALE["walk"][:12], -4, 4)
            else:
                self.begin(up)
        reference, moving = WALK, np.linalg.norm(command) > 0.01
        if task == "getup":
            script = self.policies["getup"].script
            if self.at > script.ends[self.clip] + 25 and not self.upright():
                self.last = np.zeros(18)
                self.begin(up)  # did not make it: try again
            reference = script.reference(self.clip, self.at, self.first)
            command, moving = script.signal(self.clip, np.array(self.at)), False
            self.at += 1
        gyro = d.qvel[3:6].copy()
        q, qd = d.qpos[self.qi].copy(), d.qvel[self.vi].copy()
        if self.rng is not None:
            gyro += self.rng.normal(size=3) * 0.1
            up += self.rng.normal(size=3) * 0.02
            q += self.rng.normal(size=18) * 0.01
            qd += self.rng.normal(size=18) * 0.3
        obs = observe(gyro, up, command, clock(self.phase, moving), q, qd, self.last)
        self.last = self.policies[task](obs)
        old, self.tgt = self.tgt, target(
            task, reference, self.last, self.m.actuator_ctrlrange)
        for k in range(self.sub):
            d.ctrl[:] = old if k < self.delay else self.tgt
            self.advance()
        self.phase = (self.phase + DT / PERIOD) % 1


def walk(r, command, seconds=6):
    """Stand 0.5 s, walk, then stop for 1.5 s."""
    r.place("stand")
    for _ in range(25):
        r.act("walk")
    p0, h0, last, turn, low = r.d.qpos[:2].copy(), yaw(r.d.qpos[3:7]), None, 0.0, 1.0
    last = h0
    for _ in range(round(seconds / DT)):
        r.act("walk", command)
        h = yaw(r.d.qpos[3:7])
        turn += (h - last + np.pi) % (2 * np.pi) - np.pi
        last, low = h, min(low, r.d.qpos[2])
    dx, dy = r.d.qpos[:2] - p0
    c, s = np.cos(h0), np.sin(h0)
    ok, both = True, 0
    for i in range(75):
        r.act("walk")
        low = min(low, r.d.qpos[2])
        if i >= 50:
            ok &= r.upright()
            both += on_feet(r.m, r.d)
    return {
        # Balance corrections may unload one foot for a moment while standing.
        "success": bool(ok and both >= 22 and low > 0.105),
        "forward_mm": round(float(c * dx + s * dy) * 1000, 1),
        "left_mm": round(float(c * dy - s * dx) * 1000, 1),
        "turn_deg": round(float(np.degrees(turn)), 1),
        "min_height_mm": round(float(low) * 1000, 1),
    }


def tour(r):
    """Forward, turn left, sidestep left, backward, stop."""
    r.place("stand")
    legs = [(0, 0, 0), (0.15, 0, 0), (0, 0, 0.9), (0, 0.07, 0), (-0.09, 0, 0), (0, 0, 0)]
    for command, seconds in zip(legs, (1, 4, 3, 3, 3, 1.5)):
        for _ in range(round(seconds / DT)):
            r.act("walk", command)
    return {"success": r.upright()}


def rise(r, limit=12.0):
    """Get up; success needs the last 0.5 s standing. Also report when it first stood."""
    good, first = 0, None
    for i in range(round(limit / DT)):
        r.act("getup")
        good = good + 1 if r.upright() else 0
        if good == 25 and first is None:
            first = round((i - 24) * DT, 2)
    return {
        "success": good >= 25,
        "stood_at_s": first,  # includes 0.8 s lead-in
        "height_mm": round(float(r.d.qpos[2]) * 1000, 1),
        "tilt_deg": round(float(r.tilt()), 1),
    }


def fall(r, pose, rng=None):
    if pose in ("front", "back"):
        r.place(pose)
        r.hold(0.6)
        return
    d = r.d
    mj.mj_resetData(r.m, d)
    quat = rng.normal(size=4)
    d.qpos[3:7], d.qpos[2] = quat / np.linalg.norm(quat), 0.17
    lim = r.m.actuator_ctrlrange
    r.tgt = np.clip(DEFAULT + rng.normal(size=18) * 0.5, lim[:, 0], lim[:, 1])
    d.qpos[r.qi] = r.tgt
    r.task = None
    r.hold(1.0)


def demo(r):
    """Lie on the back, get up, walk, get knocked over, get up and walk again."""
    fall(r, "back")
    log, mode, good, t, push = [], "getup", 0, 0.0, 0
    left = 250
    while t < 45 and (push < 2 or left > 0):
        if mode == "getup":
            r.act("getup")
            good = good + 1 if r.upright() else 0
            if good >= 75:
                log.append({"t": round(t, 2), "event": "stood up"})
                mode, left = "walk", 250
                push += 1
        else:
            r.act("walk", (0.12, 0, 0) if left > 50 else (0, 0, 0))
            left -= 1
            if push == 1 and left == 100:
                r.d.qvel[0:2] += [0.9, 0.3]
                log.append({"t": round(t, 2), "event": "pushed"})
            if r.tilt() > 50 or r.d.qpos[2] < 0.1:
                log.append({"t": round(t, 2), "event": "fell"})
                mode, good = "getup", 0
        t += DT
    return {"success": mode == "walk" and r.upright(), "events": log}


def evaluate(n, seed, hard):
    """Randomized physics and sensor noise, drawn independently of training.

    The default ranges are those quoted in simulation/README.md; hard uses the training ranges.
    """
    rng = np.random.default_rng(seed)
    rows = {}
    commands = {
        "walk forward": (0.12, 0, 0), "walk back": (-0.08, 0, 0),
        "walk left": (0, 0.06, 0), "turn left": (0, 0, 0.8),
    }
    for name in [*commands, "getup front", "getup back", "getup random",
                 "script walk", "script front", "script back"]:
        rows[name] = []
    for _ in range(n):
        if hard:
            m = randomize(build(), rng)
        else:
            m = build(friction=rng.uniform(0.6, 1.2), torque=rng.uniform(0.27, 0.34))
            k = rng.uniform(0.93, 1.07)
            m.body_mass[1] *= k
            m.body_inertia[1] *= k
            mj.mj_setConst(m, mj.MjData(m))
        r = Robot(m, rng=rng, delay=rng.uniform(0, 0.02))
        if "walk" in r.policies:
            for name, c in commands.items():
                rows[name].append(walk(r, c))
        if "getup" in r.policies:
            for pose in ("front", "back", "random"):
                fall(r, pose, rng)
                rows["getup " + pose].append(rise(r))
        for name in ("walk", "front", "back"):
            rows["script " + name].append(script(m, name))
    out = {}
    for name, x in rows.items():
        if x:
            out[name] = {"success": f"{sum(y['success'] for y in x)}/{n}"}
            for key in x[0]:
                v = [y[key] for y in x if y[key] is not None]
                if key != "success" and v:
                    out[name][key + "_median"] = round(float(np.median(v)), 2)
    return out


def script(m, name):
    from run import simulate

    x = simulate(m, name)
    return {k: x[k] for k in ("success", "forward_mm", "left_mm")}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("walk", "front", "back", "tour", "demo", "eval"))
    p.add_argument("--command", type=float, nargs=3, default=(0.12, 0, 0),
                   metavar=("VX", "VY", "WZ"), help="m/s, m/s, rad/s")
    p.add_argument("--seconds", type=float, default=6)
    p.add_argument("--record", type=Path)
    p.add_argument("--hard", action="store_true", help="eval with the training randomization")
    p.add_argument("--n", type=int, default=32)
    p.add_argument("--seed", type=int, default=12345)
    a = p.parse_args()
    if a.action == "eval":
        for name, row in evaluate(a.n, a.seed, a.hard).items():
            print(name, json.dumps(row))
        return
    m = build(visual=bool(a.record))
    with video(m, a.record) if a.record else nullcontext() as frame:
        r = Robot(m, frame)
        if a.action == "walk":
            out = walk(r, a.command, a.seconds)
        elif a.action == "tour":
            out = tour(r)
        elif a.action == "demo":
            out = demo(r)
        else:
            fall(r, a.action)
            out = rise(r)
    print(json.dumps(out))


if __name__ == "__main__":
    main()
