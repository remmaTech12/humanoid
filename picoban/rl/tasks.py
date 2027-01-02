"""Batched CPU environments for walking and getting up."""

import mujoco as mj
import numpy as np
from mujoco import rollout

from robot import (
    DEFAULT, DT, LEAD, PERIOD, SIM, STAND_Z, WALK, Script, build, clock, indices, observe, randomize, target,
    up_vector, yaw,
)

FULL = mj.mjtState.mjSTATE_FULLPHYSICS


class Batch:
    critic_extra = 15

    def __init__(self, task, n, seed=0, threads=4, dt=0.004, spread=1.0):
        self.task, self.n = task, n
        self.rng = np.random.default_rng(seed)
        self.sub = round(DT / dt)
        self.horizon = round((20 if task == "walk" else 14) / DT)
        self.m = build(dt)
        self.limits = self.m.actuator_ctrlrange.copy()
        self.qi, self.vi = indices(self.m)
        self.models = [randomize(build(dt), self.rng, spread) for _ in range(n)]
        self.datas = [mj.MjData(self.m) for _ in range(threads)]
        self.pool = rollout.Rollout(nthread=threads)
        self.sensors = {
            self.m.sensor(i).name: slice(
                self.m.sensor_adr[i], self.m.sensor_adr[i] + self.m.sensor_dim[i]
            )
            for i in range(self.m.nsensor)
        }
        self.size = mj.mj_stateSize(self.m, FULL)
        assert self.size == 1 + self.m.nq + self.m.nv
        self.state = np.zeros((n, self.size))
        self.last, self.last2 = np.zeros((n, 18)), np.zeros((n, 18))
        self.tgt = np.tile(DEFAULT, (n, 1))
        self.cmd = np.zeros((n, 3))
        self.phase = np.zeros(n)
        self.vel = np.zeros((n, 3))
        self.steps = np.zeros(n, int)
        self.sens = np.zeros((n, self.m.nsensordata))
        self.delay = self.rng.integers(0, self.sub + 1, n)
        self.bias = np.zeros((n, 18))
        self.smooth = 1.0
        if task == "getup":
            self.bank = self.make_bank()
            slot = np.minimum((self.progress * 20).astype(int), 20)
            slot[self.split :] += 21
            self.groups = [np.arange(self.fallen)] + [
                self.fallen + np.flatnonzero(slot == i) for i in range(42)
            ]
            self.empty = np.array([len(x) == 0 for x in self.groups])
            self.rate = np.zeros(43)
            self.rate[[21, 42]] = 0.5
            self.start, self.score = np.zeros(n, int), np.zeros(n)
            self.clip, self.at = np.zeros(n, int), np.zeros(n, int)
            self.first, self.over = np.zeros((n, 18)), np.zeros(n, bool)
        self.reset(np.ones(n, bool))
        if task == "walk":  # desynchronize episodes
            self.steps = self.rng.integers(0, self.horizon, n)

    def make_bank(self):
        """Fallen states, plus states visited by the scripted get-up motions."""
        m, r, out = self.m, self.rng, []
        self.progress, ends = [], []
        d = mj.MjData(m)
        def save():
            s = np.zeros(self.size)
            mj.mj_getState(m, d, s, FULL)
            s[0] = 0
            return s
        for _ in range(400):
            mj.mj_resetData(m, d)
            quat = r.normal(size=4)
            d.qpos[3:7] = quat / np.linalg.norm(quat)
            d.qpos[2] = 0.17
            pose = DEFAULT + r.normal(size=18) * 0.5
            pose = np.clip(pose, self.limits[:, 0], self.limits[:, 1])
            d.qpos[self.qi] = d.ctrl[:] = pose
            mj.mj_step(m, d, nstep=round(1.0 / m.opt.timestep))
            out.append(save())
        self.fallen = len(out)
        for name in ("front", "back"):
            rows = np.loadtxt(SIM / "motions" / f"{name}.csv", delimiter=",")
            mj.mj_resetData(m, d)
            s = 1 if name == "front" else -1
            d.qpos[3:7] = np.array([1, 0, s, 0]) / np.sqrt(2)
            d.qpos[2] = 0.044 if s == 1 else 0.057
            mj.mj_step(m, d, nstep=150)
            for row in rows:
                d.ctrl[:] = np.radians(row[1:])
                mj.mj_step(m, d, nstep=self.sub)
                out.append(save())
            # Progress of each scripted state: 0 lying, 1 standing for good.
            part = np.array(out[-len(rows):])
            low = (part[:, 3] < 0.13) | (up_vector(part[:, 4:8])[:, 2] < 0.97)
            stood = np.flatnonzero(low)[-1] + 1
            ends.append(stood)
            self.progress.append(np.clip(np.arange(len(rows)) / stood, 0, 1))
        self.split = len(self.progress[0])
        self.progress = np.concatenate(self.progress)
        self.script = Script.load(ends)
        bank = np.array(out)
        self.guide = self.feature(bank[self.fallen :])
        return bank

    def feature(self, s):
        # Scaled so that a squared distance of 1 is "similar".
        return np.concatenate(
            [(s[:, 1 + self.qi] - DEFAULT) / (0.35 * np.sqrt(18)),
             up_vector(s[:, 4:8]) / 0.4, s[:, 3:4] / 0.025], 1)

    def guidance(self):
        """How far along the closest scripted states this state is; yaw and time free."""
        f, g = self.feature(self.state), self.guide
        d2 = (f**2).sum(1)[:, None] + (g**2).sum(1) - 2 * f @ g.T
        return (self.progress * np.exp(-0.5 * np.maximum(d2, 0))).max(1)

    def reset(self, mask):
        k = int(mask.sum())
        if not k:
            return
        r = self.rng
        s = np.zeros((k, self.size))
        if self.task == "walk":
            s[:, 3] = STAND_Z + 0.003
            a = r.uniform(-np.pi, np.pi, k) / 2
            s[:, 4], s[:, 7] = np.cos(a), np.sin(a)
            s[:, 1 + self.qi] = WALK + r.normal(size=(k, 18)) * 0.05
            s[:, 26:28] = r.uniform(-0.05, 0.05, (k, 2))
        else:
            pick = self.draw(mask)
            s[:] = self.bank[pick]
        self.state[mask] = s
        self.tgt[mask] = s[:, 1 + self.qi]
        if self.task == "getup":
            j = pick - self.fallen
            self.clip[mask] = np.where(j >= 0, j >= self.split, self.script.choose(up_vector(s[:, 4:8])))
            self.at[mask] = np.where(j >= 0, j - self.split * (j >= self.split), -LEAD)
            self.first[mask] = s[:, 1 + self.qi]
        self.last[mask] = self.last2[mask] = 0
        self.vel[mask] = 0
        self.steps[mask] = 0
        self.phase[mask] = r.integers(0, 2, k) * 0.5
        self.bias[mask] = r.uniform(-0.03, 0.03, (k, 18))
        self.sens[mask] = 0
        self.sens[np.ix_(mask, range(3, 6))] = 0
        if self.task == "getup":
            self.cmd = self.script.signal(self.clip, self.at)
        self.command(mask)

    def draw(self, mask):
        """Reverse curriculum: start mostly where getting up is neither certain nor hopeless.

        Group 0 holds the random falls; the others are 5% slices of each scripted motion.
        """
        ended = mask & self.over
        for g, ok in zip(self.start[ended], self.score[ended] > 0.5):
            self.rate[g] += 0.05 * (ok - self.rate[g])
        rate = self.rate
        # Value of a slice also rises when the next slice towards standing is mastered.
        ahead = np.maximum(rate, np.append(rate[1:], 1))
        weight = 0.05 + ahead * (1.05 - rate)
        weight[0] = 3 * weight[0] if rate[0] > 0.05 else 0.15 * weight[1:].sum()
        weight[self.empty] = 0
        g = self.rng.choice(len(rate), int(mask.sum()), p=weight / weight.sum())
        self.start[mask] = g
        return np.array([self.rng.choice(self.groups[x]) for x in g])

    def command(self, mask):
        k = int(mask.sum())
        if self.task != "walk" or not k:
            return
        c = self.rng.uniform([-0.10, -0.08, -1.0], [0.20, 0.08, 1.0], (k, 3))
        kind = self.rng.random(k)
        c[kind < 0.45, 1:] = 0  # straight
        c[kind < 0.25] = 0  # stand still
        self.cmd[mask] = c

    def parts(self):
        s = self.state
        return s[:, 1:4], s[:, 4:8], s[:, 1 + self.qi], s[:, 26:32], s[:, 26 + self.vi]

    def obs(self):
        pos, quat, q, base, qd = self.parts()
        r, up = self.rng, up_vector(quat)
        moving = (np.linalg.norm(self.cmd, axis=1) > 0.01) & (self.task == "walk")
        clk = clock(self.phase, moving)
        def noise(shape, s):
            return r.normal(size=shape) * s
        actor = observe(
            base[:, 3:] + noise((self.n, 3), 0.1),
            up + noise((self.n, 3), 0.02),
            self.cmd, clk,
            q + self.bias + noise(q.shape, 0.01),
            qd + noise(qd.shape, 0.3),
            self.last,
        )
        clean = observe(base[:, 3:], up, self.cmd, clk, q, qd, self.last)
        t = self.touch()
        extra = np.concatenate(
            [base[:, :3] * 5, self.vel * [5, 5, 1], pos[:, 2:] * 10, t,
             self.tgt[:, [2, 3, 8, 9]], self.delay[:, None] * 0.2,
             self.steps[:, None] / self.horizon], -1)
        return actor.astype(np.float32), np.concatenate([clean, extra], -1).astype(np.float32)

    def touch(self):
        return np.stack(
            [self.sens[:, self.sensors[x + "_touch"]][:, 0] > 0.3 for x in ("left", "right")],
            -1,
        ).astype(float)

    def step(self, action):
        action = np.clip(action, -4, 4)
        reference = WALK
        if self.task == "getup":
            reference = self.script.reference(self.clip, self.at, self.first)
            self.at += 1
        old, self.tgt = self.tgt, target(self.task, reference, action, self.limits)
        ctrl = np.where(
            (np.arange(self.sub)[None] < self.delay[:, None])[..., None],
            old[:, None], self.tgt[:, None],
        )
        if self.task == "walk":
            push = self.rng.random(self.n) < DT / 4
            self.state[push, 26:28] += self.rng.uniform(-0.15, 0.15, (push.sum(), 2))
        st, se = self.pool.rollout(self.models, self.datas, self.state, ctrl)
        self.state, self.sens = st[:, -1].copy(), se[:, -1].copy()
        bad = ~np.isfinite(self.state).all(1) | (np.abs(self.state[:, 26:]) > 100).any(1)
        if bad.any():
            self.state[bad] = 0
            self.state[bad, 4] = 1
            self.sens[bad] = 0
        self.steps += 1
        rew, done = (self.walk if self.task == "walk" else self.getup)(action)
        rew[bad], done = -2, done | bad
        self.last2, self.last = self.last, action.copy()
        timeout = (self.steps >= self.horizon) & ~done
        if self.task == "getup":
            timeout |= (self.at >= self.script.ends[self.clip] + 75) & ~done
            self.over = done | timeout
            self.cmd = self.script.signal(self.clip, self.at)
        if self.task == "walk":
            self.phase = (self.phase + DT / PERIOD) % 1
            self.command((self.steps % 200 == 0) & ~done)
        return rew.astype(np.float32), done, timeout

    def effort(self, q, qd):
        return np.clip(4 * (self.tgt - q) - 0.022 * qd, -0.32, 0.32)

    def walk(self, a):
        pos, quat, q, base, qd = self.parts()
        up = up_vector(quat)
        h = yaw(quat)
        c, s = np.cos(h), np.sin(h)
        v = np.stack([c * base[:, 0] + s * base[:, 1], -s * base[:, 0] + c * base[:, 1],
                      base[:, 5]], -1)
        # Track the velocity averaged over about one gait cycle, not the sway.
        self.vel += 0.06 * (v - self.vel)
        e = self.vel - self.cmd
        moving = np.linalg.norm(self.cmd, axis=1) > 0.01
        on = self.touch()
        sw = np.sin(2 * np.pi * self.phase)
        swing = np.stack([sw > 0.15, sw < -0.15], -1) & moving[:, None]
        stance = np.stack([sw < 0.0, sw > 0.0], -1) | ~moving[:, None]
        height = np.stack([self.sens[:, self.sensors[x + "_framepos"]] for x in ("left", "right")], 1)
        fv = np.stack([self.sens[:, self.sensors[x + "_framelinvel"]] for x in ("left", "right")], 1)
        lift = height[:, :, 2] - 0.002
        want = 0.018 * np.abs(sw)[:, None] * swing
        gap = height[:, 0] - height[:, 1]
        lateral = -s * gap[:, 0] + c * gap[:, 1]
        dq = q - WALK
        # Limbs rubbing against each other would wear out the robot.
        rub = sum(self.sens[:, self.sensors[x]][:, 0] > 0
                  for x in ("left_arm_leg", "right_arm_leg", "leg_leg"))
        rew = (
            1.5 * np.exp(-(e[:, :2] ** 2).sum(1) / 0.004)
            + 0.8 * np.exp(-e[:, 2] ** 2 / 0.06)
            + 0.5 * (stance * on).sum(1) / np.maximum(stance.sum(1), 1)
            - 0.5 * (swing * on).sum(1)
            + 0.5 * np.exp(-((lift - want) ** 2).sum(1) / 0.008**2)
            + 0.5 * np.exp(-(up[:, :2] ** 2).sum(1) / 0.03)
            + 0.3 * np.exp(-((pos[:, 2] - STAND_Z) ** 2) / 0.01**2)
            + 0.3
            - 0.02 * (base[:, 3:5] ** 2).sum(1)
            - 3.0 * (on[:, :, None] * fv[:, :, :2] ** 2).sum((1, 2))
            - 10 * np.maximum(0.045 - lateral, 0) / 0.01 * 0.1
            - 1.0 * rub
            - 0.5 * (dq[:, [0, 1, 6, 7]] ** 2).sum(1)
            - 0.5 * (self.effort(q, qd) ** 2).sum(1)
            - self.smooth * 0.01 * ((a - self.last) ** 2).sum(1)
            - self.smooth * 0.004 * ((a - 2 * self.last + self.last2) ** 2).sum(1)
            - ~moving * (0.04 * (qd**2).sum(1).clip(0, 50) + 0.5 * (1 - on).sum(1))
            - ~moving * 20 * (v[:, :2] ** 2).sum(1)
        )
        done = (pos[:, 2] < 0.105) | (up[:, 2] < 0.7)
        return rew * 0.5 - 2.0 * done, done

    def getup(self, a):
        pos, quat, q, base, qd = self.parts()
        up = up_vector(quat)
        z = pos[:, 2]
        on = self.touch().min(1)
        rms = np.mean((q - DEFAULT) ** 2, 1)
        stand = (
            np.exp(-((z - STAND_Z) ** 2) / 0.02**2)
            * np.exp(-(1 - up[:, 2]) / 0.08)
            * np.exp(-rms / 0.16)
        )
        rew = (
            0.1 * (up[:, 2] + 1)
            + 0.5 * np.clip((z - 0.04) / 0.1, 0, 1)
            + 3.0 * self.guidance()
            + 1.5 * np.clip((z - 0.04) / 0.1, 0, 1) * np.clip(up[:, 2], 0, 1) * (0.5 + 0.5 * on)
            + 3.0 * stand
            + 1.0 * stand * np.exp(-(qd**2).sum(1) / 4)
            - self.smooth * 0.0005 * (qd**2).sum(1).clip(0, 300)
            - self.smooth * 0.005 * (np.maximum(np.abs(qd) - 5, 0) ** 2).sum(1).clip(0, 50)
            - self.smooth * 0.075 * (self.effort(q, qd) ** 2).sum(1)
            - self.smooth * 0.01 * ((a - self.last) ** 2).sum(1)
            - self.smooth * 0.004 * ((a - 2 * self.last + self.last2) ** 2).sum(1)
            - 0.02 * (a**2).sum(1)
        )
        self.score = stand
        # Give up soon after the script has ended without standing.
        late = self.at >= self.script.ends[self.clip] + 15
        return rew * 0.4, late & (stand < 0.1)
