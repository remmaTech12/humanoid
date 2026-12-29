"""Gymnasium standing task, actions and observations ordered by servo ID."""

import gymnasium as gym
import mujoco as mj
import numpy as np

from model import model


class PicobanEnv(gym.Env):
    def __init__(self, horizon=500):
        self.m = model(visual=False)
        self.d = mj.MjData(self.m)
        self.horizon = horizon
        joints = self.m.actuator_trnid[:, 0]
        self.q = self.m.jnt_qposadr[joints]
        self.v = self.m.jnt_dofadr[joints]
        self.action_space = gym.spaces.Box(-1.0, 1.0, (18,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf, (45,), dtype=np.float32
        )

    def observation(self):
        d = self.d
        return np.concatenate(
            (
                d.qpos[self.q],
                d.qvel[self.v],
                d.xmat[1, 6:9],
                d.sensor("gyro").data,
                d.sensor("accel").data,
            )
        ).astype(np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        mj.mj_resetData(self.m, self.d)
        self.d.qvel[:2] = self.np_random.uniform(-0.02, 0.02, 2)
        mj.mj_forward(self.m, self.d)
        self.steps = 0
        return self.observation(), {}

    def step(self, action):
        if not self.action_space.contains(action):
            raise ValueError("Expected 18 normalized float32 targets")
        lo, hi = self.m.actuator_ctrlrange.T
        self.d.ctrl[:] = np.where(action < 0, -lo, hi) * action
        mj.mj_step(self.m, self.d, nstep=10)
        mj.mj_forward(self.m, self.d)
        self.steps += 1
        up = self.d.xmat[1, 8]
        fallen = self.d.qpos[2] < 0.1 or up < 0.65
        reward = up - 0.05 * np.mean(action**2) - float(fallen)
        return (
            self.observation(),
            float(reward),
            bool(fallen),
            self.steps >= self.horizon,
            {},
        )
