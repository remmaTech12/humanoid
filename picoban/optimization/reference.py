"""CPU reference with strict foot contact and optional retry."""

import math

import mujoco as mj
import numpy as np

from model import build, set_case


def phase(
    m,
    d,
    i,
    seed,
    u,
    g,
    ref,
):
    t0 = [440, 550][i]
    cut = [700, 760][i]
    noise = np.random.default_rng(seed).normal(size=(len(u), 2)) * np.radians([0.5, 3])
    hist = []
    ok = True
    corr = np.zeros(18)
    limit = np.deg2rad(12)
    lo, hi = m.jnt_range[1:].T
    for t in range(len(u)):
        w, x, y, z = d.qpos[3:7]
        ang = math.atan2(2 * (w * y - x * z), 1 - 2 * (x * x + y * y))
        rate = d.qvel[4]
        if t0 <= t < cut:
            hist.append((ang, rate))
            if t >= t0 + 3 and t % 2 == 0:
                e = hist[-4] - ref[t - 3] + noise[t]
                z = g[int(t >= [545, 650][i])] @ (e * np.array([1, 0.045]))
                z = np.clip(z, -limit, limit) * min(1, (cut - t) / 32)
                corr[:9] += 0.4 * (z - corr[:9])
                corr[9:] = corr[:9]
            d.ctrl[:] = np.clip(u[t] + corr, lo, hi)
        else:
            d.ctrl[:] = u[t]
        mj.mj_step(m, d)

        if t == len(u) - 4:
            w, x, y, z = d.qpos[3:7]
            pitch = (
                math.degrees(math.atan2(2 * (w * y - x * z), 1 - 2 * (x * x + y * y)))
                + noise[t, 0] * 180 / math.pi
            )
        if t >= len(u) - 250:
            mj.mj_forward(m, d)
            if (
                d.qpos[2] <= 0.135
                or d.qpos[4] ** 2 + d.qpos[5] ** 2 >= 0.004865965629214842
                or {int(g[1]) for g in d.contact.geom if g[0] == 0} != {13, 22}
            ):
                ok = False
    return int(ok), pitch


def trial(m, p, case, retry):
    set_case(m, case)
    seed = case[2]

    def play(d, i, s):
        return phase(m, d, i, s, *[p[k + str(i)] for k in "ugr"])

    d = mj.MjData(m)
    d.qpos[:] = p["ini"][0]
    back, angle = play(d, 0, seed)
    final = back
    if retry and not back and abs(angle) > 55:
        if angle < 0:
            for cmd in p["roll"]:
                d.ctrl[:] = cmd
                mj.mj_step(m, d)
        final, _ = play(d, 1, seed + 1)
    d = mj.MjData(m)
    d.qpos[:] = p["ini"][1]
    front, _ = play(d, 1, seed)
    return back, front, final


def evaluate(job):
    x, conditions, retry = job
    m, p = build(x)
    assert {m.geom(i).bodyid[0] for i in (13, 22)} == {
        m.body("ar1").id,
        m.body("ar-1").id,
    }
    return [trial(m, p, c, retry) for c in conditions]
