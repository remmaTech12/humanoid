"""MuJoCo Warp screening. Exact contact checks run separately on CPU."""

import mujoco_warp as mw
import numpy as np
import warp as wp

from model import BASE, NOM, build, noise, set_case

FIELDS = """body_pos body_ipos body_iquat body_mass body_subtreemass body_inertia
body_invweight0 dof_invweight0 dof_length geom_size geom_aabb geom_rbound
geom_pos actuator_acc0 geom_friction actuator_gainprm actuator_biasprm""".split()


@wp.kernel
def feedback(
    q: wp.array2d[float],
    v: wp.array2d[float],
    ctrl: wp.array2d[float],
    cmd: wp.array3d[float],
    gain: wp.array3d[float],
    err: wp.array3d[float],
    limits: wp.array2d[float],
    history: wp.array3d[float],
    corr: wp.array2d[float],
    clock: wp.array[int],
    count: int,
    pose: int,
):
    w = wp.tid()
    t = clock[w]
    k = w // count
    r = w % count
    start = 440 + 110 * pose
    cut = 700 + 60 * pose
    if t >= start and t < cut:
        x = q[w, 4]
        y = q[w, 5]
        history[w, t % 4, 0] = wp.atan2(
            2.0 * (q[w, 3] * y - x * q[w, 6]), 1.0 - 2.0 * (x * x + y * y)
        )
        history[w, t % 4, 1] = v[w, 4]
    for j in range(9):
        adj = float(0.0)
        if t >= start and t < cut:
            if t >= start + 3 and t % 2 == 0:
                a = history[w, (t - 3) % 4, 0] + err[r, t, 0]
                b = history[w, (t - 3) % 4, 1] + err[r, t, 1]
                z = j
                if t >= 545 + 105 * pose:
                    z = j + 9
                delta = gain[k, z, 0] * a + gain[k, z, 1] * 0.045 * b
                target = wp.clamp(delta, -0.20943951, 0.20943951) * wp.min(
                    1.0, float(cut - t) / 32.0
                )
                corr[w, j] += 0.4 * (target - corr[w, j])
            adj = corr[w, j]
        ctrl[w, j] = wp.clamp(cmd[k, t, j] + adj, limits[j, 0], limits[j, 1])
        ctrl[w, j + 9] = wp.clamp(
            cmd[k, t, j + 9] + adj, limits[j + 9, 0], limits[j + 9, 1]
        )
    clock[w] = t + 1


@wp.kernel
def measure(q: wp.array2d[float], clock: wp.array[int], n: int, score: wp.array[float]):
    i = wp.tid()
    if clock[i] > n - 250:
        tilt = q[i, 4] * q[i, 4] + q[i, 5] * q[i, 5]
        h = q[i, 2]
        if h > 0.135 and tilt < 0.0048659656:
            score[i] += 0.9
        score[i] += 0.1 * wp.clamp(h / 0.144, 0.0, 1.0) * (1.0 - tilt)


class Batch:
    def __init__(self, device, pop, count):
        if device == "cuda" and not wp.is_cuda_available():
            raise RuntimeError(
                "NVIDIA CUDA unavailable. Check nvidia-smi or use --device cpu."
            )
        wp.set_device(device)
        self.cuda = wp.get_device().is_cuda
        self.count = count
        self.n = pop * count
        m, _ = build(NOM)
        m.opt.iterations = (
            40  # Warp screening only. CPU confirmation uses XML defaults.
        )
        self.m = mw.put_model(m, batch_sizes={f: self.n for f in FIELDS})
        self.d = mw.make_data(m, nworld=self.n, nconmax=96, njmax=256)
        self.limits = wp.array(m.jnt_range[1:].astype("f"), dtype=float)

    def run(self, xs, conditions):
        models = []
        plans = []
        for x in xs:
            m, p = build(x)
            plans.append(p)
            models.append(m)
        assert len(models) * len(conditions) == self.n and len(conditions) == self.count
        for key in FIELDS:
            dst = getattr(self.m, key)
            vals = []
            for m in models:
                for case in conditions:
                    set_case(m, case)
                    vals.append(getattr(m, key).copy())
            dst.assign(
                np.asarray(vals, dtype="f").reshape(
                    (self.n, -1, 2, 3)
                    if key == "geom_aabb"
                    else (self.n, *vals[0].shape)
                )
            )
        return np.column_stack([self.phase(plans, conditions, i) for i in range(2)])

    def phase(self, plans, conditions, i):
        d = self.d

        def array(a):
            return wp.array(np.asarray(a, dtype="f"), dtype=float)

        cmd = array([p[f"u{i}"] for p in plans])
        n = cmd.shape[1]
        gain = array([p[f"g{i}"].reshape(18, 2) for p in plans])
        err = array(
            [noise(c[2], n) - np.roll(BASE[f"r{i}"][:n], 3, axis=0) for c in conditions]
        )
        hist = wp.zeros((self.n, 4, 2), dtype=float)
        corr = wp.zeros((self.n, 9), dtype=float)
        clock = wp.zeros(self.n, dtype=int)
        score = wp.zeros(self.n, dtype=float)

        def reset():
            mw.reset_data(self.m, d)
            d.qpos.assign(np.tile(BASE["ini"][i], (self.n, 1)).astype("f"))
            clock.zero_()
            corr.zero_()
            score.zero_()

        def step():
            wp.launch(
                feedback,
                self.n,
                inputs=[
                    d.qpos,
                    d.qvel,
                    d.ctrl,
                    cmd,
                    gain,
                    err,
                    self.limits,
                    hist,
                    corr,
                    clock,
                    self.count,
                    i,
                ],
            )
            mw.step(self.m, d)
            wp.launch(measure, self.n, inputs=[d.qpos, clock, n, score])

        reset()
        if self.cuda:
            step()
            wp.synchronize()
            with wp.ScopedCapture() as cap:
                step()
            reset()
            for _ in range(n):
                wp.capture_launch(cap.graph)
        else:
            for _ in range(n):
                step()
        values = score.numpy().reshape(-1, self.count) / 250
        if not np.isfinite(values).all() or not np.isfinite(d.qpos.numpy()).all():
            raise RuntimeError("Non-finite Warp rollout")
        return values.mean(axis=1)
