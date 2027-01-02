import unittest

import numpy as np

from play import Robot, fall, rise, walk
from robot import DEFAULT, MIRROR, OBS, OBS_MIRROR, OBS_SIGN, SIGN, build
from model import model  # simulation/model.py, found through robot.py


class TestRL(unittest.TestCase):
    def test_same_physics(self):
        a, b = model(visual=False), build()
        for key in ("body_mass", "jnt_range", "geom_size", "actuator_gainprm"):
            np.testing.assert_array_equal(getattr(a, key), getattr(b, key))

    def test_mirror(self):
        m = build()
        lo, hi = m.actuator_ctrlrange.T
        np.testing.assert_allclose(DEFAULT[MIRROR] * SIGN, DEFAULT)
        np.testing.assert_allclose(np.where(SIGN > 0, lo[MIRROR], -hi[MIRROR]), lo)
        x = np.random.default_rng(0).normal(size=OBS)
        np.testing.assert_allclose((x[OBS_MIRROR] * OBS_SIGN)[OBS_MIRROR] * OBS_SIGN, x)
        for p in Robot(m).policies.values():
            np.testing.assert_allclose(p(x[OBS_MIRROR] * OBS_SIGN), p(x)[MIRROR] * SIGN, atol=1e-9)

    def test_walk(self):
        r = Robot(build())
        x = walk(r, (0.12, 0, 0))
        self.assertTrue(x["success"])
        self.assertGreater(x["forward_mm"], 600)

    def test_hands_clear_of_legs(self):
        r = Robot(build())
        for _ in range(200):
            r.act("walk", (0.12, 0, 0))
            for name in ("left_arm_leg", "right_arm_leg", "leg_leg"):
                self.assertEqual(r.d.sensor(name).data[0], 0)

    def test_get_up(self):
        r, rng = Robot(build()), np.random.default_rng(0)
        for pose in ("front", "back", "random"):
            with self.subTest(pose):
                fall(r, pose, rng)
                self.assertTrue(rise(r)["success"])


if __name__ == "__main__":
    unittest.main()
