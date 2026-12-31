import unittest

import mujoco as mj
import numpy as np
from gymnasium.utils.env_checker import check_env

from env import PicobanEnv
from model import model
from run import initial, simulate


class TestPicoban(unittest.TestCase):
    def setUp(self):
        self.m = model(visual=False)

    def test_cad_and_ids(self):
        m = model()
        self.assertEqual((m.nq, m.nv, m.nu, m.nsensordata), (25, 24, 18, 6))
        self.assertGreater(m.nmesh, 0)
        np.testing.assert_allclose(m.body_mass, self.m.body_mass)
        names = [
            "hip_yaw",
            "hip_roll",
            "hip_pitch",
            "knee",
            "ankle_pitch",
            "ankle_roll",
        ]
        arms = ["shoulder_pitch", "shoulder_roll", "elbow"]
        expected = [s + "_" + n for s in ("left", "right") for n in names]
        expected += [s + "_" + n for s in ("right", "left") for n in arms]
        for i, name in enumerate(expected):
            self.assertEqual(m.actuator(i).name, f"id{i + 1}")
            self.assertEqual(m.actuator(i).trnid[0], m.joint(name).id)
        d = initial(m, "stand")
        self.assertAlmostEqual(
            d.geom("trunk").xpos[0]
            + m.geom("trunk").size[0]
            - d.geom("guard0").xpos[0]
            + m.geom("guard0").size[0],
            0.0838,
        )
        np.testing.assert_allclose(d.sensor("gyro").data, 0)
        self.assertTrue(simulate(m, "stand")["success"])

    def test_walk(self):
        self.assertTrue(simulate(self.m, "walk")["success"])

    def test_get_up(self):
        for action in ("front", "back"):
            with self.subTest(action):
                self.assertTrue(simulate(self.m, action)["success"])

    def test_fallen(self):
        for action in ("front", "back"):
            d = initial(self.m, action)
            self.assertTrue(np.allclose(d.qpos[1], 0))
            mj.mj_step(self.m, d, nstep=300)
            if action == "back":
                self.assertTrue(
                    any(
                        self.m.geom(g).name.startswith("guard")
                        for g in d.contact.geom.flat
                    )
                )
            self.assertTrue(np.isfinite(simulate(self.m, action)["height_mm"]))

    def test_gym(self):
        check_env(PicobanEnv(), skip_render_check=True)


if __name__ == "__main__":
    unittest.main()
