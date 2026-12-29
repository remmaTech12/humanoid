import unittest

import numpy as np

from model import BASE, HIGH, LOW, NOM, build, cases
from reference import evaluate
from search import score


class RecoveryTests(unittest.TestCase):
    def test_seed(self):
        m, p = build(NOM)
        self.assertAlmostEqual(m.body_mass.sum(), 0.674)
        self.assertEqual(m.nu, 18)
        for k in BASE:
            np.testing.assert_array_equal(BASE[k], p[k])

    def test_extremes(self):
        for x in (LOW, HIGH):
            m, p = build(x)
            self.assertAlmostEqual(m.body("sp1").pos[0], x[0] / 1000)
            self.assertAlmostEqual(m.body("yaw-1").pos[0], x[5] / 1000)
            self.assertAlmostEqual(m.geom(1).pos[2], x[3] / 1000)
            self.assertAlmostEqual(m.geom(13).pos[0], 0.0022 + x[6] / 1000)
            self.assertAlmostEqual(m.geom(4).size[0], x[4] / 2000)
            for i in (0, 1):
                u = p[f"u{i}"]
                np.testing.assert_array_equal(u[-250:], BASE[f"u{i}"][-250:])
                np.testing.assert_array_equal(u[:, :9], u[:, 9:])
                self.assertTrue(
                    (u >= m.jnt_range[1:, 0]).all() and (u <= m.jnt_range[1:, 1]).all()
                )

    def test_cpu(self):
        self.assertEqual(cases(1, 4), cases(1, 4))
        grid = np.random.default_rng(1802632).uniform(
            [0.75, 4.56], [0.95, 5.04], (2, 2)
        )
        rows = evaluate((NOM, [(*c, 974200 + j) for j, c in enumerate(grid)], True))
        self.assertEqual(rows, [(0, 1, 1), (1, 1, 1)])

    def test_ranking(self):
        a, b = score(np.array([[0.8, 0.98], [0.9, 0.6]]))
        self.assertGreater(a, b)
