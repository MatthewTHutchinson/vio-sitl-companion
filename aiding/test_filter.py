import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from aiding.filter import AidedFilter, quaternion, skew


class FilterTests(unittest.TestCase):
    def test_stationary_gravity(self):
        f = AidedFilter([0, 0, -2], [0] * 3, [1, 0, 0, 0])
        for _ in range(100):
            f.predict([0] * 3, [0, 0, -9.8], 0.01)
        np.testing.assert_allclose(f.p, [0, 0, -2])
        np.testing.assert_allclose(f.v, 0)

    def test_known_yaw(self):
        f = AidedFilter([0] * 3, [0] * 3, [1, 0, 0, 0])
        for _ in range(100):
            f.predict([0, 0, 0.5], [0, 0, -9.8], 0.01)
        self.assertAlmostEqual(Rotation.from_matrix(f.R).as_euler("xyz")[2], 0.5)

    def test_baro_sign(self):
        f = AidedFilter([0, 0, -2], [0] * 3, [1, 0, 0, 0])
        f.update_baro(2.2, 0)
        self.assertLess(f.p[2], -2)

    def test_mag_jacobian(self):
        R = Rotation.from_euler("xyz", [0.2, -0.1, 0.5]).as_matrix()
        m = np.array([0.4, 0.1, 0.8])
        m /= np.linalg.norm(m)
        h = R.T @ m
        eps = 1e-7
        J = np.column_stack(
            [
                ((R @ Rotation.from_rotvec(np.eye(3)[i] * eps).as_matrix()).T @ m - h) / eps
                for i in range(3)
            ]
        )
        np.testing.assert_allclose(J, skew(h), atol=1e-7)

    def test_mag_corrects_yaw(self):
        f = AidedFilter([0] * 3, [0] * 3, quaternion(Rotation.from_euler("z", 0.1).as_matrix()))
        f.update_mag([0.4, 0, 0.8], [0.4, 0, 0.8])
        self.assertLess(abs(Rotation.from_matrix(f.R).as_euler("xyz")[2]), 0.1)

    def test_outliers_rejected(self):
        f = AidedFilter([0] * 3, [0] * 3, [1, 0, 0, 0])
        before = f.p.copy()
        self.assertFalse(f.update_baro(100, 0))
        self.assertFalse(f.update_mag([100, 0, 0], [1, 0, 0]))
        np.testing.assert_equal(f.p, before)

    def test_covariance_after_updates(self):
        f = AidedFilter([0] * 3, [0] * 3, [1, 0, 0, 0])
        for _ in range(30):
            f.predict([0] * 3, [0, 0, -9.8], 0.01)
            f.update_baro(0, 0)
            f.update_mag([0.4, 0, 0.8], [0.4, 0, 0.8])
        self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(), -1e-12)

    def test_gap_rejected(self):
        with self.assertRaises(ValueError):
            AidedFilter([0] * 3, [0] * 3, [1, 0, 0, 0]).predict([0] * 3, [0] * 3, 0.3)
