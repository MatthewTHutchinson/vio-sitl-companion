"""Guard against hiding metric scale error in a VIO benchmark."""

import unittest

import numpy as np

from evaluate_replay import rigid_fit


class AlignmentTest(unittest.TestCase):
    def test_known_rigid_transform(self):
        x = np.random.default_rng(42).normal(size=(100, 3))
        r = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        truth = x @ r.T + [3.0, -2.0, 1.0]
        actual, t = rigid_fit(x, truth)
        np.testing.assert_allclose(x @ actual.T + t, truth, atol=1e-12)
        # Doubling the estimator scale must remain an error after alignment.
        actual, t = rigid_fit(2 * x, truth)
        self.assertGreater(np.linalg.norm(2 * x @ actual.T + t - truth, axis=1).mean(), 1)

    def test_straight_line_cannot_determine_full_rotation(self):
        x = np.column_stack((np.arange(20), np.zeros((20, 2))))
        with self.assertRaises(ValueError):
            rigid_fit(x, x)
