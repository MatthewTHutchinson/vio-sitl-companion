import unittest

import numpy as np

from simulation.compare_baselines import fit_similarity


class SimilarityTest(unittest.TestCase):
    def test_known_monocular_scale_and_rigid_transform(self):
        points = np.array([[0.0, 0, 0], [1, 0, 0], [0, 2, 0], [1, 2, 1], [2, 1, -1]])
        rotation = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])
        truth = 3.5 * points @ rotation.T + np.array([2.0, 3, 4])
        scale, r, t = fit_similarity(points, truth)
        self.assertAlmostEqual(scale, 3.5)
        np.testing.assert_allclose(scale * points @ r.T + t, truth, atol=1e-10)

    def test_line_cannot_identify_full_rotation(self):
        p = np.array([[0.0, 0, 0], [1, 0, 0], [2, 0, 0]])
        with self.assertRaises(ValueError):
            fit_similarity(p, p)


if __name__ == "__main__":
    unittest.main()
