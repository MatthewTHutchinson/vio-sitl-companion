import unittest

import numpy as np

from simulation.export_truth import compose


class Frames(unittest.TestCase):
    def test_parent_rotation_rotates_child_translation(self):
        root = (np.array([1.0, 2, 3]), np.array([0, 0, np.sqrt(0.5), np.sqrt(0.5)]))
        child = (np.array([1.0, 0, 0]), np.array([0.0, 0, 0, 1]))
        position, q = compose(root, child)
        np.testing.assert_allclose(position, [1, 3, 3], atol=1e-12)
        _, imu = compose((position, q), (np.zeros(3), np.array([1.0, 0, 0, 0])))
        self.assertAlmostEqual(np.linalg.norm(imu), 1)


if __name__ == "__main__":
    unittest.main()
