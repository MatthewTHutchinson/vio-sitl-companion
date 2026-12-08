"""Protect the viewer's evaluation semantics at truth coverage boundaries."""

import unittest

import numpy as np

from viewer.export_replay import interpolate_truth


class TruthCoverage(unittest.TestCase):
    def test_interpolates_position_in_meters_without_scale_fit(self):
        truth = np.array([[1.0, 0.0, 0.0, 2.0], [1.01, 2.0, 4.0, 2.0]])
        np.testing.assert_allclose(interpolate_truth(truth, 1.005), [1.0, 2.0, 2.0])

    def test_no_extrapolation_or_bridging_long_truth_gaps(self):
        truth = np.array([[1.0, 0.0, 0.0, 0.0], [1.1, 1.0, 1.0, 1.0]])
        self.assertIsNone(interpolate_truth(truth, 0.9))
        self.assertIsNone(interpolate_truth(truth, 1.2))
        self.assertIsNone(interpolate_truth(truth, 1.05))


if __name__ == "__main__":
    unittest.main()
