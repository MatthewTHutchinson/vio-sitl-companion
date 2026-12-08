"""Prevent a silent frame/clock mismatch when choosing FC-IMU navigation."""

import unittest
from pathlib import Path

from vio_source import source_paths, validate_alignment_source


class SourceTests(unittest.TestCase):
    def test_fc_source_pairs_trajectory_with_fc_clock(self):
        trajectory, imu = source_paths("/run", "fc")
        self.assertEqual(trajectory, Path("/run/fc-live-vio.csv"))
        self.assertEqual(imu, Path("/run/fc-input/mav0/imu0/data.csv"))
        validate_alignment_source({"vio_source": "fc"}, "fc")

    def test_other_estimator_alignment_is_rejected(self):
        for alignment, source in [
            ({"vio_source": "direct"}, "fc"),
            ({"vio_source": "fc"}, "direct"),
            ({}, "fc"),
        ]:
            with self.assertRaisesRegex(ValueError, "different VIO source"):
                validate_alignment_source(alignment, source)
        validate_alignment_source({}, "direct")  # historical direct-only runs

    def test_unknown_source_never_falls_back(self):
        with self.assertRaises(ValueError):
            source_paths("/run", "typo")


if __name__ == "__main__":
    unittest.main()
