import unittest
from types import SimpleNamespace

from analyze_bin import summarize


class Message(SimpleNamespace):
    def get_type(self):
        return self.kind


class AnalyzeTest(unittest.TestCase):
    def test_simulator_ahrs_is_not_navigation_proof(self):
        report = summarize(
            [
                Message(kind="PARM", TimeUS=1, Name="AHRS_EKF_TYPE", Value=10),
                Message(kind="PARM", TimeUS=2, Name="AHRS_EKF_TYPE", Value=3),
            ]
        )
        self.assertIn("cannot prove", report["controller_estimator_warning"])
        self.assertEqual(len(report["parameter_history"]), 2)

    def test_source_set_and_frontend_are_separate_evidence(self):
        report = summarize(
            [
                Message(kind="PARM", Name="EK3_SRC2_POSXY", Value=6),
                Message(kind="XKFS", TimeUS=1, C=0, SS=0),
                Message(kind="VISP", TimeUS=2, Ign=0),
                Message(kind="XKFS", TimeUS=3, C=0, SS=1),
                Message(kind="VISV", TimeUS=4, Ign=1),
                Message(kind="XKF3", TimeUS=5, C=0),
            ]
        )
        self.assertEqual(report["source_sets_by_core_zero_based"]["0"], [0, 1])
        self.assertEqual(report["vision_frontend"]["VISP"]["accepted"], 1)
        self.assertEqual(report["vision_frontend"]["VISV"]["ignored"], 1)
        self.assertEqual(report["ekf"]["0"]["innovation_rows_during_source_set_2"], 1)


if __name__ == "__main__":
    unittest.main()
