import math
import unittest

from native_vio_adapter import convert_native


class NativeFrames(unittest.TestCase):
    def setUp(self):
        self.row = dict(
            initialized="1",
            visual_ready="1",
            t_imu="10",
            msckf_features="15",
            slam_features="5",
            position_variance_bound=".01",
            orientation_variance_bound=".01",
            velocity_variance_bound=".01",
            x="0",
            y="0",
            z="0",
            vx="0",
            vy="1",
            vz="0",
            q_GtoI_x="0",
            q_GtoI_y="0",
            q_GtoI_z=str(math.sqrt(0.5)),
            q_GtoI_w=str(math.sqrt(0.5)),
        )
        self.alignment = dict(
            q_ned_global_wxyz=[1, 0, 0, 0],
            p_ned_global_m=[0, 0, 0],
            q_body_imu_wxyz=[1, 0, 0, 0],
            p_body_imu_m=[0, 0, 0],
            clock_offset_us=0,
            reset_counter=0,
        )

    def test_native_jpl_is_not_conjugated_twice(self):
        e = convert_native(self.row, self.alignment, 10.1)
        self.assertAlmostEqual(e["v_body_m_s"][0], 1)
        self.assertAlmostEqual(e["v_body_m_s"][1], 0)

    def test_reject_stale_or_visual_dropout(self):
        with self.assertRaises(ValueError):
            convert_native(self.row, self.alignment, 11)
        self.row["msckf_features"] = "0"
        self.row["slam_features"] = "0"
        with self.assertRaises(ValueError):
            convert_native(self.row, self.alignment, 10.1)
