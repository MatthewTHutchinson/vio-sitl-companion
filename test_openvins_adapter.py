import math
import unittest

from odometry import encode_vio
from openvins_adapter import convert_odomimu


def covariance():
    c = [0.0] * 36
    for i in range(6):
        c[6 * i + i] = 0.04
    return c


class AdapterTest(unittest.TestCase):
    def test_world_velocity_becomes_body_velocity(self):
        # 90 degrees about Down: OpenVINS +X becomes NED +East.
        q = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
        odom = dict(
            frame_id="global",
            child_frame_id="imu",
            stamp_us=1000,
            position_global_m=[1, 0, 0],
            orientation_xyzw=[0, 0, 0, 1],
            linear_velocity_global_m_s=[2, 0, 0],
            pose_covariance_row_major=covariance(),
            twist_covariance_row_major=covariance(),
        )
        alignment = dict(
            q_ned_global_wxyz=q,
            p_ned_global_m=[10, 20, -2],
            q_body_imu_wxyz=[1, 0, 0, 0],
            p_body_imu_m=[0, 0, 0],
            clock_offset_us=50,
            reset_counter=0,
        )
        result = convert_odomimu(odom, alignment, quality=80)
        self.assertAlmostEqual(result["p_ned_m"][1], 21)
        self.assertAlmostEqual(result["v_body_m_s"][0], 2)
        self.assertAlmostEqual(result["v_body_m_s"][1], 0)
        self.assertEqual(result["time_us"], 1050)
        from pymavlink import mavutil

        msg = encode_vio(mavutil.mavlink.MAVLink(None), result)
        self.assertAlmostEqual(msg.vx, 2)
        self.assertAlmostEqual(msg.y, 21)

    def test_rejects_unknown_lever_arm(self):
        with self.assertRaises(ValueError):
            convert_odomimu(
                {"frame_id": "global", "child_frame_id": "imu"}, {"p_body_imu_m": [0.1, 0, 0]}, 80
            )


if __name__ == "__main__":
    unittest.main()
