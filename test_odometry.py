import os
import unittest

from odometry import encode_vio


def covariance():
    c = [0.0] * 21
    for i in (0, 6, 11, 15, 18, 20):
        c[i] = 0.1
    return c


def estimate():
    return dict(
        source="vio",
        frame="local_ned",
        child_frame="body_frd",
        time_us=1234567,
        p_ned_m=[1, 2, -3],
        q_ned_body_wxyz=[1, 0, 0, 0],
        v_body_m_s=[0.1, 0, 0],
        omega_body_rad_s=[0, 0, 0],
        pose_covariance_upper_triangular=covariance(),
        velocity_covariance_upper_triangular=covariance(),
        reset_counter=0,
        quality=80,
    )


class OdometryTest(unittest.TestCase):
    def test_encoded_frames_and_units(self):
        os.environ["MAVLINK20"] = "1"
        from pymavlink import mavutil

        mav = mavutil.mavlink.MAVLink(None)
        msg = encode_vio(mav, estimate())
        parsed = mavutil.mavlink.MAVLink(None)
        result = None
        for b in msg.pack(mav):
            result = parsed.parse_char(bytes([b])) or result
        self.assertEqual(result.frame_id, mavutil.mavlink.MAV_FRAME_LOCAL_FRD)
        self.assertEqual(result.child_frame_id, mavutil.mavlink.MAV_FRAME_BODY_FRD)
        self.assertEqual(result.time_usec, 1234567)
        self.assertEqual(result.z, -3)
        self.assertEqual(result.quality, 80)

    def test_rejects_truth_and_unusable_covariance(self):
        os.environ["MAVLINK20"] = "1"
        from pymavlink import mavutil

        mav = mavutil.mavlink.MAVLink(None)
        truth = estimate() | {"source": "truth"}
        with self.assertRaises(ValueError):
            encode_vio(mav, truth)
        bad = estimate()
        bad["pose_covariance_upper_triangular"][0] = 0
        with self.assertRaises(ValueError):
            encode_vio(mav, bad)


if __name__ == "__main__":
    unittest.main()
