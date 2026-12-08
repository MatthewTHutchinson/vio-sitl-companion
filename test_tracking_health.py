import unittest

from tracking_health import TrackingHealth


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.row = dict(
            initialized="1",
            visual_ready="1",
            t_imu="10",
            msckf_features="20",
            slam_features="0",
            position_variance_bound=".01",
            orientation_variance_bound=".01",
            velocity_variance_bound=".01",
            x="0",
            y="0",
            z="0",
            vx="0",
            vy="0",
            vz="0",
            q_GtoI_x="0",
            q_GtoI_y="0",
            q_GtoI_z="0",
            q_GtoI_w="1",
        )
        self.alignment = dict(
            q_ned_global_wxyz=[1, 0, 0, 0],
            p_ned_global_m=[0, 0, 0],
            q_body_imu_wxyz=[1, 0, 0, 0],
            p_body_imu_m=[0, 0, 0],
            clock_offset_us=0,
            reset_counter=0,
        )
        self.gate = TrackingHealth()
        self.gate.convert(self.row, self.alignment, 10)

    def test_returning_features_cannot_clear_sustained_loss(self):
        self.row.update(t_imu="10.5", msckf_features="0")
        with self.assertRaises(ValueError):
            self.gate.convert(self.row, self.alignment, 10.5)
        self.row.update(t_imu="11", msckf_features="20")
        with self.assertRaisesRegex(ValueError, "new session"):
            self.gate.convert(self.row, self.alignment, 11)
        self.row["t_imu"] = "12"
        with self.assertRaises(ValueError):
            self.gate.convert(self.row, self.alignment, 12)

    def test_brief_dropout_recovers(self):
        self.row.update(t_imu="10.4", msckf_features="0")
        with self.assertRaises(ValueError):
            self.gate.convert(self.row, self.alignment, 10.4)
        self.row.update(t_imu="10.8", msckf_features="20")
        self.gate.convert(self.row, self.alignment, 10.8)
        self.assertEqual(self.gate.state, "tracking")

    def test_old_rows_do_not_refresh_health(self):
        self.gate.convert(self.row, self.alignment, 10.1)
        with self.assertRaises(ValueError):
            self.gate.convert(self.row, self.alignment, 10.5)
        with self.assertRaisesRegex(ValueError, "new session"):
            self.gate.convert(self.row, self.alignment, 11)

    def test_clock_reversal_latches_loss(self):
        with self.assertRaisesRegex(ValueError, "clock reversed"):
            self.gate.convert(self.row, self.alignment, 9)

    def test_frozen_sensor_clock_uses_wall_time_and_stays_lost(self):
        self.gate.observe_input(100, 10)
        self.gate.observe_input(101.9, 10)
        self.assertEqual(self.gate.state, "tracking")
        self.gate.observe_input(102, None)
        self.assertEqual(self.gate.state, "lost")
        self.gate.observe_input(102.1, 10.1)
        self.row["t_imu"] = "10.1"
        with self.assertRaisesRegex(ValueError, "input stopped"):
            self.gate.convert(self.row, self.alignment, 10.1)

    def test_advancing_input_does_not_trip_wall_watchdog(self):
        for i in range(20):
            self.gate.observe_input(100 + i, 10 + i * 0.1)
        self.assertEqual(self.gate.state, "tracking")
