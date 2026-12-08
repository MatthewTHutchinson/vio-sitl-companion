import unittest
from types import SimpleNamespace

from probe_imu import sample, summarize


class Message(SimpleNamespace):
    def get_type(self):
        return self.kind


class ProbeTest(unittest.TestCase):
    def test_unit_conversion_and_gap_detection(self):
        msg = Message(
            kind="RAW_IMU",
            time_usec=100000,
            xacc=1000,
            yacc=0,
            zacc=0,
            xgyro=1000,
            ygyro=0,
            zgyro=0,
        )
        a = sample(msg, 1_000_000_000, 0)
        self.assertAlmostEqual(a["ax_m_s2"], 9.80665)
        self.assertEqual(a["gx_rad_s"], 1)
        b = dict(a, message_time_us=100000, receive_monotonic_ns=1_010_000_000)
        c = dict(a, message_time_us=120000, receive_monotonic_ns=1_020_000_000)
        info = summarize([a, b, c])["RAW_IMU"]
        self.assertEqual(info["source_repeated_or_reversed"], 1)
        self.assertEqual(info["source_max_gap_ms"], 20)


if __name__ == "__main__":
    unittest.main()
