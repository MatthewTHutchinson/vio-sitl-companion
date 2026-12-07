"""Check the pinned MAVLink dialect can decode the probe's IMU message."""

import os
import unittest

from probe_imu import sample


class ProtocolTest(unittest.TestCase):
    def test_raw_imu_bytes_roundtrip(self):
        os.environ["MAVLINK20"] = "1"
        from pymavlink import mavutil

        writer = mavutil.mavlink.MAVLink(None)
        packet = writer.raw_imu_encode(10_000, 1000, 0, 0, 1000, 0, 0, 0, 0, 0).pack(writer)
        reader = mavutil.mavlink.MAVLink(None)
        decoded = None
        for byte in packet:
            decoded = reader.parse_char(bytes([byte])) or decoded
        self.assertIsNotNone(decoded)
        row = sample(decoded, 100_000, 200_000)
        self.assertEqual(row["message_time_us"], 10_000)
        self.assertAlmostEqual(row["ax_m_s2"], 9.80665)


if __name__ == "__main__":
    unittest.main()
