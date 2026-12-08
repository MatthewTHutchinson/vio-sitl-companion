import unittest

from transport_fault import TransportOutage


class OutageTest(unittest.TestCase):
    def test_half_open_window_and_recovery(self):
        outage = TransportOutage(10_000_000, 2.0)
        self.assertEqual(outage.phase(9_999_999), "pending")
        self.assertEqual(outage.phase(10_000_000), "active")
        self.assertEqual(outage.phase(11_999_999), "active")
        self.assertEqual(outage.phase(12_000_000), "complete")

    def test_invalid_or_unbounded_fault_is_rejected(self):
        for duration in [float("nan"), float("inf"), -1, 0, 11]:
            with self.assertRaises(ValueError):
                TransportOutage(10, duration)


if __name__ == "__main__":
    unittest.main()
