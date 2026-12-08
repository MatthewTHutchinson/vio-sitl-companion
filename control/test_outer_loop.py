import math
import unittest

import numpy as np

from control.outer_loop import G, OuterLoop, square_reference


def body_z(q):
    w, x, y, z = q
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


class ControlTests(unittest.TestCase):
    def test_hover_and_heading(self):
        for yaw in [0, 1, math.pi, -2]:
            out = OuterLoop().update([0] * 3, [0] * 3, [0] * 3, [0] * 3, [0] * 3, yaw, 0.05)
            np.testing.assert_allclose(body_z(out["q"]), [0, 0, 1], atol=1e-12)
            self.assertAlmostEqual(out["thrust"], 0.39)
            w, x, y, z = out["q"]
            actual = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            self.assertAlmostEqual(math.cos(actual - yaw), 1.0)

    def test_force_direction_and_units(self):
        out = OuterLoop().update([0] * 3, [0] * 3, [0.1, -0.1, -0.1], [0] * 3, [0] * 3, 0, 0.05)
        reconstructed = np.array([0, 0, G]) - out["thrust"] / 0.39 * G * body_z(out["q"])
        np.testing.assert_allclose(reconstructed, out["acceleration"], atol=1e-10)
        self.assertGreater(reconstructed[0], 0)
        self.assertLess(reconstructed[1], 0)
        self.assertLess(reconstructed[2], 0)  # negative z acceleration climbs

    def test_limits_and_antiwindup(self):
        c = OuterLoop()
        for _ in range(100):
            out = c.update([0] * 3, [0] * 3, [100, 100, -100], [0] * 3, [0] * 3, 0, 0.05)
        self.assertTrue(out["saturated"])
        self.assertEqual(c.z_integral, 0)
        self.assertLessEqual(math.acos(body_z(out["q"])[2]), math.radians(20) + 1e-9)

    def test_reference_endpoints(self):
        for t, p in [(0, [0, 0, 0]), (6, [1.5, 0, 0]), (12, [1.5, 1.5, 0]), (24, [0, 0, 0])]:
            a, b, c = square_reference(t, [0, 0, 0])
            np.testing.assert_allclose(a, p)
            np.testing.assert_allclose(b, 0)
            np.testing.assert_allclose(c, 0)

    def test_reference_derivatives(self):
        # Independent finite differences catch wrong powers of leg duration.
        h = 1e-4
        for t in [1.2, 8.4, 14.7, 20.3]:
            p, v, a = square_reference(t, [0, 0, -2])
            pm, vm, _ = square_reference(t - h, [0, 0, -2])
            pp, vp, _ = square_reference(t + h, [0, 0, -2])
            np.testing.assert_allclose((pp - pm) / (2 * h), v, atol=1e-8)
            np.testing.assert_allclose((vp - vm) / (2 * h), a, atol=1e-8)
