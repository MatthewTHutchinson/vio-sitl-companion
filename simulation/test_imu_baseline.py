import unittest

import numpy as np

from simulation.imu_baseline import gravity_alignment, integrate


class StrapdownTest(unittest.TestCase):
    def test_stationary_inverted_sensor_does_not_fall(self):
        t = np.linspace(0, 2, 2001)
        samples = np.zeros((len(t), 7))
        samples[:, 0] = t
        samples[:, 6] = -9.8
        states = integrate(samples, gravity_alignment(np.array([0.0, 0.0, -9.8])), np.zeros(3))
        np.testing.assert_allclose(states[:, 1:], 0, atol=1e-10)

    def test_constant_acceleration_has_analytic_position(self):
        t = np.linspace(0, 2, 2001)
        samples = np.zeros((len(t), 7))
        samples[:, 0] = t
        samples[:, 4] = 1
        samples[:, 6] = 9.8
        states = integrate(samples, np.eye(3), np.zeros(3))
        np.testing.assert_allclose(states[-1, 1:], [2, 0, 0, 2, 0, 0], atol=1e-10)

    def test_rotating_body_force_has_fixed_world_acceleration(self):
        t = np.linspace(0, 2, 2001)
        samples = np.zeros((len(t), 7))
        samples[:, 0] = t
        samples[:, 3] = 1
        samples[:, 4] = np.cos(t)
        samples[:, 5] = -np.sin(t)
        samples[:, 6] = 9.8
        states = integrate(samples, np.eye(3), np.zeros(3))
        np.testing.assert_allclose(states[-1, 1:], [2, 0, 0, 2, 0, 0], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
