import unittest

import numpy as np

from simulation.compare_fc_imu import fit_offset


class Timing(unittest.TestCase):
    def test_known_sample_offset(self):
        t = np.arange(0, 10, 0.001)
        g = np.column_stack([np.sin(t * 3), np.cos(t * 5), np.sin(t * 7)])
        ft = np.arange(0.5, 9.5, 0.01)
        fg = np.column_stack([np.interp(ft + 0.037, t, g[:, i]) for i in range(3)])
        r = fit_offset(ft, fg, t, g)
        self.assertAlmostEqual(r["effective_offset_s"], 0.037, places=5)
        self.assertLess(r["held_out_gyro_rmse_radps"], 1e-10)

    def test_stationary_cannot_identify_delay(self):
        t = np.arange(0, 10, 0.01)
        g = np.zeros((len(t), 3))
        with self.assertRaises(ValueError):
            fit_offset(t, g, t, g)


if __name__ == "__main__":
    unittest.main()
