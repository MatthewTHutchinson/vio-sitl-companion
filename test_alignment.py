import math
import unittest

import numpy as np

from align_vio_fc import fit
from openvins_adapter import _quat_mul, _rotate


class Alignment(unittest.TestCase):
    def test_known_transform_and_time_offset(self):
        t = np.arange(0, 12, 0.02)
        p = np.column_stack([np.sin(t), np.cos(t * 0.7), np.sin(t * 0.4)])
        q = np.column_stack([np.cos(t * 0.2), np.zeros(len(t)), np.zeros(len(t)), np.sin(t * 0.2)])
        rotation = [math.cos(0.3), 0, 0, math.sin(0.3)]
        translation = [2, -1, 3]
        fp = np.array([_rotate(rotation, x) for x in p]) + translation
        fq = np.array([_quat_mul(rotation, x) for x in q])
        result = fit(t, p, q, t + 0.036, fp, t + 0.036, fq)
        self.assertTrue(result["validated"])
        self.assertAlmostEqual(result["clock_offset_us"], 36000, delta=2001)
        self.assertLess(result["held_out_position_rmse_m"], 0.003)
        np.testing.assert_allclose(result["p_ned_global_m"], translation, atol=0.005)


if __name__ == "__main__":
    unittest.main()
