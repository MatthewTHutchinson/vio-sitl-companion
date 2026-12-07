import unittest
import numpy as np
from analyze_faults import sustained_recovery,max_bad_interval

class RecoveryTest(unittest.TestCase):
    def test_one_good_frame_is_not_recovery(self):
        self.assertIsNone(sustained_recovery([1,1.05,1.1],[False,True,False],1))
    def test_recovery_requires_continuous_half_second(self):
        t=np.arange(1,2.01,.05);healthy=t>=1.2
        self.assertAlmostEqual(sustained_recovery(t,healthy,1),.2)
    def test_gap_breaks_recovery_window(self):
        t=[1,1.05,1.1,2,2.05,2.1]
        self.assertIsNone(sustained_recovery(t,[True]*len(t),1))
    def test_missing_estimate_duration(self):
        self.assertAlmostEqual(max_bad_interval([0,.05,.1,.15,.2],[True,False,False,False,True]),.15)
if __name__=='__main__':unittest.main()
