import unittest,math
import numpy as np
from align_vio_fc import fit
from openvins_adapter import _rotate,_quat_mul
class Alignment(unittest.TestCase):
 def test_known_transform_and_time_offset(self):
  t=np.arange(0,12,.02)
  p=np.column_stack([np.sin(t),np.cos(t*.7),np.sin(t*.4)])
  q=np.column_stack([np.cos(t*.2),np.zeros(len(t)),np.zeros(len(t)),np.sin(t*.2)])
  rotation=[math.cos(.3),0,0,math.sin(.3)];translation=[2,-1,3]
  fp=np.array([_rotate(rotation,x) for x in p])+translation
  fq=np.array([_quat_mul(rotation,x) for x in q])
  result=fit(t,p,q,t+.036,fp,t+.036,fq)
  self.assertTrue(result['validated']);self.assertAlmostEqual(result['clock_offset_us'],36000,delta=2001)
  self.assertLess(result['held_out_position_rmse_m'],.003)
  np.testing.assert_allclose(result['p_ned_global_m'],translation,atol=.005)
if __name__=='__main__':unittest.main()
