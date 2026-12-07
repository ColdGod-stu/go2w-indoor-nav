import sys,math,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'/'tools'))
from navigation_safety import assess,sweep_collision,arc_pose

class SafetyTests(unittest.TestCase):
 def test_stop_beats_minimum_speed(self):
  self.assertEqual(assess([(.33,0)],.1,0,stop_horizon=1.5,slow_horizon=3.,margin=.05,slow_speed=.07),('STOP_COLLISION',0.))
 def test_slow_preserves_curvature(self):
  state,scale=assess([(.49,0)],.1,0,stop_horizon=1.5,slow_horizon=3.,margin=.05,slow_speed=.07)
  self.assertEqual(state,'SLOW');self.assertAlmostEqual(scale,.7)
 def test_side_clearance_not_circle(self):
  self.assertFalse(sweep_collision([(0,.5)],.1,0,1.5,.05))
 def test_rear_corner_rotation(self):
  self.assertTrue(sweep_collision([(-.35,-.4)],0,.55,2.,.05))
 def test_empty_and_reverse_fail_closed(self):
  self.assertEqual(assess([],0.1,0,stop_horizon=1,slow_horizon=2,margin=.05,slow_speed=.07)[1],0)
  self.assertEqual(assess([(2,0)],-.1,0,stop_horizon=1,slow_horizon=2,margin=.05,slow_speed=.07)[1],0)
 def test_arc(self):
  self.assertEqual(arc_pose(.1,0,2),(.2,0.,0))
  self.assertAlmostEqual(arc_pose(1,1,math.pi/2)[0],1)

if __name__=='__main__':unittest.main()
