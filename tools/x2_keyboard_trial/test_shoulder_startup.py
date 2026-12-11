import unittest
from identification import startup_hold_position
class ShoulderStartupTests(unittest.TestCase):
 def test_small_boundary_excess_moves_inward(self):
  self.assertEqual(startup_hold_position('right_shoulder_roll_joint',.064714,(-3.0456,.061087)),-.05)
  self.assertEqual(startup_hold_position('left_shoulder_roll_joint',-.064714,(-.061087,3.0456)),.05)
 def test_other_joints_and_already_outward_unchanged(self):
  self.assertEqual(startup_hold_position('right_shoulder_roll_joint',-.2,(-3.,.061)), -.2)
  self.assertEqual(startup_hold_position('left_shoulder_roll_joint',.2,(-.061,3.)), .2)
  self.assertEqual(startup_hold_position('left_knee_joint',.5,(-.1,2.)),.5)
 def test_exceptions_are_bounded_and_named(self):
  for name,q,limits in [('right_shoulder_roll_joint',.08,(-3.,.061)),('left_knee_joint',-.101,(-.1,2.)),('head_yaw_joint',float('nan'),(-1.,1.))]:
   with self.assertRaisesRegex(ValueError,name):startup_hold_position(name,q,limits)
if __name__=='__main__':unittest.main()
