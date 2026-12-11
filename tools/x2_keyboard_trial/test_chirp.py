import unittest,math
from identification import Excitation,DEFAULTS
class ChirpTests(unittest.TestCase):
 def test_analytic_derivatives_and_bounds(self):
  w=Excitation(dict(DEFAULTS,profile='chirp',amplitude=.02,frequency=.1,frequency_end=.3,sweep_time=30.,fade_time=8.,kp=50.,kd=3.))
  for i in range(1,3000):
   t=i*.01;x,v,a,_=w.motion(t);h=1e-5
   self.assertLessEqual(abs(x),.02+1e-12);self.assertLessEqual(abs(v),w.velocity_bound);self.assertLessEqual(abs(a),w.acceleration_bound)
   self.assertAlmostEqual((w.motion(t+h)[0]-w.motion(t-h)[0])/(2*h),v,places=7)
   self.assertAlmostEqual((w.motion(t+h)[1]-w.motion(t-h)[1])/(2*h),a,places=7)
  for t in [0.,30.]:self.assertEqual(w.motion(t)[:3],(0.,0.,0.))
  self.assertEqual(w.sample(w.duration,(30.,1.))['kp'],30.)
 def test_whole_upper_batch_bounded_and_sequential(self):
  from test_identification import Fake,JOINTS,LIMITS,CONFIG
  from identification import IdentifyEngine,parse_ident_command
  from unittest.mock import patch
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);g.ident=e
  e.configure(dict(action='sweep',value='upper_chirp'))
  plan=e.plan();self.assertTrue(plan['valid']);self.assertEqual(plan['trial_count'],19)
  self.assertEqual(parse_ident_command(['batch','all'])['number'],'all')
  with patch('identification.time.monotonic',return_value=100.):e.start('all')
  self.assertEqual(g.trial_count,1);self.assertEqual(len(e.pending),18)
  self.assertEqual(g.target,JOINTS[0]);self.assertEqual(e.active_wave.p['profile'],'chirp')
  self.assertLess(g.session_limit_s,1200);self.assertGreater(g.session_limit_s,19*51)
  self.assertEqual(e.manifest['batch_number'],'all')
  with self.assertRaises(ValueError):e.configure(dict(action='select',value=[4]))
 def test_whole_batch_oversize_does_not_extend(self):
  from test_identification import Fake,JOINTS,LIMITS,CONFIG
  from identification import IdentifyEngine
  from unittest.mock import patch
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups'])
  e.configure(dict(action='sweep',value='upper_chirp'));e.configure(dict(action='set',key='repeats',value=2))
  with patch('identification.time.monotonic',return_value=100.):
   with self.assertRaises(ValueError):e.start('all')
  self.assertEqual(g.trial_count,0);self.assertFalse(hasattr(g,'session_limit_s'))
 def test_lower_limb_scope_gains_and_complete_plan(self):
  from test_identification import Fake,JOINTS,LIMITS,CONFIG
  from identification import IdentifyEngine
  from unittest.mock import patch
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);g.ident=e
  e.configure(dict(action='sweep',value='legs_chirp'));self.assertEqual(e.selected,list(range(15,27)))
  p=e.plan();self.assertTrue(p['valid']);self.assertEqual(p['trial_count'],12)
  rows=[v for b in p['batches'] for v in b['entries']]
  self.assertEqual([(v['parameters']['kp'],v['parameters']['kd']) for v in rows],[(120.,5.),(100.,4.),(100.,4.),(150.,5.),(40.,2.),(40.,2.)]*2)
  with patch('identification.time.monotonic',return_value=100.):e.start('all')
  self.assertEqual(g.target,'left_hip_pitch_joint');self.assertEqual(len(e.pending),11)
  self.assertAlmostEqual(e.manifest['plan']['worst_case_s'],612.)
  self.assertLess(g.session_limit_s,1200.)
 def test_shoulders_and_legs_prepared_projection_then_real_claim(self):
  from test_identification import Fake,JOINTS,LIMITS,CONFIG
  from identification import IdentifyEngine,startup_hold_position
  from unittest.mock import patch
  g=Fake();g.phase='PREPARED';e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);g.ident=e
  g.data['left_shoulder_roll_joint']=(-.0647,0.,0.);g.data['right_shoulder_roll_joint']=(.0647,0.,0.)
  e.configure(dict(action='sweep',value='legs_shoulders_chirp'))
  p=e.plan();self.assertTrue(p['valid']);self.assertEqual(p['trial_count'],14);self.assertEqual(e.selected,[2,9]+list(range(15,27)))
  self.assertEqual(len(e.plan_summary['projected_startup_shoulders']),2)
  for n in ['left_shoulder_roll_joint','right_shoulder_roll_joint']:g.seed[n]['position']=startup_hold_position(n,g.data[n][0],LIMITS[n])
  g.phase='HOLD'
  with patch('identification.time.monotonic',return_value=100.):e.start('all')
  self.assertEqual(g.target,'left_shoulder_roll_joint');self.assertEqual(g.settings['test_kp'],50.);self.assertEqual(g.settings['test_kd'],3.)
  self.assertEqual(len(e.pending),13);self.assertEqual(e.manifest['plan']['worst_case_s'],714.)
 def test_unselected_wrist_noise_does_not_abort_shoulder_transition(self):
  from test_identification import Fake,JOINTS,LIMITS,CONFIG
  from identification import IdentifyEngine
  from unittest.mock import patch
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);g.ident=e
  e.configure(dict(action='sweep',value='legs_shoulders_chirp'))
  with patch('identification.time.monotonic',return_value=100.):e.start('all')
  self.assertEqual(e.stability_ranges['right_wrist_roll_joint'],.005)
  self.assertEqual(e.stability_ranges['left_knee_joint'],.002)
  g.phase='COMPLETE';e.complete(101.)
  for k in range(61):
   for n in ['right_wrist_roll_joint','right_wrist_pitch_joint','left_wrist_pitch_joint','left_wrist_roll_joint']:g.data[n]=(.003052 if k%2 else 0.,0.,0.)
   e.observe(101.+k*.1)
  self.assertEqual(g.trial_count,2);self.assertEqual(g.target,'right_shoulder_roll_joint')
  checkpoint=[r[2] for r in g.recorder.rows if r[0]=='json' and '/sweeps/' in str(r[1])][-1]
  self.assertEqual(len(checkpoint['completed_keys']),1)
 def test_disallow_unbounded_or_wrong_table(self):
  for values in [dict(amplitude=.1),dict(amplitude=.02,frequency_end=2.),dict(frequencies=[.25,.35]),dict(fade_time=20.)]:
   with self.assertRaises(ValueError):Excitation(dict(DEFAULTS,profile='chirp',kp=50.,kd=3.,**values))
if __name__=='__main__':unittest.main()
