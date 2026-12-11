"""Focused sweep regression; no ROS, network or hardware."""
import copy,unittest
from unittest.mock import patch
from test_identification import Fake,JOINTS,LIMITS,CONFIG
from identification import IdentifyEngine,parse_ident_command,format_plan
class SweepTests(unittest.TestCase):
 def engine(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);g.ident=e;return g,e
 def test_upper_scope_official_and_order(self):
  g,e=self.engine();e.configure(dict(action='sweep',value='upper'))
  self.assertEqual(e.selected,list(range(1,15))+list(range(27,32)))
  g.seed[JOINTS[3]].update(stiffness=50.,damping=1.)
  e.profiles['4'].update(kp=60.,kd=2.)
  e.configure(dict(action='gains',value='official'));e.configure(dict(action='select',value='elbows'));p=e.plan()
  rows=[x for b in p['batches'] for x in b['entries']]
  self.assertTrue(p['valid']);self.assertEqual([(x['joint_index'],x['parameters']['frequency']) for x in rows],[(4,.25),(4,.35),(11,.25),(11,.35)])
  self.assertEqual((rows[0]['parameters']['kp'],rows[0]['parameters']['kd']),(50.,1.))
  self.assertTrue(all(b['worst_case_s']<=100 for b in p['batches']))
  with self.assertRaises(ValueError):e.configure(dict(action='set',key='kp',value=60.))
  self.assertIn('PD 50/1',format_plan(dict(identification=dict(plan=e.plan_summary))))
 def test_explicit_ready_keeps_original_scope(self):
  g,e=self.engine();e.configure(dict(action='sweep',value='upper'));g.data[JOINTS[1]]=(LIMITS[JOINTS[1]][0],0.,0.);g.seed[JOINTS[1]]['position']=LIMITS[JOINTS[1]][0]
  self.assertFalse(e.plan()['valid']);self.assertIn(2,e.selected)
  e.configure(dict(action='select',value='ready'));self.assertNotIn(2,e.selected);self.assertIn(2,e.sweep_requested);self.assertTrue(e.plan()['valid'])
 def test_checkpoint_resume_only_finished_steps(self):
  g,e=self.engine();e.configure(dict(action='sweep',value='elbows'))
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  g.phase='COMPLETE';e.complete(101.);e.abort('restore between batches')
  checkpoint=[row[2] for row in g.recorder.rows if row[0]=='json' and '/sweeps/' in str(row[1])][-1]
  self.assertEqual(len(checkpoint['completed_keys']),1)
  g2,e2=self.engine();e2.configure(dict(action='resume',value=checkpoint));p=e2.plan()
  self.assertEqual((p['completed_trial_count'],p['trial_count']),(1,3))
  self.assertEqual(p['batches'][0]['entries'][0]['parameters']['frequency'],.35)
  g2.seed[JOINTS[3]]['stiffness']=31.;self.assertFalse(e2.plan()['valid'])
  g2.seed=copy.deepcopy(checkpoint['reference']);g2.seed[JOINTS[3]]['position']+=.03;self.assertFalse(e2.plan()['valid'])
 def test_batch_allowed_after_operator_wait(self):
  g,e=self.engine();e.configure(dict(action='sweep',value='elbows'))
  with patch('identification.time.monotonic',return_value=114.):e.start(1)
  self.assertTrue(e.batch_active)
 def test_verified_mode_presets_and_fallback(self):
  from identification import resolved_gains,GAIN_PRESETS
  self.assertEqual(len(GAIN_PRESETS['walk']['values']),29)
  self.assertEqual(len(GAIN_PRESETS['terrain']['values']),17)
  self.assertEqual(resolved_gains('walk','left_shoulder_pitch_joint',{})[0],dict(kp=50.,kd=3.))
  self.assertEqual(resolved_gains('terrain','right_shoulder_pitch_joint',{})[0],dict(kp=80.,kd=4.))
  self.assertEqual(resolved_gains('walk','waist_pitch_joint',{})[0],dict(kp=200.,kd=2.))
  self.assertEqual(resolved_gains('terrain','waist_yaw_joint',{})[0],dict(kp=160.,kd=5.))
  values,origin=resolved_gains('terrain','left_elbow_joint',dict(stiffness=50.,damping=1.))
  self.assertEqual(values,dict(kp=50.,kd=1.));self.assertTrue(origin['fallback'])
  g,e=self.engine();e.configure(dict(action='sweep',value='upper'));self.assertEqual(e.gain_source,'walk')
  e.configure(dict(action='select',value=[1,4,27]));plan=e.plan();entries=[v for b in plan['batches'] for v in b['entries']]
  self.assertEqual([(v['parameters']['kp'],v['parameters']['kd']) for v in entries[:4]],[(50.,3.)]*4)
  self.assertTrue(entries[-1]['gain_origin']['fallback'])
  with self.assertRaises(ValueError):e.configure(dict(action='set',key='kd',value=5.))
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  self.assertEqual(g.settings['test_kd'],3.);self.assertEqual(g.extra['gain_origin']['source'],'walk')
 def test_cli_and_frequency_override(self):
  g,e=self.engine();e.configure(dict(action='sweep',value='elbows'));e.configure(dict(action='set',key='frequency',value=.3))
  self.assertIsNone(e.profiles['4']['frequencies']);self.assertEqual(e.plan()['trial_count'],2)
  self.assertEqual(parse_ident_command('frequencies 0.25 0.35'.split())['value'],[.25,.35])
  self.assertEqual(parse_ident_command('resume elbows_123'.split())['name'],'elbows_123')
if __name__=='__main__':unittest.main()
