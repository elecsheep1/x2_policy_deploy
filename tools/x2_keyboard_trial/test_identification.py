#!/usr/bin/env python3
"""Targeted planner/trajectory/configuration tests; no ROS or robot connection."""
import copy,math,tempfile,types,unittest
from pathlib import Path
from unittest.mock import patch
from identification import DEFAULTS,Excitation,IdentifyEngine,make_plan,parse_ident_command,validate
import json
CONFIG=json.loads(Path(__file__).with_name('config.json').read_text());JOINTS=[n for v in CONFIG['groups'].values() for n in v];LIMITS=CONFIG['limits']
class Sink:
 def __init__(self):self.rows=[]
 def submit(self,*args):self.rows.append(copy.deepcopy(args))
class Fake:
 def __init__(self):
  self.phase='HOLD';self.started=99.;self.target=JOINTS[3];self.settings=dict(test_kp=40.,test_kd=2.,offset_rad=.02);self.dir=Path('/unused-ident-test');self.trial_count=0;self.reason='';self.recorder=Sink()
  self.seed={n:dict(position=sum(LIMITS[n])/2,stiffness=30.,damping=1.) for n in JOINTS};self.data={n:(v['position'],0.,0.) for n,v in self.seed.items()};self.fresh=lambda:True
 def open_trial(self,extra):self.trial_count+=1;self.trial_path=self.dir/f'trial_{self.trial_count:03d}';self.phase='TRIAL';self.extra=extra
 def damp(self,reason):self.phase='DAMPED';self.reason=reason
 def configure(self,value):
  index=value.pop('joint');self.target=JOINTS[index-1];self.settings.update(value)
class IdentificationTests(unittest.TestCase):
 def test_static_both_limits_and_return(self):
  wave=Excitation(dict(DEFAULTS,kp=40.,kd=2.));samples=[wave.sample(i*wave.duration/1000,(50.,1.)) for i in range(1001)]
  self.assertAlmostEqual(max(x['offset'] for x in samples),.01,places=5);self.assertAlmostEqual(min(x['offset'] for x in samples),-.01,places=5)
  self.assertTrue(all(abs(x['velocity'])<=wave.p['velocity_limit'] and abs(x['acceleration'])<=wave.p['acceleration_limit'] for x in samples))
  self.assertEqual((samples[-1]['offset'],samples[-1]['kp'],samples[-1]['kd']),(0.,50.,1.))
 def test_windowed_dynamic_derivatives(self):
  for direction in ('both','positive','negative'):
   wave=Excitation(dict(DEFAULTS,profile='dynamic',direction=direction,kp=30.,kd=1.));samples=[wave.motion(i*wave.motion_duration/2000) for i in range(2001)]
   self.assertTrue(all(wave.low-1e-10<=x[0]<=wave.high+1e-10 for x in samples))
   self.assertTrue(all(abs(x[1])<=wave.velocity_bound+1e-10 and abs(x[2])<=wave.acceleration_bound+1e-10 for x in samples))
   for t in (.3,2.1,5.7):
    eps=1e-5;v=(wave.motion(t+eps)[0]-wave.motion(t-eps)[0])/(2*eps);self.assertAlmostEqual(v,wave.motion(t)[1],places=7)
   self.assertEqual(wave.motion(0)[:3],(0.,0.,0.));self.assertEqual(wave.motion(wave.motion_duration)[:3],(0.,0.,0.))
 def test_invalid_and_overfast_profiles(self):
  for params in ({'amplitude':.03},{'frequency':float('nan')},{'cycles':1.2},{'repeats':True},{'kd':30.}):
   with self.assertRaises(ValueError):validate(params)
  with self.assertRaises(ValueError):Excitation(dict(DEFAULTS,ramp_time=.25,kp=30.,kd=1.))
 def test_all31_partitioned_without_skipping(self):
  g=Fake();positions={n:v[0] for n,v in g.data.items()};plan=make_plan(list(range(1,32)),{},JOINTS,LIMITS,positions,g.seed)
  self.assertTrue(plan['valid']);self.assertGreater(plan['batch_count'],1)
  self.assertEqual([e['joint_index'] for b in plan['batches'] for e in b['entries']],list(range(1,32)))
  self.assertTrue(all(b['worst_case_s']<=100 for b in plan['batches']))
  positions[JOINTS[3]]=LIMITS[JOINTS[3]][1]-.01;plan=make_plan([4,11],{},JOINTS,LIMITS,positions,g.seed)
  self.assertFalse(plan['valid']);self.assertIn(JOINTS[3],plan['errors'][0])
 def test_sequential_batch_stable_transition(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);g.ident=e;e.mode='identify';e.selected=[4,11]
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  self.assertEqual(g.target,JOINTS[3]);self.assertEqual(len(e.pending),1)
  with self.assertRaises(ValueError):e.configure(dict(action='profile',value='dynamic'))
  g.phase='COMPLETE';e.complete(101.)
  for t in (101.5,102.,102.5):e.observe(t)
  self.assertEqual(g.trial_count,1)
  e.observe(103.);self.assertEqual(g.target,JOINTS[10]);self.assertEqual(g.trial_count,2)
  g.phase='COMPLETE';e.complete(104.)
  for t in (104.5,105.,105.5,106.):e.observe(t)
  self.assertFalse(e.batch_active);self.assertEqual(e.manifest['status'],'complete')
 def test_batch_budget_and_fault_stop(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e.mode='identify';e.selected=[4,11]
  with patch('identification.time.monotonic',return_value=380.):
   with self.assertRaises(ValueError):e.start(1)
  self.assertEqual(g.trial_count,0)
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  g.phase='DAMPED';g.reason='injected fault';e.observe(101.)
  self.assertFalse(e.batch_active);self.assertFalse(e.pending);self.assertEqual(e.manifest['status'],'aborted');self.assertEqual(g.trial_count,1)
 def test_settle_uses_position_not_biased_velocity(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e.mode='identify';e.selected=[4,11]
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  g.phase='COMPLETE';e.complete(101.)
  for i in range(12):
   g.data[JOINTS[0]]=(g.data[JOINTS[0]][0]+.01,.01221,0.);e.observe(101.+i)
  self.assertEqual(g.phase,'DAMPED');self.assertEqual(e.manifest['status'],'aborted')
 def test_last_trial_finishes_without_global_settle(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e.mode='identify';e.selected=[4]
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  g.phase='COMPLETE';e.complete(101.)
  self.assertFalse(e.batch_active);self.assertEqual(e.manifest['status'],'complete');self.assertEqual(g.phase,'COMPLETE')
 def test_transition_groups_and_per_joint_ranges(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e.mode='identify';e.selected=[4,11]
  wrist='right_wrist_pitch_joint';wi=JOINTS.index(wrist)+1;e.profiles[str(wi)]={'stability_range':.004}
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  g.phase='COMPLETE';e.complete(101.)
  for i in range(26):
   g.data[wrist]=(.003 if i%2 else 0.,0.,0.);g.data['head_yaw_joint']=(.02 if i%2 else 0.,0.,0.);e.observe(101.+i*.1)
  self.assertEqual(g.trial_count,2);self.assertNotIn('head_yaw_joint',e.settle_report['checked_joints']);self.assertEqual(e.settle_report['thresholds_rad'][wrist],.004)
 def test_transition_failure_names_blocking_wrist(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e.mode='identify';e.selected=[4,11]
  with patch('identification.time.monotonic',return_value=100.):e.start(1)
  g.phase='COMPLETE';e.complete(101.)
  for i in range(102):
   g.data['right_wrist_pitch_joint']=(.003 if i%2 else 0.,0.,0.);e.observe(101.+i*.1)
  self.assertEqual(g.phase,'DAMPED');self.assertIn('right_wrist_pitch_joint',e.manifest['reason']);self.assertEqual(g.trial_count,1)
 def test_config_round_trip_and_cli(self):
  g=Fake();e=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e.configure(dict(action='mode',value='identify'));e.configure(dict(action='select',value=[4,11]));e.configure(dict(action='gains',value='manual'));e.configure(dict(action='set',key='kp',value=60.));e.configure(dict(action='profile',value='dynamic'))
  value=e.snapshot();e2=IdentifyEngine(g,JOINTS,LIMITS,CONFIG['groups']);e2.configure(dict(action='load',value=value));self.assertEqual(e2.snapshot(),value)
  self.assertEqual(parse_ident_command('select 4 11'.split())['value'],[4,11]);self.assertEqual(parse_ident_command('set cycles 2'.split())['value'],2.)
  self.assertEqual(parse_ident_command('batch 2'.split())['number'],2)
  before=e2.snapshot();bad=copy.deepcopy(value);bad['profiles']['4']['amplitude']=1.
  with self.assertRaises(ValueError):e2.configure(dict(action='load',value=bad))
  self.assertEqual(e2.snapshot(),before)
if __name__=='__main__':unittest.main()
