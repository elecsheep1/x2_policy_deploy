#!/usr/bin/env python3
"""Only dynamic analysis tests: known response, short and incomplete windows."""
import csv,json,math,tempfile,unittest
from pathlib import Path
from identification import Excitation,analyze_identification,format_result
class SteadyAnalysisTests(unittest.TestCase):
 def generate(self,d,cycles=4,truncate=None,flat=False):
  p=dict(profile='dynamic',amplitude=.01,direction='both',frequency=.25,cycles=cycles,kp=60.,kd=2.)
  wave=Excitation(p);meta=dict(joint_index=4,joint_name='left_elbow_joint',profile='dynamic',parameters=wave.p,trajectory=wave.info())
  (d/'settings.json').write_text(json.dumps(meta))
  with (d/'trace.csv').open('w') as f:
   w=csv.writer(f);w.writerow(['phase','stage','trial_elapsed_s','q','target','effort','max_state_age_s'])
   for i in range(int(wave.motion_duration/.02)):
    t=i*.02;elapsed=wave.motion_start+t
    if truncate is not None and elapsed>truncate:break
    u=wave.motion(t)[0]
    y=0. if flat else .006*math.sin(2*math.pi*.25*(t-.1))
    if not flat and (t<4 or t>wave.motion_duration-4):y+=.005*(t/4)
    w.writerow(['TRIAL','dynamic',elapsed,-1.2+.015+y,-1.2+u,0.,.002])
 def test_constant_window_and_known_gain_phase(self):
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);self.generate(d);r=analyze_identification(d);fit=r['single_frequency_fit']
   self.assertEqual(fit['status'],'available');self.assertAlmostEqual(fit['gain'],.6,places=8)
   self.assertAlmostEqual(math.degrees(fit['phase_difference_rad']),-9.,places=7);self.assertAlmostEqual(fit['output']['r_squared'],1.)
   self.assertEqual(len(r['constant_cycle_fits']),2)
   self.assertLess(r['whole_dynamic_fit']['output']['r_squared'],fit['output']['r_squared'])
   self.assertIn('恒幅段拟合',format_result(r,'test'));self.assertIn('整段参考',format_result(r,'test'))
 def test_two_cycles_not_reported_as_constant_fit(self):
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);self.generate(d,cycles=2);r=analyze_identification(d)
   self.assertEqual(r['single_frequency_fit']['status'],'insufficient_constant_cycles');self.assertNotIn('gain',r['single_frequency_fit'])
   self.assertIn('恒幅周期不足',format_result(r,'test'))
 def test_truncated_steady_window_rejected(self):
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);self.generate(d,truncate=13.);r=analyze_identification(d)
   self.assertEqual(r['single_frequency_fit']['status'],'incomplete_window')
 def test_flat_output_does_not_produce_delay(self):
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);self.generate(d,flat=True);r=analyze_identification(d)
   self.assertEqual(r['single_frequency_fit']['status'],'insufficient_response');self.assertNotIn('apparent_lag_s',r['single_frequency_fit'])
 def test_existing_one_cycle_local_record(self):
  p=Path(__file__).resolve().parents[2]/'results/identify_local_20261210_01/identify/trial_003'
  if not p.exists():self.skipTest('local ROS fixture unavailable')
  r=analyze_identification(p);self.assertEqual(r['single_frequency_fit']['status'],'insufficient_constant_cycles');self.assertIsNotNone(r['whole_dynamic_fit']['input'])
if __name__=='__main__':unittest.main()
