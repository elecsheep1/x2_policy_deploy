import importlib.util,json,tempfile,csv,unittest
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parents[1]/'scripts/analyze.py'
spec=importlib.util.spec_from_file_location('analysis',P);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Tests(unittest.TestCase):
 def test_phase_fit(self):
  t=np.arange(0,10,.002);amp,phase,rms=m.harmonic(t,1+.02*np.sin(2*np.pi*.5*t-.2),.5)
  self.assertAlmostEqual(amp,.02);self.assertAlmostEqual(phase,-.2);self.assertLess(rms,1e-12)
 def test_empty_topics(self):
  with tempfile.TemporaryDirectory() as d:
   r=m.analyze(Path(d));self.assertTrue(all('missing '+n in r['warnings'] for n in ('arm','leg','waist','imu_torso','imu_chest')));self.assertTrue((Path(d)/'analysis.json').exists())
 def test_message_counts_not_joint_rows(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)
   with (p/'arm.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=['receive_steady_ns','sequence','group_state','joint_index','joint_name','position','velocity','effort','error_code']);w.writeheader()
    for seq in range(4):
     for i in range(2):w.writerow(dict(receive_steady_ns=10000000+seq*2000000,sequence=seq,group_state=0,joint_index=i,joint_name=f'j{i}',position=.1,velocity=0,effort=0,error_code=0))
   r=m.analyze(p);self.assertEqual(r['topics']['arm']['messages'],4);self.assertAlmostEqual(r['topics']['arm']['receive_hz'],500.)
if __name__=='__main__':unittest.main()
