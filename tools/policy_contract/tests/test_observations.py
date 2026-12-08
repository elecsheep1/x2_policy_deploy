import importlib.util,sys,unittest,tempfile,subprocess,ast,types
from pathlib import Path
import numpy as np
import torch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from observation import ObservationBuilder,projected_gravity_xyzw
CFG=dict(enter_duration_s=.2,balance_return_duration_s=.5,balance_enter_duration_s=.06)
class Tests(unittest.TestCase):
 def test_matches_actual_isaac_circular_buffers(self):
  path=Path('/home/panda/robotics_ws/isaaclab_3/source/isaaclab/isaaclab/utils/buffers/circular_buffer.py')
  if not path.exists():self.skipTest('Isaac source unavailable')
  spec=importlib.util.spec_from_file_location('real_buffer',path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  b=ObservationBuilder(np.zeros(29),np.zeros(29));buffers=[m.CircularBuffer(5,1,'cpu') for _ in range(5)];rng=np.random.default_rng(1)
  for i in range(14):
   if i==8:
    b.reset()
    for buf in buffers:buf.reset()
   data=[rng.normal(size=n).astype('float32') for n in (3,3,29,29)];prev=b.previous_action.copy();obs=b.build(*data,i%3,.12,.04,bool(i%2),CFG,i*.02)
   for buf,t in zip(buffers,data+[prev]):buf.append(torch.tensor(t)[None])
   expected=np.concatenate([buf.buffer.numpy().reshape(-1) for buf in buffers]);np.testing.assert_array_equal(obs[:465],expected)
   b.commit_action(rng.normal(size=29))
 def test_quaternion_convention_and_invalid_inputs(self):
  np.testing.assert_allclose(projected_gravity_xyzw([0,0,0,1]),[0,0,-1]);np.testing.assert_allclose(projected_gravity_xyzw([0,np.sqrt(.5),0,np.sqrt(.5)]),[1,0,0],atol=1e-6)
  with self.assertRaises(ValueError):projected_gravity_xyzw([0,0,0,0])
  b=ObservationBuilder(np.zeros(29),np.zeros(29));args=([0]*3,[0,0,-1],[0]*29,[0]*29,0,0,0,False,CFG,0.)
  b.build(*args)
  with self.assertRaises(ValueError):b.build(*args)
 def test_cpp_numpy_parity_and_reset(self):
  q0=np.arange(29,dtype='float32')*np.float32(.01);dq0=np.arange(29,dtype='float32')*np.float32(.001);b=ObservationBuilder(q0,dq0);rng=np.random.default_rng(7);rows=[];expected=[]
  for i in range(40):
   reset=i in (0,9,21)
   if reset:b.reset()
   values=[rng.normal(size=n).astype('float32') for n in (3,3,29,29,29)];mode=i%3;enter=np.float32(.03*(i%12));exit=np.float32(.01*(i%8));stamp=np.float32(i*.02)
   rows.append(np.concatenate(values+[[mode,enter,exit,i%2,stamp,reset]]));expected.append(b.build(*values[:4],mode,enter,exit,bool(i%2),CFG,float(stamp)));b.commit_action(values[4])
  with tempfile.TemporaryDirectory() as tmp:
   tmp=Path(tmp);np.savetxt(tmp/'in.csv',rows,delimiter=',',fmt='%.9g');exe=tmp/'pack'
   subprocess.run(['g++','-std=c++17','-I',str(ROOT/'include'),str(ROOT/'tests/cpp_pack.cpp'),'-o',str(exe)],check=True)
   subprocess.run([str(exe),str(tmp/'in.csv'),str(tmp/'out.csv')],check=True);actual=np.loadtxt(tmp/'out.csv',delimiter=',');np.testing.assert_allclose(actual,expected,atol=5e-7,rtol=5e-7)
if __name__=='__main__':unittest.main(verbosity=2)
