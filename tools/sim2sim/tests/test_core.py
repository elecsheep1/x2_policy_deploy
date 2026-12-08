"""Compare deploy C++ state machine and limiter with production Torch logic."""
import ast,math,sys,types,tempfile,json,unittest
from pathlib import Path
import numpy as np
import torch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT.parent/'policy_contract'))
from bridge import Core
OUTER=ROOT.parents[2];TASK=OUTER/'x2_style_mimic/source/x2_style_mimic/x2_style_mimic/tasks/manager_based/x2_style_mimic'
class Tests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.proto=json.loads((OUTER/'x2_policy_deploy/artifacts/model200_contract_v3/protocol.json').read_text());self.core=Core(self.proto,self.proto['hard_lower_urdf'],self.proto['hard_upper_urdf'],self.tmp.name);self.core.reset(self.proto['default_joint_pos'])
 def tearDown(self):self.core.close();self.tmp.cleanup()
 def test_matches_production_mode_and_success(self):
  ns=dict(torch=torch,math=math,RECOVERY=0,STANDING=1,BALANCE_RECOVERY=2)
  tree=ast.parse((TASK/'mdp/getup/goal_mode.py').read_text());exec(compile(ast.Module(body=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='GoalModeState'],type_ignores=[]),'<production mode>','exec'),ns);reference=ns['GoalModeState'](1,'cpu')
  class Manager:
   def __init__(self,cfg,env):pass
  t=ast.parse((TASK/'mdp/getup/getup.py').read_text());g=dict(torch=torch,math=math,ManagerTermBase=Manager,SceneEntityCfg=types.SimpleNamespace,ground_contact_force=lambda env,cfg:env.force)
  exec(compile(ast.Module(body=[n for n in t.body if isinstance(n,ast.ClassDef) and n.name=='GetUpSuccess'],type_ignores=[]),'<production success>','exec'),g)
  W=lambda x:types.SimpleNamespace(torch=x)
  data=types.SimpleNamespace(root_pos_w=W(torch.zeros(1,3)),projected_gravity_b=W(torch.zeros(1,3)),root_lin_vel_w=W(torch.zeros(1,3)),root_ang_vel_w=W(torch.zeros(1,3)),joint_pos=W(torch.zeros(1,2)),body_link_pose_w=W(torch.zeros(1,1,7)))
  class Scene(dict):env_origins=torch.zeros(1,3)
  env=types.SimpleNamespace(num_envs=1,device='cpu',step_dt=.02,episode_length_buf=torch.zeros(1,dtype=torch.long),scene=Scene(robot=types.SimpleNamespace(data=data)),force=torch.zeros(1));success=g['GetUpSuccess'](None,env)
  cfg=dict(self.proto['success_cfg']);cfg['asset_cfg']=types.SimpleNamespace(name='robot',joint_ids=[0,1]);cfg['torso_cfg']=types.SimpleNamespace(body_ids=[0]);cfg['ground_sensor_cfgs']=(None,None)
  sequence=[(.64,0.,0.,.1,True)]*10+[(.64,0.,0.,.7,True)]*15+[(.64,0.,0.,.1,True)]*150+[(.64,0.,1.2,.1,True)]*3+[(.64,0.,0.,.1,True)]*25+[(.49,0.,0.,.1,False)]+[(.64,0.,0.,.1,True)]*10
  modes=set()
  for i,(h,tilt,spin,speed,feet) in enumerate(sequence):
   up=math.cos(math.radians(tilt));values=[torch.tensor([x],dtype=torch.float32) for x in (h,up,up,speed,spin)]
   reference.update(values[0],values[1],values[2],torch.tensor([feet]),values[3],values[4],.02,self.proto['goal_cfg'])
   data.root_pos_w.torch[0,2]=h;data.projected_gravity_b.torch[0,2]=-up;data.root_lin_vel_w.torch[0,0]=speed;data.root_ang_vel_w.torch[0,0]=spin;data.body_link_pose_w.torch[0,0,3:7]=torch.tensor([0,math.sin(math.radians(tilt)/2),0,math.cos(math.radians(tilt)/2)]);env.force[:]=10 if feet else 0;env.episode_length_buf[:]=i+1
   reached=success(env=env,**cfg);reference.succeeded|=reached
   self.core.update(h,up,up,speed,spin,feet);actual=self.core.state();modes.add(int(actual[0]));self.assertEqual(int(actual[0]),int(reference.mode[0]),i);self.assertEqual(bool(actual[3]),bool(reference.succeeded[0]),i);self.assertAlmostEqual(float(actual[4]),float(success._hold_steps[0])*.02,places=5)
  self.assertEqual(modes,{0,1,2})
 def test_success_uses_com_speed_not_link_speed(self):
  for _ in range(160):self.core.update(.64,1.,1.,.1,0.,True,success_speed=.3)
  self.assertEqual(self.core.state()[0],1.)
  self.assertEqual(self.core.state()[3],0.)
  for _ in range(150):self.core.update(.64,1.,1.,.1,0.,True,success_speed=.1)
  self.assertEqual(self.core.state()[3],1.)
 def test_limiter_and_last_action(self):
  q=np.array(self.proto['default_joint_pos'],dtype=np.float32);previous=q.copy();lower=np.array(self.proto['hard_lower_urdf'],dtype=np.float32);upper=np.array(self.proto['hard_upper_urdf'],dtype=np.float32);delta=np.array(self.proto['velocity_limit'],dtype=np.float32)*np.float32(.5)*np.float32(.02);rng=np.random.default_rng(1)
  for i in range(30):
   raw=rng.normal(size=29).astype('float32')*20
   desired=torch.tensor(q)+.25*torch.tensor(raw);prev=torch.tensor(previous).clamp(min=torch.tensor(lower),max=torch.tensor(upper));expected=(prev+(desired.clamp(min=torch.tensor(lower),max=torch.tensor(upper))-prev).clamp(min=-torch.tensor(delta),max=torch.tensor(delta))).clamp(min=torch.tensor(lower),max=torch.tensor(upper)).numpy()
   target=self.core.action(raw);np.testing.assert_allclose(target,expected,atol=3e-7);previous=expected
   obs=self.core.observe([0,0,0],[0,0,-1],q,np.zeros(29),i*.02);np.testing.assert_array_equal(obs[436:465],raw)
if __name__=='__main__':unittest.main(verbosity=2)
