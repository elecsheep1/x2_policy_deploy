#!/usr/bin/env python3
"""Offline RSL-RL actor export. No Isaac launch, optimizer update or robot publisher."""
import argparse,copy,hashlib,json,re,subprocess,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import torch,yaml
from tensordict import TensorDict
from rsl_rl.models import MLPModel
from observation import ObservationBuilder

class ConfigLoader(yaml.SafeLoader):pass
ConfigLoader.add_constructor('tag:yaml.org,2002:python/tuple',lambda loader,node:tuple(loader.construct_sequence(node)))
ConfigLoader.add_constructor('tag:yaml.org,2002:python/object/apply:builtins.slice',lambda loader,node:loader.construct_sequence(node))
def load_yaml(path):return yaml.load(path.read_text(),Loader=ConfigLoader)
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def resolved(patterns,name,default=0.):
    matches=[v for expr,v in patterns.items() if re.fullmatch(expr,name)]
    if len(matches)>1:raise ValueError('overlapping patterns for '+name)
    return float(matches[0] if matches else default)

def contract(checkpoint,env,agent,urdf):
    names=env['actions']['joint_pos']['joint_names'];policy=env['observations']['policy'];terms=[k for k in policy if k in ('base_ang_vel','projected_gravity','joint_pos_rel','joint_vel_rel','last_action')]
    assert terms==['base_ang_vel','projected_gravity','joint_pos_rel','joint_vel_rel','last_action']
    assert agent['obs_groups']['actor']==['policy','goal']
    assert policy['history_length']==5 and policy['flatten_history_dim'] and policy['concatenate_terms']
    assert env['observations']['goal']['history_length']==0
    assert len(names)==29 and len(set(names))==29
    for term in terms:
        c=policy[term]
        if c['func'].split(':')[-1] != term:raise ValueError('unsupported observation function '+term)
        if c.get('scale') is not None or c.get('clip') is not None or c.get('modifiers'):raise ValueError('unsupported policy preprocessing '+term)
    for term in ('joint_pos_rel','joint_vel_rel'):
        a=policy[term]['params']['asset_cfg'];assert a['joint_names']==names and a['preserve_order']
    asset=env['scene']['robot'];default=asset['init_state'];act=env['actions']['joint_pos']
    if not act['use_default_offset'] or not act['preserve_order'] or act.get('clip') is not None:raise ValueError('unsupported action mapping')
    joints={j.attrib['name']:j for j in ET.parse(urdf).getroot().findall('joint')}
    arrays={k:[] for k in ('default_joint_pos','default_joint_vel','kp','kd','effort_limit','velocity_limit','hard_lower_urdf','hard_upper_urdf')}
    for name in names:
        groups=[g for g in asset['actuators'].values() if any(re.fullmatch(expr,name) for expr in g['joint_names_expr'])]
        if len(groups)!=1:raise ValueError('ambiguous actuator '+name)
        g=groups[0]
        def gain(field):
            v=g[field];return resolved(v,name) if isinstance(v,dict) else float(v)
        arrays['default_joint_pos'].append(resolved(default['joint_pos'],name));arrays['default_joint_vel'].append(resolved(default['joint_vel'],name))
        arrays['effort_limit'].append(gain('effort_limit_sim'));arrays['kp'].append(gain('stiffness'));arrays['kd'].append(gain('damping'));arrays['velocity_limit'].append(gain('velocity_limit_sim'))
        lim=joints[name].find('limit');arrays['hard_lower_urdf'].append(float(lim.attrib['lower']));arrays['hard_upper_urdf'].append(float(lim.attrib['upper']))
    passive=[]
    for name,joint in joints.items():
        if name in names or joint.attrib['type'] not in ('revolute','continuous'):continue
        groups=[g for g in asset['actuators'].values() if any(re.fullmatch(expr,name) for expr in g['joint_names_expr'])]
        if len(groups)!=1:raise ValueError('missing passive joint actuator '+name)
        g=groups[0]
        def val(k):return resolved(g[k],name) if isinstance(g[k],dict) else float(g[k])
        passive.append(dict(name=name,default_pos=resolved(default['joint_pos'],name),kp=val('stiffness'),kd=val('damping'),effort_limit=val('effort_limit_sim')))
    scale=act['scale']
    if not isinstance(scale,(float,int)):raise ValueError('only scalar action scale supported')
    dt=env['sim']['dt']*env['decimation'];assert abs(dt-.02)<1e-8
    return dict(schema_version=1,task='X2-V140-Prone-MultiMotion-v0',actor_dim=471,action_dim=29,policy_dt_s=dt,policy_joint_names=names,passive_joints=passive,**arrays,action_scale=scale,clip_actions=agent.get('clip_actions'),target_velocity_fraction=act['target_velocity_fraction'],training_delay_steps=[act['communication_delay_min_steps'],act['communication_delay_max_steps']],deployment_extra_delay_steps=0,history_length=5,history_order='term-major; each term oldest-to-newest',history_reset='repeat first observation five times; previous action=0',last_action='previous policy action after wrapper clip_actions, before scale/offset/delay/position/velocity target limiting; NOT actual joint target',layout=[dict(name=n,start=a,end=b) for n,a,b in zip(terms+['goal'],[0,15,30,175,320,465],[15,30,175,320,465,471])],goal_layout=['recovery','standing','balance_recovery','enter_fraction','exit_fraction','succeeded'],goal_cfg=env['goal_mode_cfg'],tracking_cfg=env['goal_tracking_cfg'],success_cfg=env['terminations']['progress']['params'],normalization='embedded in ONNX, feed RAW observations; do not normalize twice',deployment_noise='no synthetic training noise',frame_conventions=dict(angular_velocity='pelvis/root body frame; IMU extrinsic must be applied',gravity='unit world [0,0,-1] rotated to pelvis/root frame',quaternion='xyzw root-to-world',position='joint radians in policy_joint_names order'),target_bounds_note='URDF bounds supplied for integration reference; validate against runtime articulation before hardware use',deployment_readiness='offline numerical export only; no hardware calibration or state estimator validation',checkpoint_sha256=sha(checkpoint),urdf_sha256=sha(urdf))

def load_actor(checkpoint):
    checkpoint=Path(checkpoint).resolve();param_dir=checkpoint.parent/'params';env=load_yaml(param_dir/'env.yaml');agent=load_yaml(param_dir/'agent.yaml');state=torch.load(checkpoint,map_location='cpu',weights_only=False)
    assert state['actor_state_dict']['mlp.0.weight'].shape[1]==471,'This exporter requires the 471-dim success-gated actor'
    saved=state['goal_amp_v1'];assert saved['goal_settings']==env['goal_mode_cfg'];assert saved['tracking_settings']==env['goal_tracking_cfg']
    cfg=copy.deepcopy(agent['actor']);cls=cfg.pop('class_name');assert cls=='MLPModel'
    d=cfg.get('distribution_cfg');assert d is not None
    if d['class_name']=='GaussianDistribution':d['class_name']='rsl_rl.modules:GaussianDistribution'
    elif d['class_name']!='rsl_rl.modules:GaussianDistribution':raise ValueError('unsupported deterministic distribution')
    dummy=TensorDict({'policy':torch.zeros(1,465),'goal':torch.zeros(1,6)},batch_size=[1]);actor=MLPModel(dummy,agent['obs_groups'],'actor',29,**cfg).eval();actor.load_state_dict(state['actor_state_dict'],strict=True)
    if not actor.obs_normalization:raise ValueError('normalization-enabled actor required')
    return actor,env,agent,state

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--urdf',type=Path,required=True);p.add_argument('--ort-python',default=sys.executable);p.add_argument('--samples',type=int,default=512);a=p.parse_args()
    if a.output.exists():p.error('output exists; export immutable snapshots to new directories')
    if a.samples<8:p.error('samples >=8 required')
    torch.set_num_threads(1);torch.manual_seed(42);checkpoint=a.checkpoint.resolve();param_dir=checkpoint.parent/'params'
    actor,env,agent,state=load_actor(checkpoint);saved=state['goal_amp_v1']
    a.output.mkdir(parents=True);proto=contract(checkpoint,env,agent,a.urdf);proto['normalizer_epsilon']=actor.obs_normalizer.eps
    proto['training_task_reward_weights']=saved['settings']['task_reward_weights'];proto['training_style_weight']=saved['settings']['style_reward_weight'];proto['checkpoint_iteration']=int(state['iter'])
    proto['source_env_sha256']=sha(param_dir/'env.yaml');proto['source_agent_sha256']=sha(param_dir/'agent.yaml')
    # Capture deployment-like history sequences spanning all goal states, plus
    # normalizer-relative numeric probes. These are synthetic, not robot validation.
    rng=np.random.default_rng(42);builder=ObservationBuilder(proto['default_joint_pos'],proto['default_joint_vel']);vectors=[]
    for i in range(a.samples):
        if i%37==0:builder.reset()
        mode=(i//11)%3;q=np.array(proto['default_joint_pos'])+rng.normal(0,.2,29);dq=rng.normal(0,.5,29)
        vectors.append(builder.build(rng.normal(0,.3,3),np.array([0,0,-1])+rng.normal(0,.01,3),q,dq,mode,.01*(i%20),.01*(i%6),bool(i%2),proto['goal_cfg'],i*.02))
        builder.commit_action(rng.normal(0,.4,29))
    obs=torch.from_numpy(np.asarray(vectors,dtype=np.float32));mean=actor.obs_normalizer._mean;std=actor.obs_normalizer._std
    extra=mean+torch.randn(64,471)*(std+.01);obs=torch.cat([obs,extra,mean,torch.zeros(1,471)])
    for i in range(len(vectors),len(obs)):
        obs[i,465:468]=0;obs[i,465+i%3]=1;obs[i,468:470]=0;obs[i,470]=i%2
    if not torch.isfinite(obs).all():raise ValueError('nonfinite test vectors')
    with torch.no_grad():
        expected=actor(TensorDict({'policy':obs[:,:465],'goal':obs[:,465:]},batch_size=[len(obs)]))
        export=actor.as_onnx(False).eval();torch.testing.assert_close(export(obs),expected,atol=1e-6,rtol=1e-6)
    torch.onnx.export(export,(torch.zeros(1,471),),str(a.output/'policy.onnx'),input_names=['obs'],output_names=['actions'],opset_version=17,dynamo=False)
    import onnx
    model=onnx.load(str(a.output/'policy.onnx'));onnx.checker.check_model(model)
    proto['onnx_sha256']=sha(a.output/'policy.onnx');(a.output/'protocol.json').write_text(json.dumps(proto,ensure_ascii=False,indent=2)+'\n')
    np.savez(a.output/'normalization.npz',mean=mean.detach().numpy(),std=std.detach().numpy(),epsilon=np.array(actor.obs_normalizer.eps))
    np.savez(a.output/'parity_vectors.npz',obs=obs.numpy(),actions=expected.detach().numpy())
    # Portable observations as C++ reference constants, without a JSON dependency.
    header='#pragma once\n#include <array>\nnamespace x2_policy {\n'
    for name,key in [('q_default','default_joint_pos'),('dq_default','default_joint_vel')]:header+='inline constexpr std::array<float,29> '+name+' = {'+','.join(f'{x:.9e}f' for x in proto[key])+'};\n'
    (a.output/'defaults.hpp').write_text(header+'}\n')
    subprocess.run([a.ort_python,str(Path(__file__).with_name('verify_onnx.py')),str(a.output)],check=True)
    print('Export and parity PASS:',a.output.resolve())
if __name__=='__main__':main()
