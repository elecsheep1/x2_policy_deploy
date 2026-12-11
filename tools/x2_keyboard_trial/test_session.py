#!/usr/bin/env python3
"""Fake HAL + real SDK services + real keyboard/guardian processes. Localhost domain232."""
import os
TEST_DOMAIN=int(os.environ.get('X2_TEST_DOMAIN','232'));os.environ['ROS_DOMAIN_ID']=str(TEST_DOMAIN);os.environ['ROS_LOCALHOST_ONLY']='1';os.environ['PYTHONDONTWRITEBYTECODE']='1'
import argparse,json,math,pty,signal,subprocess,sys,time,csv
from pathlib import Path
import rclpy
from rclpy.node import Node
from aimdk_msgs.msg import JointStateArray,JointState,JointCommandArray,JointCommand
from aimdk_msgs.srv import GetSystemState,MigrateSystemState,GetMcAction
from keyboard_trial import CONFIG,GROUPS,LIMITS,Client,read_status,test_parameters
from aimdk_session import LATEST_QOS
ap=argparse.ArgumentParser();ap.add_argument('--output',required=True,type=Path);ap.add_argument('--console-only',action='store_true');ap.add_argument('--identify-only',action='store_true');ap.add_argument('--sweep-only',action='store_true');ap.add_argument('--chirp-only',action='store_true');ap.add_argument('--shoulder-only',action='store_true');a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=False)
rclpy.init(domain_id=TEST_DOMAIN);node=Node('fake_hal');mc=Node('fake_mc');phase='Business';moving_until=0.;pending=None;seq=0;paused=set();received=[];requests=[]
q={n:0. for ns in GROUPS.values() for n in ns}
for n in q:
 if 'hip_pitch' in n:q[n]=-.2
 if 'knee' in n:q[n]=.5
 if 'elbow' in n:q[n]=-1.2
 if 'shoulder_pitch' in n:q[n]=.4
q['head_pitch_joint']=.05;q['waist_pitch_joint']=-.1
seed={n:(q[n],float(50 if 'elbow' in n else 20),1.) for n in q}
mc_pubs={};state_pubs={g:node.create_publisher(JointStateArray,f'/aima/hal/joint/{g}/state',LATEST_QOS) for g in GROUPS};targets={};subs=[]
def commands(g,m):
 received.append((time.monotonic(),g,m));targets[g]=m
for g in GROUPS:subs.append(node.create_subscription(JointCommandArray,f'/aima/hal/joint/{g}/command',lambda m,g=g:commands(g,m),LATEST_QOS))
def start_mc():
 for g in GROUPS:mc_pubs[g]=mc.create_publisher(JointCommandArray,f'/aima/hal/joint/{g}/command',LATEST_QOS)
def stop_mc():
 for p in mc_pubs.values():mc.destroy_publisher(p)
 mc_pubs.clear()
start_mc()
def get_state(req,res):res.cur_state=phase;res.curr_status.value=2 if pending else 1;return res
def migrate(req,res):
 global pending,moving_until
 requests.append(req.state);pending=req.state;moving_until=time.monotonic()+.25;res.header.status.value=1;return res
def action(req,res):res.header.code=0;res.info.action_desc='STAND_DEFAULT';res.info.status.value=100;return res
services=[node.create_service(GetSystemState,'/aimdk_5Fmsgs/srv/GetSystemState',get_state),node.create_service(MigrateSystemState,'/aimdk_5Fmsgs/srv/MigrateSystemState',migrate),node.create_service(GetMcAction,'/aimdk_5Fmsgs/srv/GetMcAction',action)]
def tick():
 global seq,pending,phase
 if pending and time.monotonic()>=moving_until:
  if pending=='Develop_MC':
   stop_mc();phase='Develop_MC';seq=0;targets.clear();q['waist_pitch_joint']=.2
   if a.shoulder_only:q['right_shoulder_roll_joint']=.064714;q['left_shoulder_roll_joint']=-.064714
  else:
   if not mc_pubs:start_mc()
   phase='Business'
  pending=None
 if phase!='Develop_MC':seq+=1
 stamp=node.get_clock().now().to_msg()
 for g,names in GROUPS.items():
  if g in mc_pubs:
   m=JointCommandArray();m.header.stamp=stamp;m.header.sequence=seq
   for n in names:
    pos,kp,kd=seed[n];j=JointCommand();j.name=n;j.position=pos;j.stiffness=kp;j.damping=kd;m.joints.append(j)
   mc_pubs[g].publish(m)
  if g in paused:continue
  m=JointStateArray();m.header.stamp=stamp;m.header.sequence=seq
  commands=targets.get(g)
  for n in names:
   if commands:
    old=next((j for j in commands.joints if j.name==n),None)
    if old and old.stiffness>0:q[n]+=.2*(old.position-q[n])
   j=JointState();j.name=n;j.position=q[n];m.joints.append(j)
  state_pubs[g].publish(m)
timer=node.create_timer(.005,tick)
procs=[];logs=[];masters=[];sessions=[];beats={};last_beat={}
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  for proc,enabled in beats.items():
   if enabled and proc.poll() is None and time.monotonic()-last_beat.get(proc,0)>.08:
    try:proc.stdin.write(b'h');proc.stdin.flush();last_beat[proc]=time.monotonic()
    except OSError:pass
  rclpy.spin_once(node,timeout_sec=.002)
def wait(pred,seconds=10):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  spin(.02)
  if pred():return
 raise AssertionError('timeout: '+str([read_status(d) for d in sessions]))
def launch(name,recover=None,pipe=False):
 d=a.output/name
 cmd=[sys.executable,'-B',str(Path(__file__).with_name('keyboard_trial.py'))]
 if recover:cmd+=['--recover',str(recover)]
 else:cmd+=['--domain',str(TEST_DOMAIN),'--execute','--supported','--output',str(d)];sessions.append(d)
 master,slave=pty.openpty();masters.append(master)
 if pipe:cmd.append('--pipe')
 f=(a.output/(name+'.log')).open('w');logs.append(f)
 p=subprocess.Popen(cmd,stdin=subprocess.PIPE if pipe else slave,stdout=f,stderr=subprocess.STDOUT,env=os.environ.copy());os.close(slave);procs.append(p)
 if pipe:beats[p]=True
 return p,master,d
report={}
try:
 if a.shoulder_only:
  p,_,d=launch('shoulder',pipe=True);wait(lambda:read_status(d).get('phase')=='PREPARED')
  wait(lambda:'PREPARED baseline captured' in (a.output/'shoulder.log').read_text())
  p.stdin.write(b'@{"command":"takeover"}\n');p.stdin.flush();wait(lambda:read_status(d).get('phase')=='HOLD',22)
  effective=json.loads((d/'effective_baseline.json').read_text());assert effective['joints']['right_shoulder_roll_joint']['position']==-.05
  assert effective['joints']['left_shoulder_roll_joint']['position']==.05
  rows=list(csv.DictReader((d/'full_body.csv').open()));ramp=[r for r in rows if r['phase']=='RAMP'];assert ramp
  for n,initial,final in [('right_shoulder_roll_joint',.064714,-.05),('left_shoulder_roll_joint',-.064714,.05)]:
   vals=[float(r[n+'.command_position']) for r in ramp];times=[float(r['monotonic_s']) for r in ramp]
   assert abs(vals[0]-initial)<.001 and abs(vals[-1]-final)<.001
   direction=1 if final>initial else -1
   assert all(direction*(b-a)>-1e-10 for a,b in zip(vals,vals[1:]))
   assert max(abs((b-a)/(tb-ta)) for a,b,ta,tb in zip(vals,vals[1:],times,times[1:]))<=.0201
  for n,v in effective['joints'].items():
   if 'shoulder_roll_joint' not in n:assert v['position']==effective['initial_positions'][n]
  assert all(abs(q[n]-effective['joints'][n]['position'])<.001 for n in ['left_shoulder_roll_joint','right_shoulder_roll_joint'])
  p.stdin.write(b'r');p.stdin.flush();wait(lambda:p.poll() is not None,15);assert p.returncode==0
  report.update(passed=True,robot_connected=False,fake_hal_not_physics=True,small_excess_claimed=True,smooth_shoulder_only_ramp=True,peak_speed_bounded=True,native_mc_restored=True)
  print(json.dumps(report,indent=2));raise SystemExit(0)
 if a.sweep_only or a.chirp_only:
  p,_,d=launch('sweep',pipe=True);wait(lambda:read_status(d).get('phase')=='PREPARED')
  wait(lambda:'PREPARED baseline captured' in (a.output/'sweep.log').read_text())
  def command(value):p.stdin.write(('@'+json.dumps(value)+'\n').encode());p.stdin.flush()
  def ident():return read_status(d).get('identification',{})
  command(dict(command='sweep',value='elbows_chirp' if a.chirp_only else 'elbows'));wait(lambda:ident().get('sweep_name') is not None)
  name=ident()['sweep_name']
  chosen=[4,11] if a.chirp_only else [4]
  command(dict(command='select',value=chosen));wait(lambda:ident()['configuration']['selected']==chosen)
  if a.chirp_only:
   for k,v in [('fade_time',4.),('sweep_time',10.)]:
    command(dict(command='set',key=k,value=v));wait(lambda k=k,v=v:ident()['parameters']['4'][k]==v)
  else:
   command(dict(command='frequencies',value=[.5,.6]));wait(lambda:ident()['parameters']['4']['frequencies']==[.5,.6])
  command(dict(command='set',key='amplitude',value=.002));wait(lambda:ident()['parameters']['4']['amplitude']==.002)
  command(dict(command='plan'));wait(lambda:ident().get('plan') is not None)
  assert ident()['plan']['valid'] and ident()['plan']['trial_count']==2 and not read_status(d)['published_groups']
  command(dict(command='takeover'));wait(lambda:read_status(d).get('phase')=='HOLD',15)
  command(dict(command='batch',number='all' if a.chirp_only else 1))
  wait(lambda:(d/'batch_001/manifest.json').exists() and json.loads((d/'batch_001/manifest.json').read_text())['status']=='complete',50)
  for trial,freq in [('trial_001',.5),('trial_002',.6)]:
   wait(lambda trial=trial:(d/trial/'analysis.json').exists())
   meta=json.loads((d/trial/'settings.json').read_text())
   assert meta['gain_source']=='walk'
   if a.chirp_only:
    assert meta['profile']=='chirp';analysis=json.loads((d/trial/'analysis.json').read_text());assert analysis['chirp_response']['samples']>100 and 'single_frequency_fit' not in analysis
   else:assert meta['parameters']['frequency']==freq
   hold_seed=meta['all_hold_commands'][meta['joint_name']]
   assert meta['parameters']['kp']==hold_seed['stiffness'] and meta['parameters']['kd']==3.
   rows=list(csv.DictReader((d/trial/'full_body.csv').open()))
   assert rows and all(float(r[meta['joint_name']+'.command_kp'])==hold_seed['stiffness'] for r in rows)
   assert max(float(r[meta['joint_name']+'.command_kd']) for r in rows)==3.
  checkpoint=d.parent.parent/'sweeps'/(name+'.json');wait(lambda:checkpoint.exists() and len(json.loads(checkpoint.read_text())['completed_keys'])==2)
  command(dict(command='resume',name=name));spin(.5)
  command(dict(command='plan'));wait(lambda:(ident().get('plan') or {}).get('trial_count')==0)
  p.stdin.write(b'r');p.stdin.flush();wait(lambda:p.poll() is not None,15);assert p.returncode==0
  report.update(passed=True,robot_connected=False,fake_hal_not_physics=True,verified_walk_pd_applied=True,ordered_two_frequency_batch=True,checkpoint_resume_excludes_completed=True)
  print(json.dumps(report,indent=2));raise SystemExit(0)
 if a.identify_only:
  p,_,d=launch('identify',pipe=True);wait(lambda:read_status(d).get('phase')=='PREPARED')
  wait(lambda:'PREPARED baseline captured' in (a.output/'identify.log').read_text())
  def command(value):p.stdin.write(('@'+json.dumps(value)+'\n').encode());p.stdin.flush()
  def settings(index=4):return read_status(d).get('identification',{}).get('parameters',{}).get(str(index),{})
  command(dict(command='mode',value='identify'));wait(lambda:read_status(d).get('identification',{}).get('configuration',{}).get('mode')=='identify')
  command(dict(command='gains',value='manual'));wait(lambda:read_status(d)['identification']['gain_source']=='manual')
  command(dict(command='select',value=[4,11]));wait(lambda:len(read_status(d)['identification']['configuration']['selected'])==2)
  for key,value in [('amplitude',.002),('ramp_time',.5),('hold_time',.5),('settle_time',1.),('kp',35.)]:
   command(dict(command='set',key=key,value=value));wait(lambda key=key,value=value:settings().get(key)==value)
  command(dict(command='plan'));wait(lambda:read_status(d)['identification'].get('plan') is not None)
  assert read_status(d)['identification']['plan']['valid'] and not read_status(d)['published_groups']
  report['plan_before_takeover_no_commands']=True
  config_name='identify_test_'+str(time.monotonic_ns());config_path=d.parent.parent/'configs'/(config_name+'.json')
  command(dict(command='save',name=config_name));wait(config_path.exists)
  command(dict(command='set',key='amplitude',value=.003));wait(lambda:settings().get('amplitude')==.003)
  command(dict(command='load',name=config_name));wait(lambda:settings().get('amplitude')==.002)
  report['terminal_config_save_load_round_trip']=True
  command(dict(command='takeover'));wait(lambda:read_status(d).get('phase')=='HOLD',15)
  command(dict(command='batch',number=1));wait(lambda:read_status(d).get('phase')=='TRIAL')
  wait(lambda:(d/'batch_001/manifest.json').exists() and json.loads((d/'batch_001/manifest.json').read_text())['status']=='complete',40)
  manifest=json.loads((d/'batch_001/manifest.json').read_text());assert [x['joint_index'] for x in manifest['trials']]==[4,11]
  for trial in ('trial_001','trial_002'):
   wait(lambda trial=trial:(d/trial/'analysis.json').exists())
   meta=json.loads((d/trial/'settings.json').read_text());assert meta['mode']=='identify' and meta['profile']=='static'
   with (d/trial/'full_body.csv').open() as f:body=[r for r in csv.DictReader(f) if r['phase']=='TRIAL']
   assert body and all(n+'.command_velocity' in body[0] and n+'.measurement_stamp_ns' in body[0] and n+'.publish_after_ns' in body[0] for names in GROUPS.values() for n in names)
   for r in body:
    for n,v in meta['all_hold_commands'].items():
     if n!=meta['joint_name']:assert abs(float(r[n+'.command_position'])-v['position'])<1e-9 and float(r[n+'.command_kp'])==v['stiffness']
   report['full31_feedback_actual_commands_and_other30_held']=True
  report['two_joint_static_batch_and_analyses']=True
  command(dict(command='configure',settings=dict(joint=4)));wait(lambda:read_status(d).get('selected_joint_index')==4)
  command(dict(command='profile',value='dynamic'));wait(lambda:settings().get('profile')=='dynamic')
  for key,value in [('frequency',.5),('cycles',1)]:
   command(dict(command='set',key=key,value=value));wait(lambda key=key,value=value:settings().get(key)==value)
  command(dict(command='run'));wait(lambda:(d/'trial_003/settings.json').exists())
  wait(lambda:(d/'trial_003/analysis.json').exists(),20)
  analysis=json.loads((d/'trial_003/analysis.json').read_text());assert analysis['profile']=='dynamic' and analysis['single_frequency_fit']['status']=='insufficient_constant_cycles' and analysis['whole_dynamic_fit']['input'] is not None
  report['dynamic_run_and_frequency_fit']=True
  p.stdin.write(b'r');p.stdin.flush();wait(lambda:p.poll() is not None,15);assert p.returncode==0
  report['passed']=True;report['robot_connected']=False;report['fake_hal_not_physics']=True
  print(json.dumps(report,indent=2));raise SystemExit(0)
 if a.console_only:
  p,_,d=launch('console',pipe=True);wait(lambda:read_status(d).get('phase')=='PREPARED')
  wait(lambda:'PREPARED baseline captured' in (a.output/'console.log').read_text())
  def command(value):p.stdin.write(('@'+json.dumps(value)+'\n').encode());p.stdin.flush()
  command(dict(command='configure',settings=dict(joint=11,test_kp=45.,test_kd=1.5,offset_rad=-.01)))
  wait(lambda:read_status(d).get('selected_joint')=='right_elbow_joint')
  assert read_status(d)['test_settings']['test_kp']==45
  command(dict(command='configure',settings=dict(test_kp=float('nan'))));spin(.3)
  assert read_status(d)['phase']=='PREPARED' and read_status(d)['test_settings']['test_kp']==45
  report['invalid_settings_rejected_without_motion']=True
  command(dict(command='takeover'));wait(lambda:read_status(d).get('phase')=='HOLD',15)
  command(dict(command='run'));wait(lambda:read_status(d).get('phase')=='TRIAL')
  command(dict(command='configure',settings=dict(joint=4)));spin(.2)
  assert read_status(d)['selected_joint']=='right_elbow_joint' and read_status(d)['phase']=='TRIAL'
  wait(lambda:read_status(d).get('phase')=='COMPLETE',27)
  wait(lambda:(d/'trial_001/analysis.json').exists())
  meta=json.loads((d/'trial_001/settings.json').read_text());assert meta['joint_index']==11 and meta['joint_name']=='right_elbow_joint' and meta['test_kp']==45.
  trial=list(csv.DictReader((d/'trial_001/trace.csv').open()));active=[r for r in trial if r['phase']=='TRIAL']
  assert abs(min(float(r['target']) for r in active)-(meta['baseline']['position']-.01))<1e-6
  peak=[r for r in active if abs(float(r['target'])-(meta['baseline']['position']-.01))<1e-6]
  assert peak and all(float(r['kp'])==45 and float(r['kd'])==1.5 for r in peak)
  report['joint_index_pd_signed_target_and_records']=True
  command(dict(command='configure',settings=dict(joint=4,test_kp=40.,test_kd=2.,offset_rad=.01)))
  wait(lambda:read_status(d).get('selected_joint')=='left_elbow_joint')
  command(dict(command='run'));wait(lambda:(d/'trial_002/settings.json').exists())
  meta2=json.loads((d/'trial_002/settings.json').read_text());assert meta2['joint_index']==4
  report['second_trial_has_separate_settings_and_trace']=True
  p.stdin.write(b'r');p.stdin.flush();wait(lambda:p.poll() is not None,15);assert p.returncode==0
  report['passed']=True;report['robot_connected']=False
  print(json.dumps(report,indent=2));raise SystemExit(0)
 for t in [0,1,3,5,7,9,12,14,16,19,20,22,23]:
  offset,kp,kd=test_parameters(t,(50.,1.));assert 0<=offset<=.0200001 and 40<=kp<=50 and 1<=kd<=2
 report['bounded_gain_and_trajectory_schedule']=True
 p,key,d=launch('normal');wait(lambda:read_status(d).get('phase')=='PREPARED')
 assert not read_status(d)['published_groups'];assert requests==[]
 report['no_migration_or_output_before_enter']=True
 wait(lambda:'PREPARED baseline captured' in (a.output/(d.name+'.log')).read_text());os.write(key,b'\n');wait(lambda:read_status(d).get('phase')=='HOLD',15)
 report['develop_mc_takeover_and_fresh_ramp']=True
 report['constant_command_sequence_with_advancing_stamps_accepted']=True
 report['migration_sequence_reset_resynchronized']=read_status(d)['state_epoch']==1
 assert report['migration_sequence_reset_resynchronized']
 assert requests==['Develop_MC'];os.write(key,b'\n')
 wait(lambda:read_status(d).get('phase')=='COMPLETE',27)
 report['keyboard_trial_completed']=True
 rows=list(csv.DictReader((d/'trace.csv').open()));trial=[r for r in rows if r['phase']=='TRIAL']
 ramp=[r for r in rows if r['phase']=='RAMP'];assert ramp and all(float(r['kp'])==50. and float(r['kd'])==1. for r in ramp)
 report['startup_preserves_captured_gains_without_zero_kp_window']=True
 assert max(float(r['target']) for r in trial)-min(float(r['target']) for r in trial)>.019
 effective=json.loads((d/'effective_baseline.json').read_text())['joints']
 assert abs(effective['waist_pitch_joint']['position']-.2)<1e-9
 assert abs(json.loads((d/'baseline.json').read_text())['waist_pitch_joint']['position']+.1)<1e-9
 report['waist_holds_measured_pose_despite_old_goal_delta_over_025']=True
 # Other joints preserve the effective baseline (fresh waist hold, original MC elsewhere).
 start=min(float(r['monotonic_s']) for r in trial);finish=max(float(r['monotonic_s']) for r in trial)
 for t,g,m in received:
  if start<t<finish and any(j.stiffness>0 for j in m.joints):
   for j in m.joints:
    if j.name!=CONFIG['target_joint']:
     v=effective[j.name];assert abs(j.position-v['position'])<1e-9 and j.stiffness==v['stiffness'] and j.damping==v['damping']
 report['other_30_effective_targets_and_gains_preserved_during_trial']=True
 os.write(key,b'r');wait(lambda:p.poll() is not None,15);assert p.returncode==0
 assert (d/'recovery.json').exists() and phase=='Business';report['ready_business_restore_verified']=True
 p,key,d=launch('kill');wait(lambda:read_status(d).get('phase')=='PREPARED');wait(lambda:'PREPARED baseline captured' in (a.output/(d.name+'.log')).read_text());os.write(key,b'\n');wait(lambda:read_status(d).get('phase')=='HOLD',15)
 killed=time.monotonic();p.kill();p.wait(timeout=5);wait(lambda:read_status(d).get('phase')=='DAMPED',3)
 report['controller_sigkill_to_damping_observed_s']=time.monotonic()-killed
 assert read_status(d)['published_groups'];spin(.1)
 assert all(all(j.stiffness==0 and j.damping==CONFIG['fallback_kd'] for j in targets[g].joints) for g in GROUPS)
 report['sigkill_all_31_damping_commands_observed']=True
 rp,rkey,_=launch('recover_kill',recover=d);wait(lambda:rp.poll() is not None or 'Enter:' in (a.output/'recover_kill.log').read_text(),5)
 os.write(rkey,b'r');wait(lambda:rp.poll() is not None,15);assert rp.returncode==0 and phase=='Business'
 report['independent_guardian_survived_and_recovery_client_worked']=True
 p,key,d=launch('outage');wait(lambda:read_status(d).get('phase')=='PREPARED');wait(lambda:'PREPARED baseline captured' in (a.output/(d.name+'.log')).read_text());os.write(key,b'\n');wait(lambda:read_status(d).get('phase')=='HOLD',15)
 paused.add('head');wait(lambda:read_status(d).get('phase')=='DAMPED',3);paused.clear();spin(.2)
 assert read_status(d)['phase']=='DAMPED';report['head_outage_latched_full_body_damping']=True
 os.write(key,b'r');wait(lambda:p.poll() is not None,15);assert p.returncode==0
 p,_,d=launch('pipe_loss',pipe=True);wait(lambda:read_status(d).get('phase')=='PREPARED');wait(lambda:'PREPARED baseline captured' in (a.output/'pipe_loss.log').read_text())
 p.stdin.write(b'\n');p.stdin.flush();wait(lambda:read_status(d).get('phase')=='HOLD',15)
 beats[p]=False;cut=time.monotonic();wait(lambda:read_status(d).get('phase')=='DAMPED',3)
 report['operator_heartbeat_loss_to_damping_observed_s']=time.monotonic()-cut
 spin(.1);assert all(all(j.stiffness==0 and j.damping==CONFIG['fallback_kd'] for j in targets[g].joints) for g in GROUPS)
 p.stdin.write(b'r');p.stdin.flush();wait(lambda:p.poll() is not None,15);assert p.returncode==0
 report['pipe_keyboard_and_heartbeat_restore_verified']=True
 report['passed']=True;report['robot_connected']=False;report['fake_hal_not_physics']=True
 print(json.dumps(report,indent=2))
finally:
 for d in sessions:
  if (d/'token').exists():
   try:
    c=Client(d);c.send('damp');spin(.6)
    c.send('detach');spin(.2);c.send('shutdown');spin(.1)
   except (OSError,ValueError):pass
 for p in procs:
  if p.poll() is None:p.terminate()
 for p in procs:
  try:p.wait(timeout=3)
  except subprocess.TimeoutExpired:p.kill();p.wait(timeout=3)
 for f in logs:f.close()
 for fd in masters:os.close(fd)
 node.destroy_node();mc.destroy_node();rclpy.shutdown()
 (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
