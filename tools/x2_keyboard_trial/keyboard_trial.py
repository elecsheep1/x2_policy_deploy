#!/usr/bin/env python3
"""Supported X2 keyboard trial. Default preview, explicit --robot --execute --supported.
Independent guardian owns all HAL publishers. No learned policy, no SDK modifications.
"""
from __future__ import annotations
import argparse,copy,csv,json,math,os,select,signal,socket,subprocess,sys,termios,time,tty,uuid,queue,threading,hashlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from aimdk_msgs.msg import JointStateArray,JointCommandArray,JointCommand
from aimdk_session import Latest,SystemMode,LATEST_QOS
from identification import startup_hold_position,SHOULDER_ROLL_STARTUP,SESSION_LIMIT_S,IdentifyEngine,analyze_identification,summarize_batch,format_status,format_plan,format_result
CONFIG=json.loads((Path(__file__).parent/'config.json').read_text())
GROUPS=CONFIG['groups'];LIMITS=CONFIG['limits'];TARGET=CONFIG['target_joint']
JOINTS=[n for names in GROUPS.values() for n in names]

TRACE_HEADER=['monotonic_s','phase','q','dq','effort','target','kp','kd','max_state_age_s','stage','trial_elapsed_s','planned_velocity','planned_acceleration']
BODY_FIELDS=['position','velocity','effort','error_code','source_stamp_ns','measurement_stamp_ns','take_steady_ns','source_sequence','command_position','command_velocity','command_effort','command_kp','command_kd','publish_before_ns','publish_after_ns','command_stamp_ns','command_sequence']
BODY_HEADER=['monotonic_s','wall_ns','phase','stage','trial_id','selected_joint']+[n+'.'+field for n in JOINTS for field in BODY_FIELDS]
RUNTIME_ID=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
LIMITS_ID=hashlib.sha256(json.dumps(LIMITS,sort_keys=True).encode()).hexdigest()

def atomic_json(path,value):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value,indent=2)+'\n');tmp.replace(path)
def read_status(directory):
    try:return json.loads((directory/'status.json').read_text())
    except (OSError,ValueError):return {}
def smooth(z):
    z=max(0.,min(1.,z));return z*z*z*(10-15*z+6*z*z)
def test_parameters(t,original,settings=None):
    settings=settings or CONFIG
    kp0,kd0=original
    if t<3:
        z=smooth(t/3);return 0.,kp0+(settings['test_kp']-kp0)*z,kd0+(settings['test_kd']-kd0)*z
    if t<19:
        x=0.
        if 5<t<9:x=smooth((t-5)/4)
        elif 9<=t<=12:x=1.
        elif 12<t<16:x=smooth((16-t)/4)
        return settings['offset_rad']*x,settings['test_kp'],settings['test_kd']
    z=smooth((t-19)/3)
    return 0.,settings['test_kp']+(kp0-settings['test_kp'])*z,settings['test_kd']+(kd0-settings['test_kd'])*z

def init_ros(domain,robot,name):
    os.environ['ROS_LOCALHOST_ONLY']='0' if robot else '1'
    rclpy.init(domain_id=domain,signal_handler_options=SignalHandlerOptions.NO)
    return Node(name,enable_rosout=False,start_parameter_services=False)

class AsyncRecorder:
    """Single ordered writer. The control thread only enqueues bounded snapshots."""
    def __init__(self,capacity=2048,write_hook=None):
        self.queue=queue.Queue(capacity);self.error=None;self.files={};self.write_hook=write_hook
        self.metrics=dict(written=0,max_write_ms=0.,last_write_ms=0.,max_queue=0)
        self.thread=threading.Thread(target=self._run,name='x2_log_writer',daemon=True);self.thread.start()
    def submit(self,kind,path,data=None):
        if self.error:raise OSError(self.error)
        try:self.queue.put_nowait((kind,Path(path),data))
        except queue.Full:
            self.error='recorder queue full';raise OSError(self.error)
        self.metrics['max_queue']=max(self.metrics['max_queue'],self.queue.qsize())
    def _run(self):
        try:
            while True:
                item=self.queue.get()
                try:
                    if item is None:break
                    kind,path,data=item;t=time.monotonic()
                    if self.write_hook:self.write_hook(kind,path,data)
                    path.parent.mkdir(parents=True,exist_ok=True)
                    if kind=='json':
                        # Flush preceding rows before exposing COMPLETE status to readers.
                        for f,w in self.files.values():f.flush()
                        atomic_json(path,data)
                    elif kind=='csv':
                        if path not in self.files:
                            f=path.open('w');self.files[path]=(f,csv.writer(f))
                        self.files[path][1].writerow(data)
                    elif kind=='close' and path in self.files:
                        f,w=self.files.pop(path);f.close()
                    elapsed=(time.monotonic()-t)*1000
                    self.metrics['written']+=1;self.metrics['last_write_ms']=elapsed
                    self.metrics['max_write_ms']=max(self.metrics['max_write_ms'],elapsed)
                finally:self.queue.task_done()
        except Exception as exc:self.error=f'{type(exc).__name__}: {exc}'
        finally:
            for f,w in self.files.values():
                try:f.close()
                except OSError:pass
    def close(self,timeout=5):
        deadline=time.monotonic()+timeout
        while self.thread.is_alive():
            try:self.queue.put_nowait(None);break
            except queue.Full:
                if time.monotonic()>=deadline:self.error=self.error or 'recorder shutdown timeout';return
                time.sleep(.01)
        self.thread.join(max(0.,deadline-time.monotonic()))
        if self.thread.is_alive():self.error=self.error or 'recorder shutdown timeout'

class Guardian:
    def __init__(self,args):
        self.args=args;self.dir=args.output;self.token=(self.dir/'token').read_text();self.phase='OBSERVING';self.reason='';self.pubs={}
        self.node=init_ros(args.domain,args.robot,'x2_keyboard_guard_'+self.token[:8])
        self.states={g:Latest(self.node,JointStateArray,f'/aima/hal/joint/{g}/state') for g in GROUPS}
        self.commands={g:Latest(self.node,JointCommandArray,f'/aima/hal/joint/{g}/command') for g in GROUPS}
        self.stamps={};self.source_age={};self.state_errors={};self.progress={};self.state_epoch=0;self.valid={};self.ack=0;self.seq={};self.advance={};self.data={};self.seed={};self.initial={};self.last_tick=0.;self.last_client_sequence=-1
        self.started=0.;self.test_at=None;self.last_status=0.;self.last_trace=0.;self.count=0;self.max_gap=0.;self.last_publish=None;self.damped_at=None
        self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM);self.sock.bind(json.loads((self.dir/'session.json').read_text())['socket_path']);self.sock.setblocking(False)
        self.recorder=AsyncRecorder();self.stage_timings={};self.last_loop_start=None;self.last_timing_log=0.
        self.recorder.submit('csv',self.dir/'trace.csv',TRACE_HEADER)
        self.recorder.submit('csv',self.dir/'full_body.csv',BODY_HEADER)
        self.recorder.submit('csv',self.dir/'timing.csv',['monotonic_s','loop_gap_ms','poll_ms','receive_ms','send_ms','status_ms','work_ms','writer_queue','writer_max_ms'])
        self.target=TARGET;self.settings={k:CONFIG[k] for k in ('test_kp','test_kd','offset_rad')};self.trial_count=0;self.trial_path=None;self.stop=False;self.completed=False;self.last_targets={};self.last_gains={}
        self.last_commands={};self.publish_times={};self.ident=IdentifyEngine(self,JOINTS,LIMITS,GROUPS);self.current_stage='holding';self.planned_velocity=0.;self.planned_acceleration=0.
        sdk=Path('/home/agi/aimdk/version');self.runtime_info=dict(runtime_sha256=RUNTIME_ID,identification_sha256=hashlib.sha256(Path(__file__).with_name('identification.py').read_bytes()).hexdigest(),model_limits_sha256=LIMITS_ID,sdk_version=sdk.read_text().strip() if sdk.exists() else 'unavailable',robot=args.robot,source_time_semantics='header.stamp is message timestamp; measurement timestamp may be zero',take_time_semantics='application take time, not kernel packet arrival')
    def poll(self):
        now=time.monotonic()
        for g,s in self.states.items():
            if not s.poll():continue
            m=s.msg;self.valid[g]=False
            if [j.name for j in m.joints]!=GROUPS[g] or m.state.value or any(j.error_code for j in m.joints):raise ValueError(g+': invalid state identity/error')
            for j in m.joints:
                if not all(math.isfinite(getattr(j,k)) for k in ['position','velocity','effort']):raise ValueError(j.name+': nonfinite state')
                lo,hi=LIMITS[j.name]
                if not lo-.1<=j.position<=hi+.1:raise ValueError(j.name+': feedback exceeds model observation margin')
                if abs(j.velocity)>3.:raise ValueError(j.name+': velocity >3rad/s')
            # On this X2, feedback sequence follows the command stream and stops
            # advancing when MC exits. It is diagnostic, not a sample freshness clock.
            stamp=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
            if stamp<=0 or not 0<=m.header.stamp.nanosec<1_000_000_000:raise ValueError(g+': invalid source timestamp')
            age=(self.node.get_clock().now().nanoseconds-stamp)/1e9
            self.source_age[g]=age
            if not -.05<=age<=CONFIG['state_timeout_s']:raise ValueError(g+': source timestamp stale or clock offset exceeds allowance')
            if g in self.stamps:
                if stamp<self.stamps[g]:raise ValueError(g+': source timestamp regressed')
                if stamp>self.stamps[g]:
                    self.advance[g]=now;self.progress[g]=self.progress.get(g,0)+1
            else:self.advance[g]=now;self.progress[g]=0
            self.stamps[g]=stamp
            self.valid[g]=True;self.seq[g]=int(m.header.sequence);self.data.update({j.name:(j.position,j.velocity,j.effort) for j in m.joints})
        for g,c in self.commands.items():c.poll()
    def fresh(self):
        return all(self.valid.get(g,False) and self.progress.get(g,0)>=2 and s.count and s.age<CONFIG['state_timeout_s'] and time.monotonic()-self.advance.get(g,0)<CONFIG['state_timeout_s'] for g,s in self.states.items())
    def resync(self):
        # Only an unclaimed observer may establish a new sequence epoch.
        if self.phase!='PREPARED' or self.pubs:raise ValueError('resync requires PREPARED with no publishers')
        if any(self.graph().values()):raise ValueError('resync requires all native publishers exited')
        for s in self.states.values():self.node.destroy_subscription(s._sub)
        self.states={g:Latest(self.node,JointStateArray,f'/aima/hal/joint/{g}/state') for g in GROUPS}
        self.valid={};self.seq={};self.stamps={};self.source_age={};self.advance={};self.data={};self.progress={};self.state_errors={};self.state_epoch+=1
        self.reason='new pre-claim timestamp epoch; waiting for advancing source timestamps'
    def graph(self):
        return {g:[p.node_name for p in self.node.get_publishers_info_by_topic(f'/aima/hal/joint/{g}/command')] for g in GROUPS}
    def prepare(self):
        if self.phase not in ('OBSERVING','PREPARED'):raise ValueError('cannot prepare in '+self.phase)
        if not self.fresh():raise ValueError('fresh complete 31-joint state required')
        graph=self.graph();seed={}
        for g,c in self.commands.items():
            if len(graph[g])!=1 or not graph[g][0].startswith(('mc_ros2_node','fake_mc')):raise ValueError(g+': expected sole official MC publisher')
            if not c.count or c.age>.1 or [j.name for j in c.msg.joints]!=GROUPS[g]:raise ValueError(g+': fresh full MC command required')
            for j in c.msg.joints:
                fields=['position','velocity','effort','stiffness','damping']
                if not all(math.isfinite(getattr(j,k)) for k in fields):raise ValueError('nonfinite MC baseline')
                lo,hi=LIMITS[j.name]
                if not lo<=j.position<=hi or not 0<=j.stiffness<=500 or not 0<=j.damping<=20:raise ValueError(j.name+': baseline bounds/gains')
                if abs(j.velocity)>1e-4 or abs(j.effort)>1e-4:raise ValueError(j.name+': only static zero-feedforward baseline supported')
                seed[j.name]={k:float(getattr(j,k)) for k in fields}
        self.seed=seed;self.recorder.submit('json',self.dir/'baseline.json',seed);self.phase='PREPARED';self.reason='baseline captured; no HAL publisher created'
    def claim(self):
        if self.phase!='PREPARED' or not self.fresh():raise ValueError('claim needs PREPARED and refreshed state')
        if any(self.graph().values()):raise ValueError('HAL publishers have not all exited')
        effective=copy.deepcopy(self.seed);issues=[]
        for name,v in effective.items():
            measured=self.data[name][0];lo,hi=LIMITS[name]
            try:v['position']=startup_hold_position(name,measured,(lo,hi))
            except ValueError as exc:issues.append(str(exc))
        if issues:
            self.recorder.submit('json',self.dir/'claim_rejected.json',dict(reason='measured pose/trajectory limits',issues=issues,positions={n:self.data[n][0] for n in effective}))
            raise ValueError('; '.join(issues))
        self.initial={n:self.data[n][0] for n in effective}
        self.recorder.submit('json',self.dir/'effective_baseline.json',dict(hold_policy='fresh_measured_hold_with_outward_shoulder_roll_ramp',shoulder_roll_startup=dict(targets={n:effective[n]['position'] for n in SHOULDER_ROLL_STARTUP},max_initial_boundary_excess_rad=.01,max_correction_rad=.15,max_speed_rad_s=.02),joints=effective,initial_positions=self.initial))
        self.seed=effective
        distance=max(abs(self.initial[n]-self.seed[n]['position']) for n in self.seed)
        self.ramp_duration=max(CONFIG['startup_min_duration_s'],distance/min(CONFIG['startup_speed_rad_s'],.02)*1.875)
        # Publishers are constructed only after exclusivity and fresh-state validation.
        try:
            for g in GROUPS:self.pubs[g]=self.node.create_publisher(JointCommandArray,f'/aima/hal/joint/{g}/command',LATEST_QOS)
        except BaseException:
            for p in self.pubs.values():self.node.destroy_publisher(p)
            self.pubs={};raise
        self.started=time.monotonic();self.last_tick=self.started;self.phase='RAMP';self.reason='双肩roll平滑向外调整并保持，其余29关节保持实测姿态；原PD不变'
    def configure(self,m):
        if hasattr(self,'ident') and self.ident.batch_active:raise ValueError('batch configuration is frozen until completion')
        if hasattr(self,'ident') and self.ident.mode=='identify' and self.ident.gain_source!='manual' and not self.ident.applying_config and any(k in m for k in ('test_kp','test_kd')):raise ValueError('official PD locked; use gains manual before custom PD')
        if self.phase not in ('PREPARED','HOLD','COMPLETE'):raise ValueError('settings require PREPARED/HOLD/COMPLETE')
        index=m.get('joint',JOINTS.index(self.target)+1)
        if type(index) is not int or not 1<=index<=len(JOINTS):raise ValueError('joint must be 1..31')
        defaults=dict(self.settings)
        if JOINTS[index-1]!=self.target and JOINTS[index-1] in self.seed:
            defaults['test_kp']=self.seed[JOINTS[index-1]]['stiffness'];defaults['test_kd']=self.seed[JOINTS[index-1]]['damping']
        values={k:float(m.get(k,defaults[k])) for k in defaults}
        if not all(math.isfinite(x) for x in values.values()):raise ValueError('PD/offset must be finite')
        if not 0<=values['test_kp']<=500 or not 0<=values['test_kd']<=20:raise ValueError('Kp must be 0..500; Kd 0..20')
        if not 0<abs(values['offset_rad'])<=.02:raise ValueError('offset magnitude must be >0 and <=0.02rad')
        name=JOINTS[index-1]
        if self.phase in ('HOLD','COMPLETE'):
            lo,hi=LIMITS[name];start=self.seed[name]['position'];end=start+values['offset_rad']
            if not lo+.05<min(start,end) or not max(start,end)<hi-.05:raise ValueError(name+': trial lacks 0.05rad limit clearance')
        self.target=name;self.settings=values;self.reason='settings accepted; run required to start test'
        if hasattr(self,'ident'):self.ident.remember_pd(index,values,m)
    def begin_trial(self):
        if self.ident.mode=='identify':self.ident.start();return
        if self.phase not in ('HOLD','COMPLETE'):raise ValueError('run requires HOLD/COMPLETE')
        self.configure({});self.ident.active_wave=None;self.open_trial(dict(mode='pd',duration_s=22.))
    def open_trial(self,extra):
        if self.trial_path:
            self.recorder.submit('close',self.trial_path/'trace.csv');self.recorder.submit('close',self.trial_path/'full_body.csv')
        self.trial_count+=1;self.trial_path=self.dir/f'trial_{self.trial_count:03d}'
        meta=dict(joint_index=JOINTS.index(self.target)+1,joint_name=self.target,**self.settings,baseline=dict(self.seed[self.target]),all_hold_commands=copy.deepcopy(self.seed),started_wall_ns=time.time_ns(),execute=True,support='fully_weight_bearing_hoist',runtime=self.runtime_info,**{k:v for k,v in extra.items() if k!='support'})
        self.recorder.submit('json',self.trial_path/'settings.json',meta)
        self.recorder.submit('csv',self.trial_path/'trace.csv',TRACE_HEADER);self.recorder.submit('csv',self.trial_path/'full_body.csv',BODY_HEADER)
        self.test_at=time.monotonic();self.phase='TRIAL';self.completed=False;self.reason=f'{extra["mode"]}: {JOINTS.index(self.target)+1} {self.target}; Kp/Kd {self.settings["test_kp"]}/{self.settings["test_kd"]}'
    def record_full_body(self,now):
        row=[now,time.time_ns(),self.phase,self.current_stage,self.trial_count,self.target]
        for group,names in GROUPS.items():
            state=self.states[group];message=state.msg;stamp=message.header.stamp;meas=message.header.meas_stamp
            source_stamp=int(stamp.sec)*10**9+int(stamp.nanosec);meas_stamp=int(meas.sec)*10**9+int(meas.nanosec)
            actual={j.name:j for j in message.joints};pub=self.publish_times[group]
            for name in names:
                j=actual[name];cmd=self.last_commands[name]
                row.extend([j.position,j.velocity,j.effort,j.error_code,source_stamp,meas_stamp,int(state.received_at*10**9),message.header.sequence,*cmd,pub['before_ns'],pub['after_ns'],pub['stamp_ns'],pub['sequence']])
        self.recorder.submit('csv',self.dir/'full_body.csv',row)
        if self.trial_path and self.phase in ('TRIAL','COMPLETE','DAMPED'):self.recorder.submit('csv',self.trial_path/'full_body.csv',row)
    def damp(self,reason):
        # Telemetry failures must never prevent entering the damping state.
        if self.pubs:
            if self.phase!='DAMPED':self.damped_at=time.monotonic()
            self.phase='DAMPED';self.reason=reason
        elif self.phase not in ('DETACHED','CONFLICT'):self.reason=reason
        if hasattr(self,'ident'):
            try:self.ident.abort(reason)
            except OSError:self.reason+='; batch snapshot unavailable'
    def detach(self):
        if self.phase=='CONFLICT':self.phase='DETACHED';return
        if self.phase=='DETACHED':return
        if self.phase!='DAMPED' or self.damped_at is None or time.monotonic()-self.damped_at<.5:raise ValueError('damp for >=0.5s before releasing publishers')
        for p in self.pubs.values():self.node.destroy_publisher(p)
        self.pubs={};self.phase='DETACHED';self.reason='private guardian HAL publishers destroyed; Ready may now be requested'
    def receive(self):
        for _ in range(32):
            try:raw=self.sock.recv(196608)
            except BlockingIOError:return
            try:
                m=json.loads(raw)
                if m.get('token')!=self.token:continue
                op=m.get('op')
                if op!='tick':self.ack=int(m.get('seq',0))
                if op=='tick':
                    now=time.monotonic();seq=m.get('seq');stamp=m.get('sent')
                    if isinstance(seq,int) and seq>self.last_client_sequence and isinstance(stamp,(int,float)) and 0<=now-stamp<.15:
                        self.last_client_sequence=seq;self.last_tick=now
                elif op=='prepare':self.prepare()
                elif op=='resync':self.resync()
                elif op=='claim':self.claim()
                elif op=='configure':self.configure(m)
                elif op=='trial':self.begin_trial()
                elif op=='identify_config':self.ident.configure(m)
                elif op=='identify_plan':self.ident.plan()
                elif op=='identify_batch':self.ident.start(m.get('number',1))
                elif op=='damp':self.damp('keyboard/operator stop')
                elif op=='detach':self.detach()
                elif op=='shutdown' and not self.pubs:self.stop=True
            except Exception as e:
                if isinstance(e,OSError) or op not in ('configure','trial','identify_config','identify_plan','identify_batch'):self.damp(str(e))
                self.reason='REJECTED: '+str(e)
    def send(self):
        if not self.pubs:return
        now=time.monotonic();damped=self.phase=='DAMPED'
        if self.last_publish is not None:
            gap=now-self.last_publish;self.max_gap=max(self.max_gap,gap)
            if gap>.1:
                first=self.phase!='DAMPED'
                self.damp('guardian scheduling gap >100ms');damped=True
                if first:
                    try:self.recorder.submit('json',self.dir/'fault_timing.json',dict(monotonic_s=now,publish_gap_ms=gap*1000,previous_loop_timings_ms=dict(getattr(self,'previous_loop_timings',{})),current_completed_stages_ms={k:self.stage_timings.get(k) for k in ('poll_ms','receive_ms')},writer_metrics=dict(self.recorder.metrics),writer_queue=self.recorder.queue.qsize()))
                    except OSError:pass
        self.last_publish=now
        if not damped:
            if now-self.last_tick>CONFIG['controller_timeout_s']:self.damp('controller heartbeat timeout');damped=True
            elif not self.fresh():self.damp('state receive/source timestamp timeout');damped=True
            elif now-self.started>getattr(self,'session_limit_s',SESSION_LIMIT_S):self.damp('bounded session deadline');damped=True
            else:
                moved={n:self.data[n][0]-self.initial[n] for n in self.initial}
                exceeded={n:d for n,d in moved.items() if abs(d)>.35}
                if exceeded:
                    name=max(exceeded,key=lambda n:abs(exceeded[n]))
                    reason=f'{name}: feedback displacement {exceeded[name]:+.6f}rad >0.35rad'
                    self.damp(reason);damped=True
                    evidence=dict(monotonic_s=now,reason=reason,exceeded=exceeded,joints={n:dict(initial=self.initial[n],position=self.data[n][0],velocity=self.data[n][1],effort=self.data[n][2],displacement=moved[n],last_target=self.last_targets.get(n),last_gains=self.last_gains.get(n)) for n in self.initial})
                    try:self.recorder.submit('json',self.dir/'fault_displacement.json',evidence)
                    except OSError:self.reason=reason+'; fault snapshot write failed'
        graph_started=time.monotonic();graph=self.graph();self.stage_timings['graph_ms']=(time.monotonic()-graph_started)*1000
        if any(any(name!=self.node.get_name() for name in pubs) for pubs in graph.values()):
            for p in self.pubs.values():self.node.destroy_publisher(p)
            self.pubs={};self.phase='CONFLICT';self.reason='another HAL publisher appeared; own outputs stopped'
            try:self.ident.abort(self.reason)
            except OSError:pass
            return
        self.count+=1
        z=smooth((now-self.started)/self.ramp_duration)
        if not damped and self.phase=='RAMP' and now-self.started>=self.ramp_duration:
            outside=[n for n in SHOULDER_ROLL_STARTUP if not LIMITS[n][0]<=self.data[n][0]<=LIMITS[n][1]]
            if outside:self.damp('shoulder roll startup remained outside model: '+', '.join(outside));damped=True
            else:self.phase='HOLD';self.reason='measured baseline hold ready: configure joint/PD, then run'
        try:self.ident.observe(now)
        except (OSError,ValueError) as exc:self.damp('identification transition failed: '+str(exc))
        if self.phase=='DAMPED':damped=True
        offset=0.;elbow_gain=(self.seed[self.target]['stiffness'],self.seed[self.target]['damping']);self.current_stage='holding';self.planned_velocity=self.planned_acceleration=0.
        if not damped and self.phase=='TRIAL':
            t=now-self.test_at
            if self.ident.active_wave is not None:
                value=self.ident.active_wave.sample(t,elbow_gain);offset=value['offset'];elbow_gain=(value['kp'],value['kd']);self.current_stage=value['stage'];self.planned_velocity=value['velocity'];self.planned_acceleration=value['acceleration'];done=value['complete']
            else:
                offset,*elbow_gain=test_parameters(t,elbow_gain,self.settings);done=t>=22
                self.current_stage='pd_trial'
            if done:
                self.completed=True;self.phase='COMPLETE';self.reason='trial complete; original hold gains restored; configure/run again or r to recover MC'
                if self.ident.batch_active:self.ident.complete(now)
        publish_started=time.monotonic()
        for g,pub in self.pubs.items():
            out=JointCommandArray();out.header.stamp=self.node.get_clock().now().to_msg();out.header.sequence=self.count
            for n in GROUPS[g]:
                base=self.seed[n];j=JointCommand();j.name=n
                if damped:j.position=0.;j.stiffness=0.;j.damping=CONFIG['fallback_kd']
                elif self.phase=='RAMP':
                    j.position=self.initial[n]+z*(base['position']-self.initial[n]);j.stiffness=base['stiffness'];j.damping=base['damping']
                else:
                    j.position=base['position']+(offset if n==self.target else 0.);j.stiffness=float(elbow_gain[0]) if n==self.target else base['stiffness'];j.damping=float(elbow_gain[1]) if n==self.target else base['damping']
                self.last_targets[n]=j.position;self.last_gains[n]=(j.stiffness,j.damping);self.last_commands[n]=(j.position,j.velocity,j.effort,j.stiffness,j.damping);out.joints.append(j)
            before=time.monotonic_ns();pub.publish(out);after=time.monotonic_ns()
            self.publish_times[g]=dict(before_ns=before,after_ns=after,stamp_ns=int(out.header.stamp.sec)*10**9+int(out.header.stamp.nanosec),sequence=int(out.header.sequence))
        self.stage_timings['publish_ms']=(time.monotonic()-publish_started)*1000
        if now-self.last_trace>=.02:
            self.last_trace=now;q,dq,tau=self.data[self.target];kp,kd=self.last_gains[self.target]
            try:
                row=[now,self.phase,q,dq,tau,self.last_targets[self.target],kp,kd,max(s.age for s in self.states.values()),self.current_stage,now-self.test_at if self.test_at is not None else -1.,self.planned_velocity,self.planned_acceleration]
                self.record_full_body(now)
                self.recorder.submit('csv',self.dir/'trace.csv',row)
                if self.trial_path and self.phase in ('TRIAL','COMPLETE','DAMPED'):self.recorder.submit('csv',self.trial_path/'trace.csv',row)
            except OSError:self.damp('trace write failed')
    def status(self):
        now=time.monotonic()
        if now-self.last_status<.1:return
        self.last_status=now
        self.recorder.submit('json',self.dir/'status.json',dict(phase=self.phase,reason=self.reason,ack=self.ack,identification=self.ident.status(),remaining_session_s=max(0.,getattr(self,'session_limit_s',SESSION_LIMIT_S)-(now-self.started)) if self.pubs else None,fresh=self.fresh(),published_groups=bool(self.pubs),completed=self.completed,messages_per_group=self.count,max_publish_gap_s=self.max_gap,stage_timings_ms=dict(self.stage_timings),writer_metrics=dict(self.recorder.metrics),writer_queue=self.recorder.queue.qsize(),writer_error=self.recorder.error,pid=os.getpid(),selected_joint_index=JOINTS.index(self.target)+1,selected_joint=self.target,test_settings=dict(self.settings),hold_gains={k:self.seed.get(self.target,{}).get(k) for k in ('stiffness','damping')},trial_directory=str(self.trial_path) if self.trial_path else None,state_epoch=self.state_epoch,freshness_basis='receive_and_source_stamp',source_timestamps_ns=dict(self.stamps),source_age_s=dict(self.source_age),source_progress_age_s={g:now-t for g,t in self.advance.items()},state_sequences=dict(self.seq),state_progress=dict(self.progress),state_errors=dict(self.state_errors),elbow=self.data.get(self.target),max_state_age_s=max(s.age for s in self.states.values())))
    def run(self):
        try:
            while not self.stop:
                self.previous_loop_timings=dict(self.stage_timings)
                began=time.monotonic();gap=(began-self.last_loop_start)*1000 if self.last_loop_start is not None else 0.
                self.last_loop_start=began;self.stage_timings['loop_gap_ms']=gap
                if self.recorder.error:self.damp('recorder failure: '+self.recorder.error)
                t=time.monotonic()
                try:self.poll()
                except Exception as e:
                    self.state_errors['latest']=str(e);self.damp(str(e));self.reason=str(e)
                self.stage_timings['poll_ms']=(time.monotonic()-t)*1000;t=time.monotonic()
                self.receive();self.stage_timings['receive_ms']=(time.monotonic()-t)*1000;t=time.monotonic()
                self.send();self.stage_timings['send_ms']=(time.monotonic()-t)*1000;t=time.monotonic()
                try:self.status()
                except OSError:self.damp('status/log enqueue failed')
                self.stage_timings['status_ms']=(time.monotonic()-t)*1000
                work=(time.monotonic()-began)*1000;self.stage_timings['work_ms']=work
                if began-self.last_timing_log>=.05 or gap>20 or work>20:
                    self.last_timing_log=began
                    try:self.recorder.submit('csv',self.dir/'timing.csv',[began,gap,*[self.stage_timings[k] for k in ('poll_ms','receive_ms','send_ms','status_ms')],work,self.recorder.queue.qsize(),self.recorder.metrics['max_write_ms']])
                    except OSError:self.damp('timing log enqueue failed')
                time.sleep(max(0.,.01-(time.monotonic()-began)))
        finally:
            self.recorder.close()
            if self.recorder.error:print('Recorder:',self.recorder.error,file=sys.stderr,flush=True)
            self.sock.close()
            ipc=Path(json.loads((self.dir/'session.json').read_text())['socket_path']);ipc.unlink(missing_ok=True)
            try:ipc.parent.rmdir()
            except OSError:pass
            self.node.destroy_node();rclpy.try_shutdown()

class Client:
    def __init__(self,directory):self.dir=directory;self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM);self.token=(directory/'token').read_text();self.seq=0
    def send(self,op,**payload):
        self.seq+=1;m=dict(token=self.token,op=op,seq=self.seq,sent=time.monotonic(),**payload);raw=json.dumps(m).encode()
        if len(raw)>180000:raise ValueError('control packet exceeds bounded checkpoint size')
        self.sock.sendto(raw,json.loads((self.dir/'session.json').read_text())['socket_path']);return self.seq
    def wait(self,phases,seconds=10,after=0):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.send('tick');s=read_status(self.dir)
            if s.get('phase') in phases and s.get('ack',0)>=after:return s
            if s.get('phase') in ('DAMPED','CONFLICT') and s.get('phase') not in phases and phases!={'DETACHED'}:raise RuntimeError(s.get('reason'))
            time.sleep(.02)
        raise RuntimeError('timeout waiting for '+str(phases)+'; '+str(read_status(self.dir)))

def get_action(mode_node):
    from aimdk_msgs.srv import GetMcAction
    c=mode_node.create_client(GetMcAction,'/aimdk_5Fmsgs/srv/GetMcAction')
    try:
        if not c.wait_for_service(timeout_sec=5):raise RuntimeError('GetMcAction unavailable')
        for _ in range(3):
            req=GetMcAction.Request();req.request.header.stamp=mode_node.get_clock().now().to_msg()
            future=c.call_async(req);rclpy.spin_until_future_complete(mode_node,future,timeout_sec=5)
            if not future.done():c.remove_pending_request(future);continue
            response=future.result()
            if response.header.code!=0:raise RuntimeError('GetMcAction failed')
            return response.info.action_desc,int(response.info.status.value)
        raise RuntimeError('GetMcAction no reply after three read-only queries')
    finally:mode_node.destroy_client(c)

def restore(client,mode,node):
    initial=read_status(client.dir)
    deadline=time.monotonic()+150
    while True:
        current,status=mode.get()
        if status in (1,4):break
        if time.monotonic()>deadline:raise RuntimeError('system migration still busy; no second migration sent')
        time.sleep(1.)
    if initial.get('phase') in ('OBSERVING','PREPARED') and not initial.get('published_groups'):
        state,status=mode.get()
        if state in ('Ready','Business') and status==1:
            client.send('shutdown');print('Native MC was never released; observer stopped.',flush=True);return
    else:
        client.send('damp');client.wait({'DAMPED','DETACHED','CONFLICT'},5)
    if initial.get('published_groups') or initial.get('phase') in ('DAMPED','CONFLICT'):
        time.sleep(.6);client.send('detach');client.wait({'DETACHED'},5)
    mode.enter('Ready')
    end=time.monotonic()+20
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)
        pubs={g:[p.node_name for p in node.get_publishers_info_by_topic(f'/aima/hal/joint/{g}/command')] for g in GROUPS}
        if all(len(v)==1 and v[0].startswith(('mc_ros2_node','fake_mc')) for v in pubs.values()):
            atomic_json(client.dir/'recovery.json',dict(native_publishers=pubs,state=mode.get(),motion_mode=get_action(node)))
            client.send('shutdown');print('RECOVERED: native MC publishers verified. This does not imply standing mode.',flush=True);return
    raise RuntimeError('Ready requested but native publishers not restored; inspect system state')

class Keys:
    def __init__(self,pipe=False):self.pipe=pipe;self.pending=[];self.last_heartbeat=0.;self.eof=False;self.command_buffer=None
    def __enter__(self):
        self.fd=sys.stdin.fileno();self.saved=None
        if not self.pipe:
            if not sys.stdin.isatty():raise RuntimeError('interactive TTY required, or --pipe with heartbeat')
            self.saved=termios.tcgetattr(self.fd);tty.setcbreak(self.fd)
        return self
    @property
    def alive(self):return not self.eof and time.monotonic()-self.last_heartbeat<.5
    def get(self):
        if not self.pipe:
            if select.select([sys.stdin],[],[],0)[0]:return os.read(self.fd,1).decode(errors='ignore').lower()
            return ''
        while select.select([self.fd],[],[],0)[0]:
            chunk=os.read(self.fd,4096)
            if not chunk:self.eof=True;break
            for key in chunk.decode(errors='ignore'):
                if self.command_buffer is not None:
                    if key=='\n':
                        try:self.pending.append(json.loads(self.command_buffer))
                        except ValueError:pass
                        self.command_buffer=None
                    elif len(self.command_buffer)<2048:self.command_buffer+=key
                    else:self.command_buffer=None
                elif key=='@':self.command_buffer=''
                elif key=='h':self.last_heartbeat=time.monotonic()
                elif key in ('\r','\n','d','r','q','\x03'):self.pending.append(key)
        return self.pending.pop(0) if self.pending else ''
    def settle_after_migration(self,client):
        if not self.pipe:return
        # Drop buffered starts from the asynchronous migration; never drop stop intent.
        first=self.get()
        if first in ('d','\x03','q'):raise KeyboardInterrupt()
        if 'd' in self.pending or '\x03' in self.pending:raise KeyboardInterrupt()
        self.pending.clear();self.last_heartbeat=0.
        begin=time.monotonic();stable=None
        while time.monotonic()-begin<5:
            key=self.get()
            if key in ('d','\x03','q'):raise KeyboardInterrupt()
            if self.alive:
                stable=stable or time.monotonic()
                if time.monotonic()-stable>=1.:return
            else:stable=None
            client.send('tick');time.sleep(.02)
        raise RuntimeError('operator heartbeat not fresh after migration; no HAL output enabled')
    def __exit__(self,*args):
        if self.saved is not None:termios.tcsetattr(self.fd,termios.TCSADRAIN,self.saved)

def analyze_trial(directory):
    import statistics
    meta=json.loads((directory/'settings.json').read_text())
    if meta.get('mode')=='identify':
        result=analyze_identification(directory);atomic_json(directory/'analysis.json',result);return result
    rows=[{k:float(v) for k,v in row.items() if k not in ('phase','stage')} for row in csv.DictReader((directory/'trace.csv').open()) if row['phase']=='TRIAL']
    if not rows:raise ValueError('no trial feedback recorded')
    start=rows[0]['monotonic_s']
    def mean_q(a,b):
        values=[r['q'] for r in rows if a<=r['monotonic_s']-start<b]
        return statistics.mean(values) if values else None
    before=mean_q(3,5);peak=mean_q(9,12);after=mean_q(16,19)
    errors=[r['q']-r['target'] for r in rows]
    result=dict(joint_index=meta['joint_index'],joint_name=meta['joint_name'],kp=meta['test_kp'],kd=meta['test_kd'],offset_rad=meta['offset_rad'],samples=len(rows),mean_before=before,mean_peak=peak,mean_returned=after,measured_excursion_rad=peak-before if before is not None and peak is not None else None,return_residual_rad=after-before if before is not None and after is not None else None,rmse_rad=math.sqrt(statistics.mean(e*e for e in errors)),max_abs_error_rad=max(map(abs,errors)),max_receive_age_ms=1000*max(r['max_state_age_s'] for r in rows),note='Observed response only; PD recommendations require comparison and operator review.')
    atomic_json(directory/'analysis.json',result);return result

def write_batch_summary(path):
    result=summarize_batch(path);atomic_json(path/'summary.json',result);return result

def save_configuration(path,value):
    if path.is_symlink() or path.parent.is_symlink():raise ValueError('configuration symlinks refused')
    path.parent.mkdir(parents=True,exist_ok=True);atomic_json(path,value)
def load_configuration(path,max_bytes=12000):
    if path.is_symlink() or path.parent.is_symlink():raise ValueError('configuration symlinks refused')
    text=path.read_text()
    if len(text.encode())>max_bytes:raise ValueError('configuration/checkpoint exceeds size limit')
    return json.loads(text)

def operate(client,mode,node,recover=False,pipe=False):
    printed=None;analyzed=set();summarized=set();jobs={};pool=ThreadPoolExecutor(max_workers=2,thread_name_prefix='x2_operator_io')
    with Keys(pipe) as keys:
        print('takeover: hold all31 | joint N / pd KP KD / show | run: one trial | d: damp | r: restore MC | q: leave damped',flush=True)
        while True:
            client.send('tick');s=read_status(client.dir);phase=s.get('phase')
            if phase!=printed:
                print(phase,s.get('reason',''),flush=True);printed=phase
                print(format_status(s),flush=True)
            candidates=list(s.get('identification',{}).get('completed_trials',[]))
            if phase=='COMPLETE' and s.get('trial_directory'):candidates.append(s['trial_directory'])
            for trial in candidates:
                if trial not in analyzed:
                    analyzed.add(trial);future=pool.submit(analyze_trial,Path(trial));jobs[future]=('analysis',trial)
            identity=s.get('identification',{});batch_path=identity.get('batch_directory')
            if batch_path and identity.get('batch_status') in ('complete','aborted') and batch_path not in summarized:
                summarized.add(batch_path);jobs[pool.submit(write_batch_summary,Path(batch_path))]=('batch_summary',batch_path)
            for future,(kind,label) in list(jobs.items()):
                if not future.done():continue
                del jobs[future]
                try:
                    result=future.result()
                    if kind=='analysis':print(format_result(result,label),flush=True)
                    elif kind=='save':print('CONFIG_SAVED',label,flush=True)
                    elif kind=='batch_summary':print('BATCH_SUMMARY',label,'status='+result['status'],'trials='+str(len(result['trials'])),flush=True)
                    elif kind in ('load','resume'):
                        req=client.send('identify_config',action=kind,value=result);client.wait({phase},after=req)
                        print('配置/断点载入：',label,flush=True);print(format_status(read_status(client.dir)),flush=True)
                except (OSError,ValueError,RuntimeError) as exc:print(kind,'failed:',exc,flush=True)
            try:key=keys.get()
            except KeyboardInterrupt:key='d'
            if isinstance(key,dict):
                command=key.get('command')
                if command=='show':print(format_status(s,details=True),flush=True);key=''
                elif command=='configure' and (not pipe or keys.alive) and not recover:
                    req=client.send('configure',**key.get('settings',{}));client.wait({phase},after=req)
                    info=read_status(client.dir);print(format_status(info),flush=True);key=''
                elif command in ('mode','select','profile','set','plan','batch','sweep','gains','frequencies') and not recover and (not pipe or keys.alive):
                    try:
                        if command=='plan':req=client.send('identify_plan')
                        elif command=='batch':req=client.send('identify_batch',number=key.get('number',1))
                        else:req=client.send('identify_config',action=command,**{k:v for k,v in key.items() if k!='command'})
                        info=client.wait({phase,'TRIAL'},after=req);print(format_plan(info) if command=='plan' else format_status(info),flush=True)
                    except RuntimeError as exc:print('Command failed:',exc,flush=True)
                    key=''
                elif command in ('save','load','resume') and not recover:
                    name=key.get('name','')
                    if not name or len(name)>96 or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):print('Use configuration names with letters/digits/_/- only',flush=True)
                    else:
                        path=client.dir.parent.parent/('sweeps' if command=='resume' else 'configs')/(name+'.json')
                        if command=='save':jobs[pool.submit(save_configuration,path,s.get('identification',{}).get('configuration',{}))]=('save',str(path))
                        else:jobs[pool.submit(load_configuration,path,180000 if command=='resume' else 12000)]=(command,str(path))
                    key=''
                elif command=='run' and not recover and (not pipe or keys.alive):
                    if phase not in ('HOLD','COMPLETE'):print('run requires HOLD/COMPLETE; use takeover first',flush=True)
                    else:client.send('trial')
                    key=''
                elif command=='takeover':key='\n' if phase=='PREPARED' and not recover else ''
                else:key=''
            if pipe and not keys.alive:

                client.send('damp')
                if key not in ('d','\x03','r','q'):key=''
            if key in ('d','\x03'):client.send('damp')
            elif key=='r':restore(client,mode,node);return
            elif key=='q':
                if phase in ('OBSERVING','PREPARED'):client.send('shutdown');return
                client.send('damp');client.wait({'DAMPED','DETACHED','CONFLICT'},5);print('Left damped. Recover with --recover '+str(client.dir),flush=True);return
            elif key in ('\r','\n') and not recover:
                if phase=='PREPARED':
                    action,status=get_action(node)
                    if action not in ('STAND_DEFAULT','JOINT_DEFAULT') or status!=100:raise RuntimeError('requires native STAND_DEFAULT/JOINT_DEFAULT status100')
                    request=client.send('prepare');client.wait({'PREPARED'},after=request)
                    atomic_json(client.dir/'migration_requested.json',dict(target='Develop_MC',monotonic_s=time.monotonic()))
                    mode.enter('Develop_MC')
                    # Repeated full-graph zero checks before claiming, while guardian collects fresh states.
                    until=time.monotonic()+20;clear_since=None
                    while time.monotonic()<until:
                        rclpy.spin_once(node,timeout_sec=.02)
                        if all(node.count_publishers(f'/aima/hal/joint/{g}/command')==0 for g in GROUPS):
                            clear_since=clear_since or time.monotonic()
                            if time.monotonic()-clear_since>.25:break
                        else:clear_since=None
                    else:raise RuntimeError('native publishers remain; no takeover')
                    request=client.send('resync');client.wait({'PREPARED'},5,after=request)
                    deadline=time.monotonic()+5
                    while not read_status(client.dir).get('fresh'):
                        client.send('tick')
                        if time.monotonic()>deadline:raise RuntimeError('post-migration state validation failed: '+str(read_status(client.dir)))
                        time.sleep(.02)
                    keys.settle_after_migration(client)
                    client.send('claim');client.wait({'RAMP','HOLD'},5)
                elif phase=='HOLD' and not pipe:client.send('trial')
            time.sleep(.02)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--robot',action='store_true');p.add_argument('--domain',type=int);p.add_argument('--execute',action='store_true');p.add_argument('--supported',action='store_true');p.add_argument('--output',type=Path);p.add_argument('--recover',type=Path);p.add_argument('--pipe',action='store_true',help='read keys plus h heartbeat from stdin');p.add_argument('--worker',action='store_true',help=argparse.SUPPRESS);a=p.parse_args()
    a.domain=0 if a.robot and a.domain is None else (231 if a.domain is None else a.domain)
    if not a.robot and a.domain==0:p.error('domain0 requires --robot')
    if a.execute and not a.supported:p.error('--execute requires --supported: hoist fully bears robot weight')
    if a.worker:return Guardian(a).run()
    if a.recover:
        directory=a.recover.resolve();cfg=json.loads((directory/'session.json').read_text());a.domain=cfg['domain'];a.robot=cfg['robot']
        node=init_ros(a.domain,a.robot,'x2_keyboard_recovery');client=Client(directory)
        try:operate(client,SystemMode(node),node,recover=True,pipe=a.pipe)
        finally:node.destroy_node();rclpy.try_shutdown()
        return
    if not a.output:p.error('--output required')
    a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=False);os.chmod(a.output,0o700)
    (a.output/'token').write_text(uuid.uuid4().hex);os.chmod(a.output/'token',0o600)
    ipc=Path('/tmp')/('x2kb_'+uuid.uuid4().hex[:12]);ipc.mkdir(mode=0o700)
    atomic_json(a.output/'session.json',dict(domain=a.domain,robot=a.robot,execute=a.execute,guardian_version='keyboard_v1',socket_path=str(ipc/'control.sock')))
    log=(a.output/'guardian.log').open('w')
    cmd=[sys.executable,'-B',str(Path(__file__).resolve()),'--worker','--domain',str(a.domain),'--output',str(a.output)]
    if a.robot:cmd.append('--robot')
    worker=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    node=None;client=None
    try:
        deadline=time.monotonic()+15
        while not (ipc/'control.sock').exists():
            if worker.poll() is not None:raise RuntimeError('guardian exited; inspect guardian.log')
            if time.monotonic()>deadline:raise RuntimeError('guardian startup timeout')
            time.sleep(.05)
        client=Client(a.output);node=init_ros(a.domain,a.robot,'x2_keyboard_operator');mode=SystemMode(node)
        print('Session:',a.output,flush=True);print('System:',mode.get(),flush=True);print('Native action:',get_action(node),flush=True)
        deadline=time.monotonic()+10
        while not read_status(a.output).get('fresh'):
            if time.monotonic()>deadline:raise RuntimeError('fresh full state unavailable: '+str(read_status(a.output)))
            time.sleep(.05)
        request=client.send('prepare');client.wait({'PREPARED'},5,after=request)
        print('PREVIEW PASS: captured all31 MC commands. No commands sent.',flush=True)
        if a.execute:operate(client,mode,node,pipe=a.pipe)
        else:client.send('shutdown')
    except BaseException:
        if client:
            try:
                client.send('damp');status=read_status(a.output)
                if status.get('phase') in ('OBSERVING','PREPARED') and not (a.output/'migration_requested.json').exists():client.send('shutdown')
            except OSError:pass
        print('Stopped. If Develop_MC was entered, use --recover '+str(a.output)+'; no automatic MC restoration.',flush=True)
        raise
    finally:
        if node:node.destroy_node();rclpy.try_shutdown()
        log.close()
        print('Evidence:',a.output,flush=True)

if __name__=='__main__':main()
