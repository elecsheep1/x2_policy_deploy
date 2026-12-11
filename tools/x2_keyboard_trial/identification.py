"""Sequential, bounded small-motion identification. No ROS or filesystem I/O in planner."""
from __future__ import annotations
import cmath,copy,csv,json,math,statistics,time,hashlib
from collections import deque
from pathlib import Path

DEFAULTS=dict(profile='static',amplitude=.01,direction='both',ramp_time=3.,hold_time=2.,frequency=.25,cycles=2,settle_time=2.,velocity_limit=.05,acceleration_limit=.1,repeats=1,stability_range=.002,frequencies=None,frequency_end=.3,sweep_time=30.,fade_time=5.)
NUMERIC=set(DEFAULTS)-{'profile','direction','frequencies'}
SESSION_LIMIT_S=300.
MAX_BATCH_SESSION_S=1200.
GAIN_RAMP=3.;GAIN_RESTORE=3.;BATCH_BUDGET=100.;RECOVERY_RESERVE=15.;SETTLE_TIMEOUT=10.;STABLE_WINDOW=.5;STABLE_RANGE=.002

# Read-only snapshot of SoC0 official configs, verified 2026-12-11.
# Arrays are mapped by BaseConfig.seq, never by our terminal indices.
GAIN_PRESETS={
 'walk':dict(action='LOCOMOTION_DEFAULT',file='rl/foundationwalk_config.yaml',sha256='75894304fadfe856b73d27a75f7485db2a683c54ab3a77f138ee8c0d9b47fced',values={}),
 'terrain':dict(action='LOCOMOTION_STEP',file='rl/cpgstep_config.yaml',sha256='a9e7e2933cabb1a594b30a1b7d034b62afa14451f8f98a7bad086dfdd41bb123',values={})}
for side in ('left','right'):
 for part,kp,kd in [('hip_pitch',120,5),('hip_roll',100,4),('hip_yaw',100,4),('knee',150,5),('ankle_pitch',40,2),('ankle_roll',40,2),('shoulder_pitch',50,3),('shoulder_roll',50,3),('shoulder_yaw',50,3),('elbow',50,3),('wrist_yaw',20,2),('wrist_pitch',20,2),('wrist_roll',20,2)]:
  GAIN_PRESETS['walk']['values'][side+'_'+part+'_joint']=(float(kp),float(kd))
 for part,kp,kd in [('hip_pitch',120,5),('hip_roll',120,5),('hip_yaw',120,5),('knee',150,5),('ankle_pitch',40,3),('ankle_roll',30,2),('shoulder_pitch',80,4)]:
  GAIN_PRESETS['terrain']['values'][side+'_'+part+'_joint']=(float(kp),float(kd))
for mode,values in [('walk',[(40.1792,2.5579),(200.,2.),(200.,2.)]),('terrain',[(160.,5.),(80.,5.),(80.,5.)])]:
 for axis,value in zip(('yaw','pitch','roll'),values):GAIN_PRESETS[mode]['values']['waist_'+axis+'_joint']=value
GAIN_LABELS=dict(official='官方命令捕获（锁定）',walk='机载走跑配置（锁定）',terrain='机载越野配置（锁定）',manual='手动设置')
def resolved_gains(source,name,seed):
 if source in GAIN_PRESETS and name in GAIN_PRESETS[source]['values']:
  kp,kd=GAIN_PRESETS[source]['values'][name];origin=dict(source=source,**{k:v for k,v in GAIN_PRESETS[source].items() if k!='values'})
 else:
  kp,kd=seed.get('stiffness',0.),seed.get('damping',0.);origin=dict(source='captured',fallback=source in GAIN_PRESETS,requested=source)
 return dict(kp=kp,kd=kd),origin

SHOULDER_ROLL_STARTUP=dict(left_shoulder_roll_joint=.05,right_shoulder_roll_joint=-.05)
def startup_hold_position(name,measured,limits):
    lo,hi=limits
    if not math.isfinite(measured):raise ValueError(name+': nonfinite measured position')
    allowance=.01 if name in SHOULDER_ROLL_STARTUP else 0.
    if not lo-allowance<=measured<=hi+allowance:raise ValueError(f'{name}: measured {measured:.6f}rad outside permitted startup bounds [{lo-allowance:.6f}, {hi+allowance:.6f}]')
    target=measured
    if name=='left_shoulder_roll_joint':target=max(measured,SHOULDER_ROLL_STARTUP[name])
    if name=='right_shoulder_roll_joint':target=min(measured,SHOULDER_ROLL_STARTUP[name])
    if not lo<=target<=hi or abs(target-measured)>.15:raise ValueError(name+': shoulder startup correction exceeds limits')
    return target

def smooth(z):return z*z*z*(10-15*z+6*z*z)
def derivatives(z):return 30*z*z*(1-z)**2,60*z-180*z*z+120*z**3

def validate(params):
    p=dict(DEFAULTS);unknown=set(params)-set(DEFAULTS)-{'kp','kd'}
    if unknown:raise ValueError('unknown parameters: '+', '.join(sorted(unknown)))
    p.update(params)
    if p['profile'] not in ('static','dynamic','chirp'):raise ValueError('profile must be static/dynamic/chirp')
    if p['direction'] not in ('positive','negative','both'):raise ValueError('direction must be positive/negative/both')
    if p['frequencies'] is not None:
        values=p['frequencies']
        if not isinstance(values,list) or not 1<=len(values)<=12 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not .02<=v<=2 for v in values) or len(set(values))!=len(values):raise ValueError('frequencies: 1..12 unique finite values in .02..2Hz')
        p['frequencies']=[float(v) for v in values]
    for k in NUMERIC|({'kp','kd'}&set(p)):
        if isinstance(p[k],bool):raise ValueError(k+' cannot be boolean')
        p[k]=float(p[k])
        if not math.isfinite(p[k]):raise ValueError(k+' must be finite')
    for k in ('cycles','repeats'):
        if int(p[k])!=p[k] or not 1<=p[k]<=100:raise ValueError(k+' must be integer 1..100')
        p[k]=int(p[k])
    if not 0<p['amplitude']<=.02:raise ValueError('amplitude must be >0 and <=0.02rad')
    if not .25<=p['ramp_time']<=60 or not .5<=p['hold_time']<=60:raise ValueError('ramp_time .25..60s; hold_time .5..60s')
    if not .02<=p['frequency']<=2:raise ValueError('frequency must be .02..2Hz')
    if not .02<=p['frequency_end']<=2 or not 10<=p['sweep_time']<=80 or not 1<=p['fade_time']<=p['sweep_time']/2:raise ValueError('chirp: end frequency .02..2Hz, duration 10..80s, fade 1..duration/2s')
    if p['profile']=='chirp' and (p['direction']!='both' or p['frequencies'] is not None):raise ValueError('chirp requires both direction and no frequency table; use set frequency first')
    if not 1<=p['settle_time']<=20:raise ValueError('settle_time must be 1..20s')
    if not 0<p['velocity_limit']<=.1 or not 0<p['acceleration_limit']<=1:raise ValueError('trajectory limits: velocity <=.1rad/s; acceleration <=1rad/s^2')
    if not .0001<=p['stability_range']<=.02:raise ValueError('stability_range must be .0001..0.02rad (batch transition only)')
    if 'kp' in p and not 0<=p['kp']<=500:raise ValueError('kp must be 0..500')
    if 'kd' in p and not 0<=p['kd']<=20:raise ValueError('kd must be 0..20')
    return p

class Excitation:
    def __init__(self,params):
        self.p=validate(params);p=self.p;self.segments=[];self.motion_duration=0.
        if p['profile']=='static':
            signs={'positive':[1],'negative':[-1],'both':[1,-1]}[p['direction']]
            for sign in signs:
                name='positive' if sign>0 else 'negative';a=sign*p['amplitude']
                for duration,start,end,label in [(p['ramp_time'],0.,a,name+'_out'),(p['hold_time'],a,a,name+'_hold'),(p['ramp_time'],a,0.,name+'_back'),(p['hold_time'],0.,0.,name+'_returned')]:
                    self.segments.append((self.motion_duration,self.motion_duration+duration,start,end,label));self.motion_duration+=duration
            vmax=1.875*p['amplitude']/p['ramp_time'];amax=5.774*p['amplitude']/p['ramp_time']**2
        elif p['profile']=='chirp':
            self.motion_duration=p['sweep_time'];fade=p['fade_time'];omega=2*math.pi*max(p['frequency'],p['frequency_end']);alpha=2*math.pi*abs(p['frequency_end']-p['frequency'])/self.motion_duration
            vmax=p['amplitude']*(omega+1.875/fade);amax=p['amplitude']*(omega**2+alpha+3.75*omega/fade+5.774/fade**2)
        else:
            self.motion_duration=p['cycles']/p['frequency'];fade=min(1/p['frequency'],self.motion_duration/2);omega=2*math.pi*p['frequency']
            if p['direction']=='both':
                vmax=p['amplitude']*(omega+1.875/fade);amax=p['amplitude']*(omega**2+3.75*omega/fade+5.774/fade**2)
            else:
                vmax=p['amplitude']*(omega/2+1.875/fade);amax=p['amplitude']*(omega**2/2+1.875*omega/fade+5.774/fade**2)
        self.velocity_bound=vmax;self.acceleration_bound=amax
        if vmax>p['velocity_limit']+1e-12:raise ValueError(f'trajectory velocity bound {vmax:.5f} exceeds {p["velocity_limit"]}; slow the ramp/frequency')
        if amax>p['acceleration_limit']+1e-12:raise ValueError(f'trajectory acceleration bound {amax:.5f} exceeds {p["acceleration_limit"]}; slow the ramp/frequency')
        self.motion_start=GAIN_RAMP+p['settle_time'];self.restore_start=self.motion_start+self.motion_duration;self.duration=self.restore_start+GAIN_RESTORE
        self.low=-p['amplitude'] if p['direction'] in ('negative','both') else 0.
        self.high=p['amplitude'] if p['direction'] in ('positive','both') else 0.
    def motion(self,t):
        p=self.p
        if t<0 or t>=self.motion_duration:return 0.,0.,0.,'baseline'
        if p['profile']=='static':
            for a,b,start,end,label in self.segments:
                if a<=t<b:
                    z=(t-a)/(b-a);ds,dds=derivatives(z);delta=end-start
                    return start+delta*smooth(z),delta*ds/(b-a),delta*dds/(b-a)**2,label
        alpha=2*math.pi*(p['frequency_end']-p['frequency'])/self.motion_duration if p['profile']=='chirp' else 0.
        theta=2*math.pi*p['frequency']*t+.5*alpha*t*t;omega=2*math.pi*p['frequency']+alpha*t
        fade=p['fade_time'] if p['profile']=='chirp' else min(1/p['frequency'],self.motion_duration/2)
        w=1.;dw=ddw=0.
        if t<fade:
            z=t/fade;w=smooth(z);d,dd=derivatives(z);dw=d/fade;ddw=dd/fade**2
        elif t>self.motion_duration-fade:
            z=(self.motion_duration-t)/fade;w=smooth(z);d,dd=derivatives(z);dw=-d/fade;ddw=dd/fade**2
        sn=math.sin(theta);cs=math.cos(theta);a=p['amplitude']
        if p['direction']=='both':return a*w*sn,a*(dw*sn+w*omega*cs),a*(ddw*sn+2*dw*omega*cs-w*omega**2*sn+w*alpha*cs),p['profile']
        a*=.5*(1 if p['direction']=='positive' else -1)
        return a*w*(1-cs),a*(dw*(1-cs)+w*omega*sn),a*(ddw*(1-cs)+2*dw*omega*sn+w*omega**2*cs),'dynamic'
    def sample(self,t,original):
        kp0,kd0=original;kp=self.p['kp'];kd=self.p['kd'];offset=velocity=acceleration=0.
        if t<GAIN_RAMP:
            z=smooth(max(0.,t)/GAIN_RAMP);kp=kp0+(kp-kp0)*z;kd=kd0+(kd-kd0)*z;stage='gain_change'
        elif t<self.motion_start:stage='baseline_settle'
        elif t<self.restore_start:offset,velocity,acceleration,stage=self.motion(t-self.motion_start)
        elif t<self.duration:
            z=smooth((t-self.restore_start)/GAIN_RESTORE);kp+=z*(kp0-kp);kd+=z*(kd0-kd);stage='gain_restore'
        else:kp,kd=kp0,kd0;stage='complete'
        return dict(offset=offset,kp=kp,kd=kd,velocity=velocity,acceleration=acceleration,stage=stage,complete=t>=self.duration)
    def info(self):return dict(duration_s=self.duration,motion_start_s=self.motion_start,motion_duration_s=self.motion_duration,restore_start_s=self.restore_start,velocity_bound_rad_s=self.velocity_bound,acceleration_bound_rad_s2=self.acceleration_bound,offset_range=[self.low,self.high])

def step_key(entry):
    value=dict(joint_index=entry['joint_index'],repeat=entry['repeat'],parameters=entry['parameters'])
    return hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()

def make_plan(selected,profiles,joints,limits,positions,seeds,budget=BATCH_BUDGET,gain_source='manual',completed=None):
    if not selected or len(set(selected))!=len(selected):raise ValueError('selection must be nonempty and unique')
    if gain_source not in ('official','manual','walk','terrain'):raise ValueError('gain_source must be official/manual/walk/terrain')
    entries=[];errors=[];ready=[];completed=set(completed or ());total=0;done=0
    for index in selected:
        if type(index) is not int or not 1<=index<=len(joints):raise ValueError('joint index must be 1..31')
        name=joints[index-1];params=dict(profiles.get(str(index),{}));seed=seeds.get(name,{})
        origin=None
        if gain_source!='manual':
            gains,origin=resolved_gains(gain_source,name,seed);params.update(gains)
        else:params.setdefault('kp',seed.get('stiffness',0.));params.setdefault('kd',seed.get('damping',0.))
        candidate=[]
        try:
            p=validate(params);frequencies=p['frequencies'] if p['profile']=='dynamic' and p['frequencies'] else [p['frequency']]
            for frequency in frequencies:
                settings=dict(p,frequency=frequency);wave=Excitation(settings)
                if name not in seeds or name not in positions:raise ValueError('fresh baseline/gains unavailable')
                lo,hi=limits[name];q=positions[name]
                if not lo+.05<q+wave.low or not q+wave.high<hi-.05:raise ValueError('trajectory lacks 0.05rad model clearance')
                cost=wave.duration+SETTLE_TIMEOUT
                if cost>budget:raise ValueError(f'single trial worst-case {cost:.1f}s exceeds batch budget {budget:.1f}s; reduce cycles/holds')
                for repeat in range(p['repeats']):
                    entry=dict(joint_index=index,joint_name=name,repeat=repeat+1,parameters=settings,baseline_position=q,trajectory=wave.info(),worst_case_s=cost,gain_source=gain_source,gain_origin=origin)
                    entry['step_key']=step_key(entry);candidate.append(entry)
            if total+len(candidate)>256:raise ValueError('plan limited to 256 trials')
            total+=len(candidate);ready.append(index)
            for entry in candidate:
                if entry['step_key'] in completed:done+=1
                else:entries.append(entry)
        except (ValueError,KeyError) as exc:errors.append(name+': '+str(exc))
    batches=[];chunk=[];duration=0.
    for entry in entries:
        if chunk and duration+entry['worst_case_s']>budget:batches.append(dict(entries=chunk,worst_case_s=duration));chunk=[];duration=0.
        chunk.append(entry);duration+=entry['worst_case_s']
    if chunk:batches.append(dict(entries=chunk,worst_case_s=duration))
    return dict(schema_version=2,valid=not errors,errors=errors,ready_indices=ready,total_trial_count=total,completed_trial_count=done,trial_count=len(entries),batch_count=len(batches),budget_s=budget,gain_source=gain_source,batches=batches,requires_new_takeover_between_batches=True,note='Only explicitly checkpointed complete steps are skipped. All remaining trajectories are revalidated; failed joints are never silently omitted.')

class IdentifyEngine:
    def __init__(self,g,joints,limits,groups=None):
        self.g=g;self.joints=joints;self.limits=limits;self.groups=groups or {str(i):[n] for i,n in enumerate(joints)};self.gain_source='official';self.applying_config=False;self.suppress_checkpoint=False;self.sweep_requested=[];self.sweep_name=None;self.sweep_reference=None;self.sweep_completed=set();self.sweep_results=[];self.stability_ranges={};self.settle_report=None;self.mode='pd';self.selected=[joints.index(g.target)+1];self.profiles={};self.plan_summary=None
        self.active_wave=None;self.pending=[];self.batch_active=False;self.batch_path=None;self.manifest=None;self.completed_at=None;self.history=deque();self.completed_trials=[]
    def ensure_editable(self):
        if self.g.phase not in ('PREPARED','HOLD','COMPLETE') or self.batch_active:raise ValueError('configuration requires idle PREPARED/HOLD/COMPLETE; batch must finish first')
    def remember_pd(self,index,values,message):
        if 'joint' in message:self.selected=[index]
        updates={k:values[v] for k,v in [('kp','test_kp'),('kd','test_kd')] if v in message}
        if updates and (self.mode=='pd' or self.gain_source=='manual'):self.profiles.setdefault(str(index),{}).update(updates)
    def snapshot(self):return dict(schema_version=1,mode=self.mode,selected=list(self.selected),profiles=copy.deepcopy(self.profiles),support='fully_weight_bearing_hoist',gain_source=self.gain_source,pd_joint_index=self.joints.index(self.g.target)+1,pd_settings=dict(self.g.settings))
    def configure(self,m):
        self.ensure_editable();action=m['action'];profiles=copy.deepcopy(self.profiles)
        if action=='sweep':
            scope=m.get('value','upper');continuous=scope.endswith('_chirp');base_scope=scope.removesuffix('_chirp');indices=self.expand_selection(base_scope)
            if base_scope not in ('upper','arms','elbows','legs','legs_shoulders'):raise ValueError('sweep supports upper/arms/elbows/legs/legs_shoulders')
            self.mode='identify';self.gain_source='walk';self.selected=indices;self.sweep_requested=list(indices);self.profiles={}
            for i in indices:
                name=self.joints[i-1];amplitude=.01 if 'elbow' in name else .005 if 'shoulder' in name else .003
                self.profiles[str(i)]=dict(profile='dynamic',amplitude=amplitude,direction='both',frequencies=[.25,.35],cycles=4,repeats=1,stability_range=.005 if 'wrist_pitch' in name or 'wrist_roll' in name else .002)
                if continuous:self.profiles[str(i)].update(profile='chirp',amplitude=.02,frequency=.1,frequency_end=.3,sweep_time=30.,fade_time=8.,settle_time=5.,frequencies=None)
            self.sweep_name=scope+'_'+time.strftime('%Y%m%d_%H%M%S')+'_'+str(time.monotonic_ns()%1000000)
            self.sweep_reference=None;self.sweep_completed=set();self.sweep_results=[];self.plan_summary=None
        elif action=='gains':
            if m['value'] not in ('official','manual','walk','terrain'):raise ValueError('gains must be official/manual/walk/terrain')
            self.gain_source=m['value']
        elif action=='frequencies':
            for index in self.selected:
                candidate=dict(profiles.get(str(index),{}),frequencies=m['value']);validate(candidate);profiles[str(index)]=candidate
            self.profiles=profiles
        elif action=='resume':
            checkpoint=m['value']
            if not isinstance(checkpoint,dict) or checkpoint.get('checkpoint_schema')!=1:raise ValueError('invalid sweep checkpoint')
            name=checkpoint.get('sweep_name','')
            if not name or len(name)>96 or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):raise ValueError('invalid sweep name')
            done=checkpoint.get('completed_keys',[]);reference=checkpoint.get('reference');results=checkpoint.get('results',[])
            if not isinstance(done,list) or any(not isinstance(k,str) or len(k)!=64 or any(c not in '0123456789abcdef' for c in k) for k in done) or not isinstance(results,list) or not isinstance(reference,(dict,type(None))):raise ValueError('invalid sweep progress')
            if reference is not None:
                if set(reference)!=set(self.joints):raise ValueError('checkpoint reference does not cover all31 joints')
                for joint,v in reference.items():
                    if not isinstance(v,dict) or any(k not in v or not isinstance(v[k],(float,int)) or not math.isfinite(v[k]) for k in ('position','stiffness','damping')) or not 0<=v['stiffness']<=500 or not 0<=v['damping']<=20:raise ValueError('invalid checkpoint hold reference')
            requested=checkpoint.get('requested_indices',checkpoint['configuration'].get('selected',[]))
            if not isinstance(requested,list) or any(type(i) is not int or not 1<=i<=len(self.joints) for i in requested):raise ValueError('invalid requested sweep scope')
            self.suppress_checkpoint=True
            try:self.configure(dict(action='load',value=checkpoint['configuration']))
            finally:self.suppress_checkpoint=False
            self.sweep_requested=list(requested);self.sweep_name=name;self.sweep_reference=copy.deepcopy(reference);self.sweep_completed=set(done);self.sweep_results=copy.deepcopy(results);self.plan_summary=None
        elif action=='mode':
            if m['value'] not in ('pd','identify'):raise ValueError('mode must be pd/identify')
            self.mode=m['value']
        elif action=='select':
            values=self.expand_selection(m['value'])
            if not isinstance(values,list) or not values or any(type(v) is not int or not 1<=v<=len(self.joints) for v in values) or len(set(values))!=len(values):raise ValueError('select unique indices 1..31')
            self.selected=list(values)
        elif action in ('profile','set'):
            key='profile' if action=='profile' else m['key'];value=m['value']
            if key=='profile' and value=='chirp':
                for index in self.selected:profiles.setdefault(str(index),{})['frequencies']=None
            if self.gain_source!='manual' and key in ('kp','kd'):raise ValueError('official gains locked; use gains manual before custom PD')
            if key not in DEFAULTS and key not in ('kp','kd'):raise ValueError('unknown identification parameter '+str(key))
            for index in self.selected:
                candidate=dict(profiles.get(str(index),{}));candidate[key]=value
                if key=='frequency':candidate['frequencies']=None
                validate(candidate);profiles[str(index)]=candidate
            self.profiles=profiles
        elif action=='load':
            value=m['value']
            if not isinstance(value,dict) or value.get('schema_version')!=1 or value.get('support')!='fully_weight_bearing_hoist':raise ValueError('invalid configuration schema/support')
            mode=value.get('mode');selected=value.get('selected');loaded=value.get('profiles')
            if mode not in ('pd','identify') or not isinstance(selected,list) or not selected or len(set(selected))!=len(selected) or any(type(v) is not int or not 1<=v<=len(self.joints) for v in selected) or not isinstance(loaded,dict):raise ValueError('invalid loaded mode/selection/profiles')
            for key,params in loaded.items():
                if not isinstance(key,str) or not key.isdigit() or str(int(key))!=key or not 1<=int(key)<=len(self.joints) or not isinstance(params,dict):raise ValueError('invalid per-joint profile')
                validate(params)
            source=value.get('gain_source','manual')
            if source not in ('official','manual','walk','terrain'):raise ValueError('invalid saved gain_source')
            pd_index=value.get('pd_joint_index',selected[0]);pd_settings=value.get('pd_settings',{})
            if type(pd_index) is not int or not 1<=pd_index<=len(self.joints) or not isinstance(pd_settings,dict) or set(pd_settings)-{'test_kp','test_kd','offset_rad'}:raise ValueError('invalid saved PD settings')
            self.applying_config=True
            try:self.g.configure(dict(joint=pd_index,**(pd_settings if source=='manual' else {})))
            finally:self.applying_config=False
            self.mode=mode;self.gain_source=source;self.selected=list(selected);self.profiles=copy.deepcopy(loaded)
        else:raise ValueError('unknown identification action')
        self.plan_summary=None
        if self.sweep_name:self._checkpoint('configured')
        self.g.reason='identification settings accepted; plan/run/batch required'
    def expand_selection(self,value):
        if isinstance(value,list):return value
        if value=='ready':
            if not self.plan_summary:raise ValueError('run plan first; no ready selection available')
            return list(self.plan_summary.get('ready_indices',[]))
        if value=='elbows':return [i for i,n in enumerate(self.joints,1) if 'elbow' in n]
        if value=='legs_shoulders':return [i for i,n in enumerate(self.joints,1) if n in SHOULDER_ROLL_STARTUP]+[i for i,n in enumerate(self.joints,1) if n in self.groups.get('leg',[])]
        if value=='legs':return [i for i,n in enumerate(self.joints,1) if n in self.groups.get('leg',[])]
        if value=='arms':return [i for i,n in enumerate(self.joints,1) if n in self.groups.get('arm',[])]
        if value=='upper':return [i for i,n in enumerate(self.joints,1) if any(n in self.groups.get(g,[]) for g in ('arm','head','waist'))]
        raise ValueError('select indices, upper, arms, elbows, or ready (explicit selection of valid joints after plan)')
    def _checkpoint(self,status):
        if not self.sweep_name or self.suppress_checkpoint:return
        value=dict(checkpoint_schema=1,sweep_name=self.sweep_name,requested_indices=list(self.sweep_requested),status=status,configuration=self.snapshot(),reference=copy.deepcopy(self.sweep_reference),completed_keys=sorted(self.sweep_completed),results=copy.deepcopy(self.sweep_results),updated_wall_ns=time.time_ns())
        self.g.recorder.submit('json',self.g.dir.parent.parent/'sweeps'/(self.sweep_name+'.json'),value)
    def _context_changes(self,positions):
        if not self.sweep_reference:return []
        changes=[]
        for name,old in self.sweep_reference.items():
            if name not in self.g.seed or name not in positions:changes.append(name+': missing reference context');continue
            new=self.g.seed[name]
            if new['stiffness']!=old['stiffness'] or new['damping']!=old['damping']:changes.append(f'{name}: official hold gains changed {old["stiffness"]}/{old["damping"]} -> {new["stiffness"]}/{new["damping"]}')
            if self.g.phase!='PREPARED' and abs(positions[name]-old['position'])>.02:changes.append(f'{name}: takeover pose changed by {positions[name]-old["position"]:+.4f}rad (>0.02rad comparison tolerance)')
        return changes
    def plan(self,selected=None):
        positions={n:v[0] for n,v in self.g.data.items()} if self.g.phase=='PREPARED' else {n:v['position'] for n,v in self.g.seed.items()}
        projected=[]
        if self.g.phase=='PREPARED':
            for name in SHOULDER_ROLL_STARTUP:
                if name in positions:
                    try:target=startup_hold_position(name,positions[name],self.limits[name])
                    except ValueError:continue
                    if target!=positions[name]:positions[name]=target;projected.append(name)
        plan=make_plan(selected or self.selected,self.profiles,self.joints,self.limits,positions,self.g.seed,gain_source=self.gain_source,completed=self.sweep_completed)
        changes=self._context_changes(positions);plan['context_changes']=changes;plan['pose_comparison_deferred']=bool(self.sweep_reference) and self.g.phase=='PREPARED'
        if changes:plan['valid']=False;plan['errors'].extend(changes)
        self.plan_summary=dict(valid=plan['valid'],errors=plan['errors'],ready_indices=plan['ready_indices'],total_trial_count=plan['total_trial_count'],completed_trial_count=plan['completed_trial_count'],trial_count=plan['trial_count'],batch_count=plan['batch_count'],gain_source=self.gain_source,batches=[dict(number=i+1,indices=[e['joint_index'] for e in b['entries']],steps=[dict(joint_index=e['joint_index'],frequency_hz=e['parameters']['frequency'],kp=e['parameters']['kp'],kd=e['parameters']['kd'],gain_origin=e['gain_origin']) for e in b['entries']],worst_case_s=b['worst_case_s']) for i,b in enumerate(plan['batches'])],support='fully_weight_bearing_hoist',preview_path=str(self.g.dir/'plan.json'),projected_startup_shoulders=projected,sweep_name=self.sweep_name,all_worst_case_s=sum(b['worst_case_s'] for b in plan['batches']))
        self.g.recorder.submit('json',self.g.dir/'plan.json',plan);return plan
    def start(self,batch_number=None):
        self.ensure_editable()
        if self.mode!='identify':raise ValueError('batch requires mode identify')
        if self.g.phase not in ('HOLD','COMPLETE'):raise ValueError('identify run/batch requires HOLD/COMPLETE')
        plan=self.plan(None if batch_number is not None else [self.joints.index(self.g.target)+1])
        if not plan['valid']:raise ValueError('; '.join(plan['errors']))
        if not plan['batches']:raise ValueError('all configured sweep steps are already complete')
        number=batch_number if batch_number is not None else 1
        if number!='all' and (type(number) is not int or not 1<=number<=len(plan['batches'])):raise ValueError('invalid batch number')
        if batch_number is None and len(plan['batches'])!=1:raise ValueError('current joint repeats need multiple batches; use plan and batch N')
        elapsed=time.monotonic()-self.g.started
        if number=='all':
            chunk=dict(entries=[e for b in plan['batches'] for e in b['entries']],worst_case_s=sum(b['worst_case_s'] for b in plan['batches']))
            needed=elapsed+chunk['worst_case_s']+RECOVERY_RESERVE+10.
            if needed>MAX_BATCH_SESSION_S:raise ValueError('whole batch exceeds bounded 1200s session; select fewer joints')
            self.g.session_limit_s=max(getattr(self.g,'session_limit_s',SESSION_LIMIT_S),needed)
        else:chunk=plan['batches'][number-1]
        remaining=getattr(self.g,'session_limit_s',SESSION_LIMIT_S)-elapsed-RECOVERY_RESERVE
        if chunk['worst_case_s']>remaining:raise ValueError(f'batch needs up to {chunk["worst_case_s"]:.1f}s; session has {remaining:.1f}s usable. Restore and take over a new session.')
        # Freeze this batch configuration. No automatic crossing into another takeover.
        if self.sweep_name and self.sweep_reference is None:self.sweep_reference=copy.deepcopy(self.g.seed)
        self._checkpoint('running')
        self.stability_ranges={}
        for i,name in enumerate(self.joints,1):
            profile=self.profiles.get(str(i),{})
            default=.005 if self.sweep_name and ('wrist_pitch_joint' in name or 'wrist_roll_joint' in name) else DEFAULTS['stability_range']
            self.stability_ranges[name]=validate(dict(profile,stability_range=profile.get('stability_range',default)))['stability_range']
        self.pending=copy.deepcopy(chunk['entries']);self.batch_active=True;self.history.clear();self.completed_at=None
        self.batch_path=self.g.dir/f'batch_{self.g.trial_count+1:03d}'
        self.manifest=dict(schema_version=1,status='running',batch_number=number,plan=chunk,started_wall_ns=time.time_ns(),support='fully_weight_bearing_hoist',transition_stability_ranges_rad=dict(self.stability_ranges),trials=[],reason='')
        self._save_manifest();self._next()
    def _save_manifest(self):
        if self.batch_path:self.g.recorder.submit('json',self.batch_path/'manifest.json',copy.deepcopy(self.manifest))
    def _next(self):
        entry=self.pending.pop(0);self.current_entry=entry;p=entry['parameters'];self.active_wave=Excitation(p);g=self.g
        g.target=entry['joint_name'];g.settings=dict(test_kp=p['kp'],test_kd=p['kd'],offset_rad=p['amplitude']*(-1 if p['direction']=='negative' else 1))
        g.open_trial(dict(mode='identify',profile=p['profile'],parameters=p,trajectory=self.active_wave.info(),repeat=entry['repeat'],batch_directory=str(self.batch_path),support='fully_weight_bearing_hoist',gain_source=entry['gain_source'],gain_origin=entry['gain_origin'],step_key=entry['step_key'],sweep_name=self.sweep_name))
        self.manifest['trials'].append(dict(path=str(g.trial_path),joint_index=entry['joint_index'],joint_name=entry['joint_name'],status='running'))
        self._save_manifest();self.completed_at=None
    def _finish_batch(self):
        self.batch_active=False;self.manifest['status']='complete';self.manifest['ended_wall_ns']=time.time_ns()
        self.manifest['final_stability_check']='not required: no subsequent excitation'
        self._save_manifest();self._checkpoint('batch_complete');self.g.reason='identification batch complete; original hold gains restored; r to recover MC'
    def complete(self,now):
        self.completed_at=now;self.completed_trials.append(str(self.g.trial_path));self.manifest['trials'][-1]['status']='complete';self._save_manifest()
        if self.sweep_name:
            self.sweep_completed.add(self.current_entry['step_key']);self.sweep_results.append(dict(step_key=self.current_entry['step_key'],path=str(self.g.trial_path),joint_index=self.current_entry['joint_index'],frequency_hz=self.current_entry['parameters']['frequency'],status='complete'));self._checkpoint('running')
        if not self.pending:self._finish_batch()
    def observe(self,now):
        if not self.batch_active:return
        if self.g.phase in ('DAMPED','CONFLICT','DETACHED'):self.abort(self.g.reason);return
        self.history.append((now,tuple(self.g.data[n][0] for n in self.joints)))
        while self.history and now-self.history[0][0]>STABLE_WINDOW+.05:self.history.popleft()
        if self.g.phase!='COMPLETE' or self.completed_at is None:return
        if not self.pending:self._finish_batch();return
        relevant={self.g.target,self.pending[0]['joint_name']}
        checked={name for names in self.groups.values() if relevant.intersection(names) for name in names}
        span=now-self.history[0][0] if self.history else 0.
        ranges={name:max(x[1][self.joints.index(name)] for x in self.history)-min(x[1][self.joints.index(name)] for x in self.history) for name in checked} if self.history else {}
        blockers={name:dict(range_rad=value,threshold_rad=self.stability_ranges[name]) for name,value in ranges.items() if value>self.stability_ranges[name]}
        self.settle_report=dict(checked_joints=sorted(checked),window_span_s=span,blockers=blockers,ranges_rad=ranges,thresholds_rad={name:self.stability_ranges[name] for name in checked})
        wait=now-self.completed_at;required=self.active_wave.p['settle_time']
        if wait>=SETTLE_TIMEOUT:
            detail=', '.join(f'{name} range={v["range_rad"]:.6f} > {v["threshold_rad"]:.6f}rad' for name,v in sorted(blockers.items(),key=lambda x:x[1]['range_rad'],reverse=True)) or 'insufficient fresh stable samples'
            self.manifest['settle_failure']=copy.deepcopy(self.settle_report)
            self.g.recorder.submit('json',self.batch_path/'settle_failed.json',dict(wait_s=wait,**self.settle_report))
            reason='position settle timeout: '+detail;self.abort(reason);self.g.damp(reason);return
        if wait>=required and span>=STABLE_WINDOW and not blockers and self.g.fresh():
            self.manifest.setdefault('transitions',[]).append(dict(wait_s=wait,**copy.deepcopy(self.settle_report)));self._next()
    def abort(self,reason):
        if not self.batch_active:return
        self.batch_active=False;self.pending=[];self.manifest['status']='aborted';self.manifest['reason']=reason;self.manifest['ended_wall_ns']=time.time_ns()
        if self.manifest['trials'] and self.manifest['trials'][-1]['status']=='running':self.manifest['trials'][-1]['status']='aborted'
        self._save_manifest();self._checkpoint('aborted')
    def status(self):
        params={}
        for i in self.selected:
            name=self.joints[i-1];seed=self.g.seed.get(name,{});p=dict(kp=seed.get('stiffness',0.),kd=seed.get('damping',0.));p.update(self.profiles.get(str(i),{}))
            if self.gain_source!='manual':p.update(resolved_gains(self.gain_source,name,seed)[0])
            params[str(i)]=validate(p)
        return dict(configuration=self.snapshot(),gain_source=self.gain_source,plan=self.plan_summary,settle_report=self.settle_report,batch_active=self.batch_active,batch_status=self.manifest['status'] if self.manifest else None,batch_directory=str(self.batch_path) if self.batch_path else None,pending_trials=len(self.pending),completed_trials=list(self.completed_trials),parameters=params,sweep_name=self.sweep_name,sweep_requested_indices=list(self.sweep_requested),excluded_indices=[i for i in self.sweep_requested if i not in self.selected],sweep_completed_steps=len(self.sweep_completed),checkpoint_path=str(self.g.dir.parent.parent/'sweeps'/(self.sweep_name+'.json')) if self.sweep_name else None)


# Analyses are descriptive: no torque calibration, inertia estimate, or sensor delay claims.
def _fit_sinusoid(times,values,frequency):
    omega=2*math.pi*frequency;bases=[(1.,math.sin(omega*t),math.cos(omega*t)) for t in times]
    matrix=[[sum(b[i]*b[j] for b in bases) for j in range(3)]+[sum(b[i]*v for b,v in zip(bases,values))] for i in range(3)]
    for i in range(3):
        pivot=max(range(i,3),key=lambda k:abs(matrix[k][i]));matrix[i],matrix[pivot]=matrix[pivot],matrix[i]
        if abs(matrix[i][i])<1e-10:return None
        v=matrix[i][i];matrix[i]=[x/v for x in matrix[i]]
        for j in range(3):
            if j!=i:
                v=matrix[j][i];matrix[j]=[a-v*b for a,b in zip(matrix[j],matrix[i])]
    coefficients=[matrix[i][3] for i in range(3)];pred=[sum(a*b for a,b in zip(coefficients,b)) for b in bases];mean=statistics.mean(values);total=sum((v-mean)**2 for v in values)
    return dict(amplitude=math.hypot(coefficients[1],coefficients[2]),phase_rad=math.atan2(coefficients[2],coefficients[1]),r_squared=1-sum((v-p)**2 for v,p in zip(values,pred))/total if total>1e-14 else None)

def analyze_identification(directory):
    meta=json.loads((directory/'settings.json').read_text())
    with (directory/'trace.csv').open() as source:rows=[r for r in csv.DictReader(source) if r['phase']=='TRIAL']
    if not rows:raise ValueError('no identification feedback')
    errors=[float(r['q'])-float(r['target']) for r in rows]
    result=dict(mode='identify',joint_index=meta['joint_index'],joint_name=meta['joint_name'],profile=meta['profile'],parameters=meta['parameters'],samples=len(rows),rmse_rad=math.sqrt(statistics.mean(e*e for e in errors)),max_abs_error_rad=max(map(abs,errors)),max_receive_age_ms=1000*max(float(r['max_state_age_s']) for r in rows),limitations=['effort is uncalibrated feedback; not exact actuator torque','header timestamp is message time; not proven sensor sample time','closed-loop supported-pose response; not a full-body inertial model','no saturation/deadzone/friction coefficient is inferred automatically'])
    plateaus={}
    for stage in sorted(set(r['stage'] for r in rows)):
        v=[r for r in rows if r['stage']==stage]
        if stage.endswith(('_hold','_returned')) or stage=='baseline_settle':
            # Analyze the last half of each plateau to reduce transition contamination.
            v=v[len(v)//2:];q=[float(r['q']) for r in v];target=[float(r['target']) for r in v]
            plateaus[stage]=dict(mean_q=statistics.mean(q),mean_target=statistics.mean(target),mean_error=statistics.mean(a-b for a,b in zip(q,target)),position_range=max(q)-min(q),mean_effort_feedback=statistics.mean(float(r['effort']) for r in v))
    result['plateaus']=plateaus
    if meta['profile']=='chirp':
        v=[r for r in rows if r['stage']=='chirp'];q=[float(r['q']) for r in v];target=[float(r['target']) for r in v]
        result['chirp_response']=dict(frequency_start_hz=meta['parameters']['frequency'],frequency_end_hz=meta['parameters']['frequency_end'],duration_s=meta['parameters']['sweep_time'],samples=len(v),position_range_rad=max(q)-min(q) if q else None,target_range_rad=max(target)-min(target) if target else None,distinct_positions=len(set(q)),status='recorded_for_response_review',note='No single-frequency phase fitted to chirp; drift and gain transients require separate review.')
        result['analysis_version']='chirp_response_v1'
    if meta['profile']=='dynamic':
        v=[r for r in rows if r['stage']=='dynamic'];f=float(meta['parameters']['frequency']);period=1/f
        trajectory=meta['trajectory'];motion_start=float(trajectory['motion_start_s']);duration=float(trajectory['motion_duration_s']);fade=min(period,duration/2)
        steady_start=motion_start+fade;steady_end=motion_start+duration-fade
        def fit_window(samples,label,a,b):
            fit=dict(status='insufficient_samples',window=label,start_s=a,end_s=b,samples=len(samples),input=None,output=None,note='Closed-loop phase response, not separated sensor/controller delay.')
            if len(samples)<20:return fit
            times=[float(r['trial_elapsed_s']) for r in samples];intervals=sorted(t2-t1 for t1,t2 in zip(times,times[1:]) if t2>t1)
            tolerance=max(.05,2*statistics.median(intervals)) if intervals else .05
            if b>a and (times[0]>a+tolerance or times[-1]<b-tolerance):fit['status']='incomplete_window';return fit
            u=_fit_sinusoid(times,[float(r['target']) for r in samples],f);y=_fit_sinusoid(times,[float(r['q']) for r in samples],f)
            fit.update(input=u,output=y,mean_target_error_rad=statistics.mean(float(r['q'])-float(r['target']) for r in samples))
            if not u or not y or u['amplitude']<=1e-8:fit['status']='insufficient_excitation';return fit
            fit.update(status='available',gain=y['amplitude']/u['amplitude'])
            if y['amplitude']<=1e-8 or y['r_squared'] is None:fit['status']='insufficient_response';return fit
            phase=(y['phase_rad']-u['phase_rad']+math.pi)%(2*math.pi)-math.pi
            fit.update(phase_difference_rad=phase,apparent_lag_s=-phase/(2*math.pi*f) if phase<=0 else None)
            return fit
        result['whole_dynamic_fit']=fit_window(v,'whole_dynamic_with_envelope',motion_start,motion_start+duration)
        steady=[r for r in v if steady_start<=float(r['trial_elapsed_s'])<steady_end]
        if steady_end-steady_start<2*period-1e-9:
            result['single_frequency_fit']=dict(status='insufficient_constant_cycles',window='constant_amplitude',start_s=steady_start,end_s=steady_end,samples=len(steady),input=None,output=None,note='Need at least two constant-amplitude cycles; choose at least four total cycles. Whole-window fit is reference only.')
        else:result['single_frequency_fit']=fit_window(steady,'constant_amplitude',steady_start,steady_end)
        result['constant_cycle_fits']=[]
        count=max(0,int((steady_end-steady_start)/period+1e-8))
        for i in range(count):
            a=steady_start+i*period;b=a+period;cycle=[r for r in steady if a<=float(r['trial_elapsed_s'])<b]
            item=fit_window(cycle,'constant_cycle',a,b);item['cycle_number']=i+2;result['constant_cycle_fits'].append(item)
        result['analysis_version']='constant_amplitude_v1'
    path=directory/'full_body.csv'
    if path.exists():
        ranges={}
        with path.open() as source:
            for r in csv.DictReader(source):
                if r.get('phase')!='TRIAL':continue
                for name,value in r.items():
                    if name.endswith('.position') and value:
                        q=float(value);lo,hi=ranges.get(name,(q,q));ranges[name]=(min(lo,q),max(hi,q))
        result['full_body_position_ranges_rad']={name[:-9]:hi-lo for name,(lo,hi) in ranges.items()}
    return result

def parse_ident_command(parts):
    """Pure helper used by the local terminal; no actions or I/O."""
    command=parts[0].lower() if parts else ''
    if command=='mode' and len(parts)==2:return dict(command='mode',value=parts[1])
    if command=='select' and len(parts)>1:return dict(command='select',value=parts[1] if len(parts)==2 and parts[1] in ('upper','arms','elbows','legs','ready') else [int(v) for v in parts[1:]])
    if command=='sweep' and len(parts)==2:return dict(command='sweep',value=parts[1])
    if command=='gains' and len(parts)==2:return dict(command='gains',value=parts[1])
    if command=='frequencies' and len(parts)>1:return dict(command='frequencies',value=[float(v) for v in parts[1:]])
    if command=='resume' and len(parts)==2:return dict(command='resume',name=parts[1])
    if command=='profile' and len(parts)==2:return dict(command='profile',value=parts[1])
    if command=='set' and len(parts)==3:return dict(command='set',key=parts[1],value=parts[2] if parts[1] in ('direction','profile') else float(parts[2]))
    if command=='batch' and len(parts) in (1,2):return dict(command='batch',number=('all' if parts[1]=='all' else int(parts[1])) if len(parts)==2 else 1)
    if command in ('save','load') and len(parts)==2:return dict(command=command,name=parts[1])
    raise ValueError('Usage: mode pd/identify | select N ... | profile static/dynamic | set PARAM VALUE | batch [N] | save/load NAME')

def summarize_batch(directory,wait_seconds=10.):
    manifest=json.loads((directory/'manifest.json').read_text());deadline=time.monotonic()+wait_seconds;summary=[]
    for entry in manifest['trials']:
        path=Path(entry['path'])/'analysis.json'
        while entry['status']=='complete' and not path.exists() and time.monotonic()<deadline:time.sleep(.05)
        row={k:entry[k] for k in ('joint_index','joint_name','status','path')}
        if path.exists():
            analysis=json.loads(path.read_text());row.update({k:analysis.get(k) for k in ('profile','parameters','rmse_rad','max_abs_error_rad','max_receive_age_ms','plateaus','single_frequency_fit','whole_dynamic_fit','constant_cycle_fits','chirp_response','analysis_version')})
        else:row['analysis_missing']=True
        summary.append(row)
    return dict(schema_version=1,status=manifest['status'],reason=manifest.get('reason',''),support=manifest['support'],planned_trials=len(manifest['plan']['entries']),unstarted_trials=len(manifest['plan']['entries'])-len(manifest['trials']),trials=summary,note='Descriptive closed-loop data under recorded support; not calibrated friction/inertia identification.')

# Plain-text terminal presentation. Full machine-readable data stays in JSON files.
def joint_label(name):
    side='左' if name.startswith('left_') else '右' if name.startswith('right_') else ''
    key=name.removeprefix('left_').removeprefix('right_').removesuffix('_joint')
    labels={'shoulder_pitch':'肩俯仰','shoulder_roll':'肩侧摆','shoulder_yaw':'肩旋转','elbow':'肘','wrist_yaw':'腕旋转','wrist_pitch':'腕俯仰','wrist_roll':'腕侧摆','hip_pitch':'髋俯仰','hip_roll':'髋侧摆','hip_yaw':'髋旋转','knee':'膝','ankle_pitch':'踝俯仰','ankle_roll':'踝侧摆','head_yaw':'头旋转','head_pitch':'头俯仰','waist_yaw':'腰旋转','waist_pitch':'腰俯仰','waist_roll':'腰侧摆'}
    return side+labels.get(key,key)
def _number(value,digits=4):return '—' if value is None else f'{value:.{digits}g}'
def format_status(status,details=False):
    reason=status.get('reason','');ident=status.get('identification',{});config=ident.get('configuration',{});mode=config.get('mode','pd');index=status.get('selected_joint_index');name=status.get('selected_joint','');hold=status.get('hold_gains',{});test=status.get('test_settings',{})
    lines=[f'当前关节  {index or "?":>2}  {joint_label(name)} ({name})  |  模式：'+('辨识' if mode=='identify' else 'PD测试')]
    p=ident.get('parameters',{}).get(str(index),{})
    if mode=='identify' and not p:
        p=dict(DEFAULTS);p.update(config.get('profiles',{}).get(str(index),{}));p.setdefault('kp',hold.get('stiffness'));p.setdefault('kd',hold.get('damping'))
    if mode=='identify' and ident.get('gain_source')=='official':p=dict(p,kp=hold.get('stiffness'),kd=hold.get('damping'))
    kp=p.get('kp') if mode=='identify' else test.get('test_kp');kd=p.get('kd') if mode=='identify' else test.get('test_kd')
    lines.append(f'待测 PD   Kp={_number(kp)}  Kd={_number(kd)}  |  原保持 PD：{_number(hold.get("stiffness"))}/{_number(hold.get("damping"))}')
    if mode=='identify':
        lines.append('增益来源  '+('官方捕获（锁定）' if ident.get('gain_source')=='official' else GAIN_LABELS.get(ident.get('gain_source'),'手动设置')))
        profile='静态' if p.get('profile')=='static' else '动态';direction={'both':'双向','positive':'正向','negative':'反向'}.get(p.get('direction'),'?')
        text=f'{profile}{direction}  幅度={_number(p.get("amplitude"))} rad'
        if p.get('profile')=='chirp':text+=f'  连续扫频 {_number(p.get("frequency"))} → {_number(p.get("frequency_end"))} Hz  时长={_number(p.get("sweep_time"))} s  渐入渐出={_number(p.get("fade_time"))} s'
        if p.get('profile')=='dynamic':text+=('  频率表='+', '.join(_number(f) for f in p['frequencies'])+' Hz' if p.get('frequencies') else f'  频率={_number(p.get("frequency"))} Hz')+f'  周期={p.get("cycles")}'
        else:text+=f'  缓动={_number(p.get("ramp_time"))} s  保持={_number(p.get("hold_time"))} s'
        lines.append(text+f'  重复={p.get("repeats",1)}')
        selected=config.get('selected',[])
        if selected!=[index]:lines.append('批次选择  '+', '.join(map(str,selected))+'（run测试当前关节，batch执行计划）')
        if ident.get('sweep_name'):lines.append(f'扫频任务  {ident["sweep_name"]}  已记录完成 {ident.get("sweep_completed_steps",0)} 步')
        if ident.get('excluded_indices'):lines.append('显式未纳入当前选择的关节：'+', '.join(map(str,ident['excluded_indices'])))
        if ident.get('batch_active'):lines.append(f'批次执行中：剩余 {ident.get("pending_trials",0)} 个试验')
    else:lines.append(f'测试偏移  {_number(test.get("offset_rad"))} rad')
    if reason.startswith('REJECTED:'):lines.insert(0,'设置被拒绝：'+reason.removeprefix('REJECTED:').strip())
    if details:
        if status.get('remaining_session_s') is not None:lines.append(f'会话剩余  {status["remaining_session_s"]:.1f} s')
        for key,params in ident.get('parameters',{}).items():
            lines.append(f'配置 #{key}: Kp/Kd={_number(params.get("kp"))}/{_number(params.get("kd"))}  {params.get("profile")}  amplitude={_number(params.get("amplitude"))}  direction={params.get("direction")}  settle={_number(params.get("settle_time"))} s  stability={_number(params.get("stability_range"))} rad')
        if ident.get('checkpoint_path'):lines.append('断点文件  '+ident['checkpoint_path'])
        if status.get('trial_directory'):lines.append('记录目录  '+status['trial_directory'])
    return '\n'.join(lines)
def format_plan(status):
    reason=status.get('reason','');p=status.get('identification',{}).get('plan')
    if reason.startswith('REJECTED:'):return '计划请求被拒绝：'+reason.removeprefix('REJECTED:').strip()
    if not p:return '尚无计划，请先输入 plan。'
    lines=['计划检查  '+('通过' if p.get('valid') else '未通过')+f'  |  待执行 {p.get("trial_count",0)} 次，{p.get("batch_count",0)} 批']
    if p.get('gain_source'):lines.append('增益来源  '+GAIN_LABELS.get(p['gain_source'],'手动配置'))
    if p.get('completed_trial_count'):lines.append(f'已按断点排除 {p["completed_trial_count"]} 个完成步骤')
    if p.get('projected_startup_shoulders'):lines.append('双肩roll按接管后的准备目标预检查；HOLD后启动前重新校验。')
    for e in p.get('errors',[]):lines.append('  × '+e)
    if not p.get('valid') and p.get('ready_indices'):lines.append('满足轨迹条件的关节：'+', '.join(map(str,p['ready_indices']))+'；如需仅选它们，显式输入 select ready 后重新 plan（不会自动跳过）。')
    for batch in p.get('batches',[]):
        steps=batch.get('steps',[])
        route=' → '.join(f'#{v["joint_index"]}@{_number(v["frequency_hz"])}Hz(PD {_number(v["kp"])}/{_number(v["kd"])}{" 沿用捕获值" if (v.get("gain_origin") or {}).get("fallback") else ""})' for v in steps) if steps else ', '.join(map(str,batch['indices']))
        lines.append(f'  批次 {batch["number"]}：'+route+f'  最长 {batch["worst_case_s"]:.1f} s（含等待）')
    if p.get('all_worst_case_s') is not None:lines.append(f'整批 batch all：最坏 {p["all_worst_case_s"]:.1f} s（含等待）；启动时按总预算延长期限，硬上限1200 s。')
    if p.get('sweep_name'):lines.append('续测名称  '+p['sweep_name'])
    lines.append('完整计划  '+str(p.get('preview_path','')));return '\n'.join(lines)

def format_result(result,path):
    name=result.get('joint_name','');lines=[f'RESULT  #{result.get("joint_index","?")} {joint_label(name)}  |  '+('辨识' if result.get('mode')=='identify' else 'PD测试')]
    lines.append(f'跟踪误差  RMSE={_number(result.get("rmse_rad"),5)} rad  最大={_number(result.get("max_abs_error_rad"),5)} rad  |  接收年龄最大={_number(result.get("max_receive_age_ms"))} ms')
    if result.get('profile')=='static':
        labels={'baseline_settle':'起始保持','positive_hold':'正向保持','positive_returned':'正向返回','negative_hold':'反向保持','negative_returned':'反向返回'}
        for key,label in labels.items():
            v=result.get('plateaus',{}).get(key)
            if v:lines.append(f'  {label}：目标误差={v["mean_error"]:+.5f} rad  位置波动={v["position_range"]:.5f} rad')
    elif result.get('profile')=='chirp':
        v=result.get('chirp_response',{});lines.append(f'连续扫频  {_number(v.get("frequency_start_hz"))} → {_number(v.get("frequency_end_hz"))} Hz  实测位置范围={_number(v.get("position_range_rad"),5)} rad  不同位置值={v.get("distinct_positions",0)}');lines.append('注：记录待核对，不将连续扫频套用单频相位拟合。')
    elif result.get('profile')=='dynamic':
        fit=result.get('single_frequency_fit',{});output=fit.get('output') or {}
        if fit.get('status') not in (None,'available'):
            labels={'insufficient_constant_cycles':'恒幅周期不足，至少需要2个（总周期建议≥4）','insufficient_samples':'采样数不足','incomplete_window':'恒幅段记录不完整','insufficient_excitation':'输入激励不足','insufficient_response':'输出响应不足'}
            lines.append('恒幅段拟合  '+labels.get(fit.get('status'),fit['status']))
        else:lines.append(f'恒幅段拟合  增益={_number(fit.get("gain"))}  相位差={_number(math.degrees(fit["phase_difference_rad"]) if fit.get("phase_difference_rad") is not None else None)}°  R²={_number(output.get("r_squared"))}')
        full=result.get('whole_dynamic_fit',{});full_y=full.get('output') or {}
        if full:lines.append(f'整段参考    增益={_number(full.get("gain"))}  R²={_number(full_y.get("r_squared"))}（含渐入渐出）')
        lines.append('注：相位是闭环响应特征，不是已分离的传感器延迟。')
    else:lines.append(f'实测位移  {_number(result.get("measured_excursion_rad"),5)} rad  |  返回残差={_number(result.get("return_residual_rad"),5)} rad')
    lines.append('记录目录  '+str(path));return '\n'.join(lines)
