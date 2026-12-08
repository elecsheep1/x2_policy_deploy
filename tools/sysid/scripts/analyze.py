#!/usr/bin/env python3
"""Offline CSV diagnostics. Requires numpy; matplotlib only for --plot."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np


def read(path):
    with path.open(newline='') as f:return list(csv.DictReader(f))

def stats(values):
    a=np.asarray(values,dtype=float);finite=a[np.isfinite(a)]
    if not len(finite):return {'count':len(a),'nonfinite':len(a)}
    return dict(count=len(a),nonfinite=int(len(a)-len(finite)),mean=float(finite.mean()),std=float(finite.std()),min=float(finite.min()),max=float(finite.max()),p50=float(np.percentile(finite,50)),p95=float(np.percentile(finite,95)),p99=float(np.percentile(finite,99)))

def harmonic(t,y,f):
    t=np.asarray(t);y=np.asarray(y);a=np.column_stack([np.ones(len(t)),np.sin(2*np.pi*f*t),np.cos(2*np.pi*f*t)])
    coef=np.linalg.lstsq(a,y,rcond=None)[0];return float(np.hypot(coef[1],coef[2])),float(np.arctan2(coef[2],coef[1])),float(np.sqrt(np.mean((a@coef-y)**2)))

def analyze(directory,commands=None,plot=False):
    result={'directory':str(directory),'topics':{},'warnings':[]};allrows={}
    for name in ('arm','leg','waist','imu_torso','imu_chest'):
        path=directory/(name+'.csv')
        if not path.exists():result['warnings'].append(f'missing {name}');continue
        rows=read(path);allrows[name]=rows
        if not rows:result['topics'][name]={'messages':0};result['warnings'].append(f'no messages: {name}');continue
        messages={int(r['receive_steady_ns']):r for r in rows};times=np.array(sorted(messages),dtype=np.int64);dt=np.diff(times)*1e-6
        out={'messages':len(times),'receive_interval_ms':stats(dt),'receive_hz':float(1e9*(len(times)-1)/(times[-1]-times[0])) if len(times)>1 else None}
        if name in ('arm','leg','waist'):
            seq=[int(messages[int(t)]['sequence']) for t in times];deltas=[(b-a)&0xffffffff for a,b in zip(seq,seq[1:])]
            out['sequence_duplicate']=sum(x==0 for x in deltas);out['sequence_gap_candidates']=sum(x-1 for x in deltas if 1<x<1000000);out['sequence_reset_or_large_jump']=sum(x>=1000000 for x in deltas)
            out['group_nonzero_state_messages']=sum(int(r['group_state'])!=0 for r in messages.values())
            out['joints']={}
            for joint in sorted({r['joint_name'] for r in rows if int(r['joint_index'])>=0}):
                jr=[r for r in rows if r['joint_name']==joint];out['joints'][joint]={k:stats([float(r[k]) for r in jr]) for k in ('position','velocity','effort')};out['joints'][joint]['error_rows']=sum(int(r['error_code'])!=0 for r in jr)
        else:
            out['signals']={k:stats([float(r[k]) for r in rows]) for k in ('wx','wy','wz','ax','ay','az')}
            out['quaternion_norm']=stats([math.sqrt(sum(float(r[k])**2 for k in ('qx','qy','qz','qw'))) for r in rows])
        result['topics'][name]=out
    if commands:
        meta=dict(line.split('=',1) for line in (commands/'test.txt').read_text().splitlines() if '=' in line)
        cr=read(commands/'commands.csv');joint=meta['joint'];cr=[r for r in cr if r['joint_name']==joint]
        executed=all(int(r['executed'])==1 for r in cr) and bool(cr)
        result['probe']={'joint':joint,'executed':executed}
        if not executed:result['warnings'].append('PREVIEW: command targets were NOT sent; no response fit')
        elif cr:
            state=[r for r in allrows.get(meta['group'],[]) if r['joint_name']==joint]
            if not state:raise ValueError('No matching state joint')
            origin=int(cr[0]['send_steady_ns'])/1e9-float(cr[0]['elapsed_s']);warm=float(meta['warmup_s']);ramp=float(meta['ramp_s']);test=float(meta['test_s']);f=float(meta['frequency'])
            ct=np.array([int(r['send_steady_ns'])/1e9-origin for r in cr]);cq=np.array([float(r['position']) for r in cr]);st=np.array([int(r['receive_steady_ns'])/1e9-origin for r in state]);sq=np.array([float(r['position']) for r in state]);valid=np.isfinite(sq)&(st>=ct[0])&(st<=ct[-1]);sv=np.interp(st[valid],ct,cq)
            result['probe']['tracking_error']=stats(sq[valid]-sv)
            cm=(ct>=warm+ramp)&(ct<=warm+ramp+test)&np.array([r['phase']=='running' for r in cr]);sm=(st>=warm+ramp)&(st<=warm+ramp+test)&np.isfinite(sq)
            if cm.sum()>=10 and sm.sum()>=10 and test*f>=2:
                ca,cp,ce=harmonic(ct[cm],cq[cm],f);sa,sp,se=harmonic(st[sm],sq[sm],f);phase=(sp-cp+np.pi)%(2*np.pi)-np.pi
                result['probe'].update(frequency_hz=f,amplitude_ratio=sa/ca if ca>1e-9 else None,phase_deg=float(np.degrees(phase)),apparent_phase_lag_ms=float(-phase/(2*np.pi*f)*1000),command_fit_rms=ce,state_fit_rms=se)
            else:result['warnings'].append('Not enough steady excitation for response fit (>=2 cycles required)')
            if plot:
                import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
                fig,ax=plt.subplots(2,1,sharex=True,figsize=(10,6));ax[0].plot(ct,cq,label='sent target');ax[0].plot(st,sq,label='received position');ax[0].legend();ax[0].set_ylabel('rad');ax[1].plot(st[valid],sq[valid]-sv);ax[1].set_ylabel('error / rad');ax[1].set_xlabel('elapsed / s');fig.tight_layout();fig.savefig(directory/'tracking.png',dpi=160);plt.close(fig)
    result['warnings'].extend(['Sequence gaps require verified producer sequence semantics; not proof of DDS loss.','Timing uses callback receipt, not hardware sample time. Phase lag includes controller/sensor/transport effects and is not a unique pure delay.','Position response alone does not uniquely identify inertia, friction and PD gains.'])
    path=directory/'analysis.json';path.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n');return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--commands',type=Path);p.add_argument('--plot',action='store_true');a=p.parse_args();r=analyze(a.directory,a.commands,a.plot)
    for name,d in r['topics'].items():print(name,d.get('messages'),d.get('receive_hz'),'Hz')
    print(json.dumps(r.get('probe',{}),ensure_ascii=False,indent=2));print('Saved',a.directory/'analysis.json')
