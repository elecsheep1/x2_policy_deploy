"""Offline supported-pose response audit; inertia fits are diagnostics, not identified parameters."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('directory',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
results=[]
def span(v):return float(np.ptp(v)) if len(v) else None
def window(rows,stage):return [r for r in rows if r['stage']==stage]
def col(rows,key):return np.array([float(r[key]) for r in rows])
for d in sorted(a.directory.glob('trial_*')):
 meta=json.loads((d/'settings.json').read_text());rows=[r for r in csv.DictReader((d/'trace.csv').open()) if r['phase']=='TRIAL'];st=window(rows,'baseline_settle');t=col(st,'trial_elapsed_s');st=[r for r in st if float(r['trial_elapsed_s'])>=max(t)-2];err=col(st,'q')-col(st,'target');q=col(st,'q');tt=col(st,'trial_elapsed_s');slope=float(np.polyfit(tt-tt[0],q,1)[0]);v=window(rows,'chirp');x=col(v,'trial_elapsed_s')-meta['trajectory']['motion_start_s'];y=col(v,'q');u=col(v,'target');eff=col(v,'effort');cycles=meta['parameters']['frequency']*x+.5*(meta['parameters']['frequency_end']-meta['parameters']['frequency'])/meta['parameters']['sweep_time']*x*x;cycle_rows=[]
 for k in sorted(set(cycles.astype(int))):
  mask=(cycles>=k)&(cycles<k+1);ys=y[mask];xs=x[mask];us=u[mask]
  if xs[0]<meta['parameters']['fade_time']-.03 or xs[-1]>meta['parameters']['sweep_time']-meta['parameters']['fade_time']+.03:continue
  diff=np.diff(ys);cycle_rows.append(dict(cycle=int(k),q_peak_to_peak=span(ys),target_peak_to_peak=span(us),net_drift=float(ys[-1]-ys[0]),up_steps=int(sum(diff>1e-8)),down_steps=int(sum(diff< -1e-8))))
 # Local polynomial derivatives with three smoothing windows; omit endpoints and fades.
 grid=np.arange(x[0],x[-1],.02);yg=np.interp(grid,x,y);eg=np.interp(grid,x,eff);diagnostics=[]
 for seconds in [.3,.6,1.]:
  half=int(seconds/.02/2);tau=np.arange(-half,half+1)*.02;pinv=np.linalg.pinv(np.column_stack([tau**i for i in range(4)]));vel=np.convolve(yg,pinv[1][::-1],mode='valid');acc=np.convolve(yg,(2*pinv[2])[::-1],mode='valid');center=grid[half:-half];qc=yg[half:-half];ec=eg[half:-half];mask=(center>=meta['parameters']['fade_time'])&(center<=meta['parameters']['sweep_time']-meta['parameters']['fade_time']);vel=vel[mask];acc=acc[mask];qc=qc[mask];ec=ec[mask]
  design=np.column_stack([acc,vel,np.sign(vel),qc,np.ones(len(qc))]);coef=np.linalg.lstsq(design,ec,rcond=None)[0];scale=np.std(design[:,:4],axis=0);normalized=np.column_stack([(design[:,:4]-np.mean(design[:,:4],axis=0))/np.maximum(scale,1e-12),np.ones(len(qc))]);cond=float(np.linalg.cond(normalized));pred=design@coef
  diagnostics.append(dict(smoothing_s=seconds,apparent_acceleration_coefficient=float(coef[0]),acceleration_rms=float(np.sqrt(np.mean(acc**2))),normalized_condition_number=cond,regression_r2=float(1-np.sum((pred-ec)**2)/max(np.sum((ec-np.mean(ec))**2),1e-20))))
 n=meta['joint_name'];coupling={};errors=set();total=0
 with (d/'full_body.csv').open() as f:
  for r in csv.DictReader(f):
   if r['phase']!='TRIAL' or r['stage']!='chirp':continue
   total+=1
   for key,value in r.items():
    if key.endswith('.error_code') and int(value):errors.add(key)
    if key.endswith('.position'):
     value=float(value);lo,hi=coupling.get(key,(value,value));coupling[key]=(min(lo,value),max(hi,value))
 other=sorted(((key[:-9],hi-lo) for key,(lo,hi) in coupling.items() if key!=n+'.position'),key=lambda z:z[1],reverse=True)[:3]
 row=dict(trial=d.name,joint_index=meta['joint_index'],joint=n,kp=meta['parameters']['kp'],kd=meta['parameters']['kd'],hold_error_q_minus_target_rad=float(np.mean(err)),hold_error_deg=float(np.mean(err)*180/math.pi),hold_position_range_rad=span(q),hold_drift_rad_s=slope,hold_effort_mean=float(np.mean(col(st,'effort'))),chirp_position_range_rad=span(y),chirp_net_drift_rad=float(y[-1]-y[0]),chirp_rmse_rad=float(np.sqrt(np.mean((y-u)**2))),max_receive_age_ms=float(max(col(rows,'max_state_age_s'))*1000),constant_envelope_cycles=cycle_rows,largest_other_joint_ranges=other,nonzero_error_fields=sorted(errors),inertia_regression_diagnostics=diagnostics,inertia_identified=False)
 results.append(row)
report=dict(session=str(a.directory),count=len(results),error_convention='q_measured - q_command',static_window='last 2 seconds of baseline_settle, at test PD before chirp; finite-window hold error, not proven equilibrium',inertia_conclusion='Not identified: uncalibrated effort, gravity/friction/coupling unknown, narrow low-frequency closed-loop data; derivative regression coefficients are diagnostic only.',joints=results)
(a.output/'analysis.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
keys=['joint_index','joint','kp','kd','hold_error_q_minus_target_rad','hold_error_deg','hold_position_range_rad','hold_drift_rad_s','chirp_position_range_rad','chirp_net_drift_rad','chirp_rmse_rad','max_receive_age_ms']
with (a.output/'joint_errors.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows({k:r[k] for k in keys} for r in results)
for r in results:print(r['joint_index'],r['joint'],'hold_error',round(r['hold_error_q_minus_target_rad'],6),'range',round(r['hold_position_range_rad'],6),'chirp',round(r['chirp_position_range_rad'],6),'J_diagnostic',[round(v['apparent_acceleration_coefficient'],4) for v in r['inertia_regression_diagnostics']])
print('SAVED',a.output)
