#!/usr/bin/env python3
"""Run recorder + probe. Ctrl+C ends logging; it is NOT a robot emergency stop."""
import argparse,subprocess,time,signal
from pathlib import Path
import yaml
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--execute',action='store_true');a=p.parse_args()
if a.output.exists():p.error('output already exists')
a.output.mkdir(parents=True);cfg=yaml.safe_load(a.config.read_text());params=cfg['x2_sysid_joint_probe']['ros__parameters'];params['execute']=a.execute;params['output']=str((a.output/'probe').resolve())
if a.execute and not (params.get('gains_and_limits_reviewed') and params.get('supported_and_reviewed')):p.error('review gains/limits and physical support/handover; set both flags in reviewed config')
path=a.output/'effective.yaml';path.write_text(yaml.safe_dump(cfg,sort_keys=False))
# Active runner remains in HOLD after excitation. Record up to one hour until user finishes.
rec=subprocess.Popen(['ros2','run','x2_sysid','record_states','--ros-args','-p',f'output:={(a.output/"states").resolve()}','-p','duration_s:=3600.0'],start_new_session=True)
probe=None;code=1
try:
 time.sleep(2.)
 if rec.poll() is not None:raise RuntimeError('recorder exited before probe')
 probe=subprocess.Popen(['ros2','run','x2_sysid','joint_probe','--ros-args','--params-file',str(path.resolve())],start_new_session=True)
 while probe.poll() is None:
  if rec.poll() is not None:raise RuntimeError('recorder exited: stop excitation with controlled handover')
  time.sleep(.1)
 code=probe.returncode
except KeyboardInterrupt:code=0
finally:
 for proc in (probe,rec):
  if proc is not None and proc.poll() is None:
   # Send to the full local ros2-run process group, not an unrelated publisher.
   import os
   os.killpg(proc.pid,signal.SIGINT)
   try:proc.wait(timeout=15)
   except subprocess.TimeoutExpired:
    print('Process did not stop. Last hardware command may persist; perform controlled handover.')
 print('Saved:',a.output.resolve());print('Stopping a process does NOT clear the hardware last command.')
raise SystemExit(code)
