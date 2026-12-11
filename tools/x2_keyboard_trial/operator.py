#!/usr/bin/env python3
"""Helper keyboard over SSH with 10Hz heartbeat. No ROS/joy dependencies locally."""
import argparse,os,select,shlex,subprocess,sys,tempfile,termios,threading,time,tty,io,tarfile,json
from pathlib import Path
from identification import parse_ident_command
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--host',default='run@10.0.1.41');p.add_argument('--container',default='aimdk-dev')
p.add_argument('--remote-base',default='/home/agi/x2_keyboard_trial_20261210')
p.add_argument('--recover',help='existing remote session directory')
a=p.parse_args()
if not sys.stdin.isatty():raise SystemExit('Run from an interactive Helper terminal')
control=tempfile.TemporaryDirectory(prefix='x2-keyboard-');sock=str(Path(control.name)/'ssh')
# Authenticate before taking the terminal into raw key mode; passwords never enter the key stream.
print('Requires fully weight-bearing hoist. sweep upper=official PD sequential plan; takeover=hold; run/batch=test.',flush=True)
master=['ssh','-M','-S',sock,'-fN','-o','ConnectTimeout=10','-o','StrictHostKeyChecking=yes',a.host]
subprocess.run(master,check=True)
# Sync only this custom runtime, before any controller starts. Recovery never overwrites files.
INSTALLER = r"""
import sys,io,tarfile,json,os,hashlib
from pathlib import Path
base=Path(sys.argv[1])
if base.parent!=Path('/home/agi') or not base.name.startswith('x2_keyboard_trial_') or base.is_symlink():
    raise SystemExit('Refusing destination outside the dedicated custom keyboard directory')
for f in (base/'data').glob('*/status.json') if (base/'data').exists() else []:
    try:
        status=json.loads(f.read_text());pid=int(status.get('pid',0))
        cmd=Path('/proc')/str(pid)/'cmdline'
        text=cmd.read_bytes().decode(errors='replace') if pid>1 else ''
        if 'keyboard_trial.py' in text and '--worker' in text and str(f.parent) in text:
            raise SystemExit('A guardian is still running. Use --recover '+str(f.parent)+' before starting a new session.')
    except (OSError,ValueError):pass
expected={'keyboard_trial.py','aimdk_session.py','config.json','LICENSE.upstream','identification.py'}
contents={}
with tarfile.open(fileobj=io.BytesIO(sys.stdin.buffer.read()),mode='r:gz') as archive:
    for member in archive.getmembers():
        if member.name not in expected or not member.isfile() or member.name in contents:
            raise SystemExit('Unexpected archive member')
        contents[member.name]=archive.extractfile(member).read()
if set(contents)!=expected:raise SystemExit('Incomplete runtime archive')
for name,data in contents.items():
    if name.endswith('.py'):compile(data.decode(),name,'exec')
    if (base/name).is_symlink():raise SystemExit('Refusing runtime symlink')
json.loads(contents['config.json'])
base.mkdir(parents=True,exist_ok=True)
for name,data in contents.items():
    staged=base/(name+'.new')
    if staged.is_symlink():raise SystemExit('Refusing staged symlink')
    staged.write_bytes(data);staged.replace(base/name)
print('RUNTIME_SYNC_OK',hashlib.sha256(contents['keyboard_trial.py']).hexdigest(),flush=True)
"""
subprocess.run(['ssh','-S',sock,'-o','BatchMode=yes','-T',a.host,shlex.join(['podman','start',a.container])],check=True)
if not a.recover:
    archive=io.BytesIO()
    with tarfile.open(fileobj=archive,mode='w:gz') as t:
        for name in ('keyboard_trial.py','aimdk_session.py','config.json','LICENSE.upstream','identification.py'):
            t.add(Path(__file__).parent/name,arcname=name)
    install=shlex.join(['podman','exec','-i',a.container,'python3','-c',INSTALLER,a.remote_base])
    try:
        subprocess.run(['ssh','-S',sock,'-o','BatchMode=yes','-T',a.host,install],input=archive.getvalue(),check=True)
    except BaseException:
        subprocess.run(['ssh','-S',sock,'-O','exit',a.host],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        control.cleanup();raise
session=a.recover or a.remote_base+'/data/session_'+time.strftime('%Y%m%d_%H%M%S')
args=['python3','-B',a.remote_base+'/keyboard_trial.py','--pipe']
if a.recover:args+=['--recover',a.recover]
else:args+=['--robot','--execute','--supported','--output',session]
inner='source /opt/ros/humble/setup.bash && source /home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64/share/aimdk_msgs/local_setup.bash && test -r /tmp/x2_sysid_udp_only_20261209.xml && export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/x2_sysid_udp_only_20261209.xml && exec '+shlex.join(args)
remote=shlex.join(['podman','exec','-i',a.container,'bash','-c',inner])
proc=None;saved=None;done=threading.Event();lock=threading.Lock()
def send(data):
    with lock:
        if proc is None or proc.poll() is not None:return False
        try:proc.stdin.write(data);proc.stdin.flush();return True
        except (BrokenPipeError,OSError):return False
def heartbeat():
    while not done.is_set():
        if not send(b'h'):return
        done.wait(.1)
try:
    proc=subprocess.Popen(['ssh','-S',sock,'-o','BatchMode=yes','-T',a.host,remote],stdin=subprocess.PIPE,start_new_session=True)
    print('REMOTE SESSION:',session,flush=True)
    config=json.loads((Path(__file__).parent/'config.json').read_text());joints=[n for names in config['groups'].values() for n in names]
    print('Commands: list | joint N | pd KP KD | offset RAD | mode pd/identify | sweep upper_chirp/legs_chirp/legs_shoulders_chirp | gains walk/terrain/official/manual | frequencies F ... | resume NAME | select N ... | profile static/dynamic/chirp | set PARAM VALUE | plan | batch N/all | save/load NAME | show | takeover | run | d/r/q',flush=True)
    print('Indices are 1-based. run/batch explicitly start tests; takeover only holds. Ctrl+C requests damping.',flush=True)
    thread=threading.Thread(target=heartbeat,daemon=True);thread.start()
    while proc.poll() is None:
        try:
            if not select.select([sys.stdin],[],[],.1)[0]:continue
            line=sys.stdin.readline()
            if not line:send(b'dq');break
            parts=line.strip().split()
            if not parts:continue
            cmd=parts[0].lower();packet=None
            if cmd=='help':
                print('mode pd/identify; select 4 11; profile static/dynamic/chirp; set amplitude/ramp_time/hold_time/frequency/cycles/settle_time/velocity_limit/acceleration_limit/repeats/kp/kd VALUE; set direction positive/negative/both; plan; batch N/all; save/load NAME; show; takeover; run; d/r/q',flush=True)
            elif cmd=='list':
                for index,name in enumerate(joints,1):print(f'{index:2d} {name}',flush=True)
            elif cmd=='joint' and len(parts)==2:
                index=int(parts[1])
                if not 1<=index<=len(joints):raise ValueError('joint index must be 1..31')
                packet=dict(command='configure',settings=dict(joint=index))
            elif cmd=='pd' and len(parts)==3:packet=dict(command='configure',settings=dict(test_kp=float(parts[1]),test_kd=float(parts[2])))
            elif cmd=='offset' and len(parts)==2:packet=dict(command='configure',settings=dict(offset_rad=float(parts[1])))
            elif cmd in ('mode','select','profile','set','batch','save','load','sweep','gains','frequencies','resume'):packet=parse_ident_command(parts)
            elif cmd in ('show','takeover','run','plan') and len(parts)==1:packet=dict(command=cmd)
            elif cmd in ('d','r','q') and len(parts)==1:send(cmd.encode())
            else:print('Unknown command. Use list/joint N/pd KP KD/offset RAD/show/takeover/run/d/r/q.',flush=True)
            if packet:send(('@'+json.dumps(packet)+'\n').encode())
        except (ValueError,OverflowError) as exc:print('Invalid input:',exc,flush=True)
        except KeyboardInterrupt:
            send(b'd');print('DAMP requested. Type r then Enter to restore MC.',flush=True)
    proc.wait()
finally:
    if saved is not None:termios.tcsetattr(sys.stdin.fileno(),termios.TCSADRAIN,saved)
    done.set()
    if proc is not None and proc.poll() is None:
        send(b'd');time.sleep(.7);proc.terminate()
    subprocess.run(['ssh','-S',sock,'-O','exit',a.host],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    control.cleanup()
    print('Session:',session,flush=True)

raise SystemExit(proc.returncode if proc is not None else 1)
