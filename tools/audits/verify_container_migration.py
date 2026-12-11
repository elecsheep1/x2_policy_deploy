#!/usr/bin/env python3
"""Verify a frozen custom-container export before cleanup; preserve source snapshots."""
import argparse,hashlib,json,tarfile,shutil
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('export',type=Path);a=p.parse_args();root=a.export;m=json.loads((root/'manifest.json').read_text());archive=root/m['archive']
def digest(path):
 h=hashlib.sha256()
 with path.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
assert archive.stat().st_size==m['archive_size'] and digest(archive)==m['archive_sha256']
expected={e['path']:e for e in m['entries']};seen=set();verified=0;code_count=0;diffs=[];snap=Path('snapshots/container_20261211');expanded=root/'expanded';expanded.mkdir(exist_ok=True)
source_prefixes=['home/agi/x2_keyboard_trial_20261210/','home/agi/x2_sysid_ws/src/','home/agi/x2_sysid_ws/mc_preview_20261209_01/','home/agi/x2_pd_lab_ws_20261210/src/','home/agi/x2_official_fullbody_ws_20261210/src/']
with tarfile.open(archive,'r:gz') as tf:
 for member in tf:
  assert member.name in expected and member.name not in seen;seen.add(member.name);e=expected[member.name];path=Path(member.name);assert not path.is_absolute() and '..' not in path.parts
  if member.isfile():
   assert e['type']=='file' and member.size==e['size'];h=hashlib.sha256();dest=expanded/path;dest.parent.mkdir(parents=True,exist_ok=True)
   with tf.extractfile(member) as f,dest.open('wb') as out:
    for b in iter(lambda:f.read(1024*1024),b''):h.update(b);out.write(b)
   assert h.hexdigest()==e['sha256'],member.name;verified+=1
   source=any(member.name.startswith(prefix) for prefix in source_prefixes) and '/data/' not in member.name and '/sweeps/' not in member.name and '/__pycache__/' not in member.name
   source=source or (member.name.startswith('tmp/') and path.suffix in ('.py','.cpp','.xml','.json') and not member.name.startswith('tmp/x2_handoff_export_'))
   if source:
    target=snap/path;target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(dest,target);code_count+=1
   if member.name.startswith('home/agi/x2_keyboard_trial_20261210/') and path.name in ['identification.py','keyboard_trial.py','config.json','aimdk_session.py']:
    local=Path('tools/x2_keyboard_trial')/path.name;diffs.append(dict(file=path.name,identical_to_local=local.exists() and digest(local)==e['sha256']))
  elif member.issym():assert e['type']=='symlink' and member.linkname==e['target']
  elif member.isdir():assert e['type']=='directory'
  else:raise AssertionError(member.name+' unsupported member')
assert seen==set(expected)
parts=[]
with archive.open('rb') as f:
 i=0
 while True:
  data=f.read(49_000_000)
  if not data:break
  q=root/(archive.name+f'.part{i:03d}');q.write_bytes(data);parts.append(dict(path=q.name,size=len(data),sha256=hashlib.sha256(data).hexdigest()));i+=1
proof=dict(archive_sha256=m['archive_sha256'],verified_files=verified,verified_entries=len(seen),source_snapshot_files=code_count,runtime_comparison=diffs,parts=parts,all_verified=True)
(root/'verification.json').write_text(json.dumps(proof,indent=2)+'\n');(snap/'provenance.json').write_text(json.dumps(dict(source_archive_sha256=m['archive_sha256'],code_files=code_count,runtime_comparison=diffs),indent=2)+'\n')
(root/'README.md').write_text('# Verified container migration\n\nRaw content: '+str(sum(e.get('size',0) for e in expected.values()))+' bytes. Join container_custom.tar.gz.part* in numeric order; verify archive SHA-256 against manifest.json, then extract into a new empty directory. Manifest includes original custom source, data, logs, build/install and configuration. verification.json records an independent hash check of every regular member.\n\nUnsegmented archive, expanded files and private_tokens.json are local-only; ephemeral IPC credentials are excluded from published parts. Build/install symlinks are preserved in the archive and deliberately not materialized in expanded/. Official SDK and system files were not included or changed.\n')
print(json.dumps(proof,indent=2))
