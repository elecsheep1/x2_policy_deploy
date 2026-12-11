#!/usr/bin/env python3
"""Retain raw per-trial records for the three sessions covering all31 joints."""
import argparse,hashlib,json,tarfile
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--export',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
m=json.loads((a.export/'manifest.json').read_text());source=a.export/'expanded';prefix='home/agi/x2_keyboard_trial_20261210/data/';sessions=['session_20261211_113112','session_20261211_121522','session_20261211_121959'];entries=[];skipped=[]
for e in m['entries']:
 if e['type']!='file' or not e['path'].startswith(prefix):continue
 rel=e['path'][len(prefix):];parts=Path(rel).parts
 if parts[0] not in sessions:continue
 if len(parts)==2 and parts[1]=='full_body.csv':skipped.append(dict(path=rel,reason='Session-wide repeated full-body stream remains in full local backup; per-trial raw full_body.csv retained.'));continue
 entries.append(dict(e,archive_path=rel))
archive=a.output/'key_chirp_trials.tar.gz'
with tarfile.open(archive,'w:gz',compresslevel=9) as tf:
 for e in sorted(entries,key=lambda e:e['archive_path']):tf.add(source/e['path'],arcname=e['archive_path'],recursive=False)
expected={e['archive_path']:e for e in entries};verified=0
with tarfile.open(archive,'r:gz') as tf:
 for member in tf:
  e=expected[member.name];h=hashlib.sha256();f=tf.extractfile(member)
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
  assert h.hexdigest()==e['sha256'] and member.size==e['size'],member.name;verified+=1
h=hashlib.sha256(archive.read_bytes()).hexdigest();parts=[]
if archive.stat().st_size>49_000_000:
 with archive.open('rb') as f:
  i=0
  while True:
   b=f.read(49_000_000)
   if not b:break
   q=a.output/(archive.name+f'.part{i:03d}');q.write_bytes(b);parts.append(dict(path=q.name,size=len(b),sha256=hashlib.sha256(b).hexdigest()));i+=1
manifest=dict(schema_version=1,sessions=sessions,all31_covered=True,archive=archive.name,archive_size=archive.stat().st_size,archive_sha256=h,source_archive_sha256=m['archive_sha256'],raw_file_bytes=sum(e['size'] for e in entries),verified_files=verified,entries=entries,parts=parts,excluded_redundant_streams=skipped)
(a.output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
(a.output/'README.md').write_text('# Recent key real-robot records\n\nThree sessions cover all31 joints: upper17, left shoulder roll1, right shoulder roll and legs13. Contains original per-trial trace.csv/full_body.csv/settings.json/analysis.json and session metadata, timing, trace, recovery and batch evidence. SHA-256 verified against frozen container export.\n\nSession-wide duplicated full_body.csv streams and all earlier experiments remain in the complete local backup; only recent key records are published. Runtime token files are excluded. These are supported-pose closed-loop records, not identified physical inertias.\n\nVerify archive SHA-256 in manifest.json, then extract into a new empty directory. If numbered parts exist, concatenate them in numeric order first. See results/fullbody_chirp_20261211/all31_errors.csv for the cross-session coverage index.\n')
print(json.dumps({k:manifest[k] for k in ['archive_size','archive_sha256','raw_file_bytes','verified_files']}))
