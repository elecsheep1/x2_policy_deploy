#!/usr/bin/env python3
"""Archive explicit evidence paths, hash contents and split into GitHub-sized parts."""
import argparse,hashlib,json,os,subprocess,tarfile
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--untracked-evidence',action='store_true');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
if (a.output/'manifest.json').exists():raise SystemExit('Refusing to overwrite verified archive')
if not a.untracked_evidence:raise SystemExit('Select --untracked-evidence explicitly')
raw=subprocess.check_output(['git','ls-files','--others','--exclude-standard','-z']).decode().split('\0')
paths=[Path(v) for v in raw if v and (v.startswith(('results/','reference/','passive_20261208_155453/','preview_timing_20261208_213511/')))]
paths=[f for v in paths for f in (list(v.rglob('*')) if v.is_dir() and not v.is_symlink() else [v]) if f.is_file() or f.is_symlink()]
paths=[v for v in paths if '.git' not in v.parts and v.name!='token' and '__pycache__' not in v.parts]
archive=a.output/'local_evidence.tar.gz';entries=[]
with tarfile.open(archive,'w:gz',compresslevel=3,dereference=False) as tf:
 for f in sorted(paths):
  if f.is_symlink():entries.append(dict(path=str(f),type='symlink',target=os.readlink(f)))
  else:entries.append(dict(path=str(f),type='file',size=f.stat().st_size,sha256=hashlib.file_digest(f.open('rb'),'sha256').hexdigest() if hasattr(hashlib,'file_digest') else hashlib.sha256(f.read_bytes()).hexdigest()))
  tf.add(f,arcname=str(f),recursive=False)
# Independently decompress and verify every archived file against its source digest.
expected={x['path']:x for x in entries};verified=0
with tarfile.open(archive,'r:gz') as tf:
 for m in tf:
  e=expected[m.name]
  if m.isfile():
   h=hashlib.sha256();f=tf.extractfile(m)
   for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
   if h.hexdigest()!=e['sha256']:raise SystemExit('Archive mismatch: '+m.name)
   verified+=1
parts=[];h=hashlib.sha256()
with archive.open('rb') as source:
 i=0
 while True:
  data=source.read(49_000_000)
  if not data:break
  f=a.output/(archive.name+f'.part{i:03d}');f.write_bytes(data);h.update(data);parts.append(dict(path=f.name,size=len(data),sha256=hashlib.sha256(data).hexdigest()));i+=1
manifest=dict(schema_version=1,archive=archive.name,size=archive.stat().st_size,sha256=h.hexdigest(),parts=parts,entries=entries,verified_files=verified,excluded='Nested .git metadata, Python caches and ephemeral IPC token files. These are not sensor data.')
(a.output/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+'\n')
(a.output/'README.md').write_text('# Local evidence archive\n\nConcatenate numbered parts in order to reconstruct local_evidence.tar.gz; verify SHA-256 in manifest.json before extraction into a new empty directory. All archived regular files were independently verified against their source hashes. Original expanded files remain local; only parts and manifests are committed.\n')
print(json.dumps(dict(files=len(entries),verified_files=verified,size=manifest['size'],parts=len(parts))))
