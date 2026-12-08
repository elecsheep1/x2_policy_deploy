#!/usr/bin/env python3
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
import onnxruntime as ort
p=argparse.ArgumentParser();p.add_argument('directory',type=Path);p.add_argument('--vectors',type=Path);a=p.parse_args();proto=json.loads((a.directory/'protocol.json').read_text());model=a.directory/'policy.onnx'
assert hashlib.sha256(model.read_bytes()).hexdigest()==proto['onnx_sha256']
options=ort.SessionOptions();options.intra_op_num_threads=1;session=ort.InferenceSession(str(model),sess_options=options,providers=['CPUExecutionProvider']);inputs=session.get_inputs();outputs=session.get_outputs();assert len(inputs)==len(outputs)==1;assert inputs[0].shape==[1,471] and outputs[0].shape==[1,29];assert inputs[0].name=='obs' and outputs[0].name=='actions'
v=np.load(a.vectors or a.directory/'parity_vectors.npz',allow_pickle=False);x=v['obs'];expected=v['actions'];assert x.ndim==2 and x.shape[1]==471 and expected.shape==(len(x),29);assert np.isfinite(x).all() and np.isfinite(expected).all()
t=[];actual=[]
for row in x:
 start=time.perf_counter_ns();actual.append(session.run(['actions'],{'obs':row[None].astype(np.float32)})[0][0]);t.append((time.perf_counter_ns()-start)/1e6)
actual=np.asarray(actual);np.testing.assert_allclose(actual,expected,atol=2e-5,rtol=2e-5)
error=np.abs(actual-expected);report=dict(passed=True,samples=len(x),max_absolute_error=float(error.max()),mean_absolute_error=float(error.mean()),atol=2e-5,rtol=2e-5,latency_ms_p50=float(np.percentile(t,50)),latency_ms_p99=float(np.percentile(t,99)),note='CPU synthetic numerical comparison only; not a robot control latency or deployment approval')
(a.directory/'parity_report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
