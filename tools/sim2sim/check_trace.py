#!/usr/bin/env python3
"""Compare ONNX closed-loop actions to the original PyTorch checkpoint on identical states."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
import torch
from tensordict import TensorDict
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'policy_contract'))
from export_policy import load_actor
p=argparse.ArgumentParser();p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--artifact',type=Path,required=True);p.add_argument('--trace',type=Path,required=True);a=p.parse_args();torch.set_num_threads(1)
proto=json.loads((a.artifact/'protocol.json').read_text());assert hashlib.sha256(a.checkpoint.read_bytes()).hexdigest()==proto['checkpoint_sha256'];actor,env,agent,state=load_actor(a.checkpoint);v=np.load(a.trace,allow_pickle=False);obs=torch.from_numpy(v['obs'].astype('float32'));assert len(obs)>0
with torch.no_grad():expected=actor(TensorDict({'policy':obs[:,:465],'goal':obs[:,465:]},batch_size=[len(obs)])).numpy()
actual=v['actions'];np.testing.assert_allclose(actual,expected,atol=2e-5,rtol=2e-5);report=dict(passed=True,samples=len(obs),max_action_error=float(np.abs(actual-expected).max()),mean_action_error=float(np.abs(actual-expected).mean()),trace_sha256=hashlib.sha256(a.trace.read_bytes()).hexdigest(),note='Same MuJoCo rollout observations; verifies runtime actions, not equivalence of different physics engines')
out=a.trace.with_name('trace_parity.json');out.write_text(json.dumps(report,indent=2)+'\n');np.savez_compressed(a.trace.with_name('torch_parity_vectors.npz'),obs=obs.numpy(),actions=expected);print(json.dumps(report,indent=2))
