#!/usr/bin/env python3
"""Targeted localhost tests: slow disk isolation, ordered files, queue failure."""
import csv,json,tempfile,threading,time,types,unittest
from pathlib import Path
from builtin_interfaces.msg import Time
from keyboard_trial import AsyncRecorder,Guardian,GROUPS,JOINTS,LIMITS,TARGET

class RecorderTests(unittest.TestCase):
    def test_slow_writer_does_not_block_actual_send_loop(self):
        with tempfile.TemporaryDirectory(prefix='x2_async_test_') as tmp:
            d=Path(tmp);ipc=d/'ipc';ipc.mkdir();(d/'session.json').write_text(json.dumps(dict(socket_path=str(ipc/'control.sock'))))
            first=[True]
            def slow(kind,path,data):
                if first[0]:first[0]=False;time.sleep(.25)
            g=Guardian.__new__(Guardian);g.dir=d;g.recorder=AsyncRecorder(write_hook=slow)
            g.stage_timings={};g.last_loop_start=None;g.last_timing_log=0.;g.stop=False
            g.ident=types.SimpleNamespace(observe=lambda now:None,abort=lambda reason:None,active_wave=None,batch_active=False)
            g.last_commands={};g.publish_times={};g.record_full_body=lambda now:None
            g.target=TARGET;g.settings=dict(test_kp=40.,test_kd=2.,offset_rad=.02);g.phase='HOLD';g.reason='';g.completed=False
            g.seed={n:dict(position=sum(LIMITS[n])/2,stiffness=30.,damping=1.) for n in JOINTS}
            g.initial={n:v['position'] for n,v in g.seed.items()};g.data={n:(q,0.,0.) for n,q in g.initial.items()}
            g.last_targets={};g.last_gains={};g.started=time.monotonic();g.last_tick=g.started;g.last_publish=None;g.max_gap=0.;g.count=0;g.ramp_duration=3.;g.last_trace=0.;g.test_at=None;g.trial_path=None;g.damped_at=None
            stamps=[]
            class Pub:
                def publish(self,m):
                    if m.joints[0].name==JOINTS[0]:stamps.append(time.monotonic())
            g.pubs={k:Pub() for k in GROUPS};g.graph=lambda:{k:['test_guard'] for k in GROUPS}
            g.states={k:types.SimpleNamespace(age=.001) for k in GROUPS};g.fresh=lambda:True
            g.node=types.SimpleNamespace(get_name=lambda:'test_guard',get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(to_msg=lambda:Time())),destroy_node=lambda:None)
            g.sock=types.SimpleNamespace(close=lambda:None);g.poll=lambda:None
            def receive():
                g.last_tick=time.monotonic()
                if g.count>=40:g.stop=True
            g.receive=receive
            def status():g.recorder.submit('json',d/'status.json',dict(phase=g.phase,count=g.count))
            g.status=status
            g.recorder.submit('csv',d/'trace.csv',['monotonic_s','phase','q','dq','effort','target','kp','kd','max_state_age_s'])
            g.recorder.submit('csv',d/'timing.csv',['monotonic_s','loop_gap_ms','poll_ms','receive_ms','send_ms','status_ms','work_ms','writer_queue','writer_max_ms'])
            g.run()
            gaps=[b-a for a,b in zip(stamps,stamps[1:])]
            self.assertGreaterEqual(len(stamps),40);self.assertLess(max(gaps),.1)
            self.assertEqual(g.phase,'HOLD');self.assertIsNone(g.recorder.error)
            self.assertGreaterEqual(g.recorder.metrics['max_write_ms'],240)
            self.assertGreater(len(list(csv.DictReader((d/'trace.csv').read_text().splitlines()))),10)
            self.assertGreater(len(list(csv.DictReader((d/'timing.csv').read_text().splitlines()))),0)
            self.assertEqual(json.loads((d/'status.json').read_text())['count'],g.count)
            print(f'Injected disk delay=250ms; actual HAL-send loop max gap={max(gaps)*1000:.2f}ms; files drained')
    def test_status_exposed_after_csv_flush(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);r=AsyncRecorder();r.submit('csv',d/'trial/trace.csv',['q']);r.submit('csv',d/'trial/trace.csv',[1.25]);r.submit('json',d/'status.json',dict(phase='COMPLETE'));r.close()
            self.assertEqual(list(csv.DictReader((d/'trial/trace.csv').read_text().splitlines()))[0]['q'],'1.25')
            self.assertEqual(json.loads((d/'status.json').read_text())['phase'],'COMPLETE')
    def test_queue_full_is_explicit_failure(self):
        entered=threading.Event();release=threading.Event()
        def blocked(*args):entered.set();release.wait(2)
        with tempfile.TemporaryDirectory() as tmp:
            r=AsyncRecorder(capacity=1,write_hook=blocked);p=Path(tmp)/'x.json';r.submit('json',p,{})
            self.assertTrue(entered.wait(1));r.submit('json',p,{})
            with self.assertRaises(OSError):r.submit('json',p,{})
            release.set();r.close();self.assertEqual(r.error,'recorder queue full')

if __name__=='__main__':unittest.main()
