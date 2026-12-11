import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from handover_protocol import Handover, Phase, NAMES

def seed():
    return [dict(name=n, position=-1.2 if i in (3,10) else .0,
                 velocity=0., effort=0., stiffness=50. if i in (3,10) else 20.,
                 damping=1.) for i,n in enumerate(NAMES)]

class ProtocolTests(unittest.TestCase):
    def ready(self):
        h=Handover(); h.observe_mc(seed(),now=1.,age_s=.01,mc_publishers=1)
        return h
    def owned(self):
        h=self.ready(); h.acquire(now=1.01,mc_publishers=0,
            external_stop_confirmed=True,independent_stop_ready=True)
        return h
    def test_exact_seed_and_copy(self):
        h=self.ready(); original=seed()
        first=h.acquire(now=1.01,mc_publishers=0,external_stop_confirmed=True,independent_stop_ready=True)
        self.assertEqual(first, original)
        first[3]["stiffness"]=999
        self.assertEqual(h.seed[3]["stiffness"],50.)
    def test_refuse_conflict_or_missing_stop(self):
        for pub,stop,independent in [(1,True,True),(0,False,True),(0,True,False)]:
            with self.assertRaises(RuntimeError):
                self.ready().acquire(now=1.01,mc_publishers=pub,external_stop_confirmed=stop,independent_stop_ready=independent)
    def test_stale_seed(self):
        with self.assertRaises(RuntimeError):
            self.ready().acquire(now=1.2,mc_publishers=0,external_stop_confirmed=True,independent_stop_ready=True)
    def test_duplicate_timeout_latched(self):
        h=self.owned(); h.feedback(now=1.02,sequence=10)
        h.feedback(now=1.13,sequence=10)
        self.assertEqual(h.check(now=1.13,mc_publishers=0),Phase.FAULT)
        h.feedback(now=1.14,sequence=11)
        self.assertEqual(h.phase,Phase.FAULT)
    def test_sequence_wrap_and_regression(self):
        h=self.owned(); h.feedback(now=1.02,sequence=0xffffffff)
        h.feedback(now=1.03,sequence=0)
        self.assertEqual(h.phase,Phase.OWNED)
        h.feedback(now=1.04,sequence=0xffffffff)
        self.assertEqual(h.phase,Phase.FAULT)
    def test_conflict_latches(self):
        h=self.owned(); self.assertEqual(h.check(now=1.02,mc_publishers=1),Phase.FAULT)
    def test_release_requires_evidence(self):
        h=self.owned();h.request_release()
        for stopped,pub,fresh in [(False,1,True),(True,0,True),(True,1,False)]:
            with self.assertRaises(RuntimeError):
                h.confirm_release(custom_publisher_stopped=stopped,mc_publishers=pub,fresh_mc_command_seen=fresh)
            self.assertEqual(h.phase,Phase.RELEASE_PENDING)
        h.confirm_release(custom_publisher_stopped=True,mc_publishers=1,fresh_mc_command_seen=True)
        self.assertEqual(h.phase,Phase.RELEASED)
    def test_invalid_snapshot(self):
        for field,value in [("position",float("nan")),("damping",-1.)]:
            x=seed();x[3][field]=value
            with self.assertRaises(ValueError):
                Handover().observe_mc(x,now=1.,age_s=.01,mc_publishers=1)

if __name__=="__main__": unittest.main()
