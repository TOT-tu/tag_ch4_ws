import io,json,sys,tempfile,unittest,shutil,time
from pathlib import Path
from unittest.mock import patch
root=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(root/'step2b/scripts'))
import batch
from session_end import EXHAUSTED,ExhaustionMonitor,ExplorerEvents
from failure_review import failure
base=root/'runs/step3_multiseed/batch3a'
source=base/'431105'
e=source/'episode'
r=batch.read(e/'request.json')
trace=(e/'explorer.log').read_text()
def mutate(p,**changes):
    p.write_text(json.dumps(dict(batch.read(p),**changes)))

class TestMonitor(unittest.TestCase):
    def test_stream(self):
        start=56328751903842
        seg=next(l for l in trace.splitlines() if 'RECOVERY_BUDGET_EXHAUSTED' in l)
        s=io.StringIO(seg)
        reader=ExplorerEvents(s,r['episode_id'],start)
        self.assertIsNone(reader.poll())
        s.write('\n');s.seek(len(seg))
        self.assertEqual(reader.poll()['event_ns'],56330924668312)
        self.assertIsNone(reader.poll())
    def test_ignore(self):
        for ep,start in [('other',0),(r['episode_id'],56928799342481)]:
            self.assertIsNone(ExplorerEvents(io.StringIO(trace),ep,start).poll())
        self.assertIsNone(ExplorerEvents(io.StringIO((base/'431004/episode/explorer.log').read_text()),'CH4_431004',0).poll())
    def test_wait(self):
        class Native:
            def spin(self):pass
            def run(self):
                self.spin()
                raise AssertionError('continued waiting')
        class Monitor(ExhaustionMonitor,Native):
            ep=r['episode_id']
            explorer_log=e/'explorer.log'
            events=[]
            def record_exhaustion(self,event):self.event=event
        with patch.object(time,'monotonic_ns',return_value=56328751903842):
            obj=Monitor()
            self.assertEqual(obj.run(),EXHAUSTED)
            self.assertEqual(obj.event['episode'],obj.ep)
            obj.spin()

class TestGate(unittest.TestCase):
    def test_original(self):
        receipt=failure(source,r)
        self.assertEqual((receipt['actions'],receipt['endpoint']),(0,'FAIL'))
        self.assertEqual(receipt,batch.read(base/'review/431105/receipt.json'))
    def test_resume(self):
        with patch.object(batch,'base',base),patch.object(batch,'free'),patch.object(batch,'execute',side_effect=AssertionError):
            self.assertEqual(batch.run_slot('3A',batch.plan('3A')[4]),source)
    def test_early_exit(self):
        with tempfile.TemporaryDirectory(dir=root/'.tmp') as t:
            folder=Path(t)/'case'
            shutil.copytree(source,folder,ignore=shutil.ignore_patterns('*.sock','scan.jsonl','filtered.jsonl','truth.jsonl','global.jsonl','map.jsonl','local.jsonl'))
            p=folder/'episode'
            event=failure(source,r)['terminal']
            events=[json.loads(x) for x in (p/'timeline.jsonl').read_text().splitlines()]
            end=next(v for v in events if v['kind']=='END')
            end.update(reason=EXHAUSTED,monotonic_ns=event['event_ns']+50000000)
            mutate(p/'result.json',reason=EXHAUSTED)
            def store():
                (p/'timeline.jsonl').write_text(''.join(json.dumps(v)+'\n' for v in events))
            store()
            with self.assertRaisesRegex(ValueError,'TERMINAL'):failure(folder,r)
            events.insert(events.index(end),dict(kind='EXPLORER_TERMINAL',monotonic_ns=end['monotonic_ns']-1,evidence=event))
            store()
            self.assertLess(failure(folder,r)['task_wall_s'],3)

    def test_negatives(self):
        with tempfile.TemporaryDirectory(dir=root/'.tmp') as t:
            folder=Path(t)/'case'
            shutil.copytree(source,folder,ignore=shutil.ignore_patterns('*.sock','scan.jsonl','filtered.jsonl','truth.jsonl','global.jsonl','map.jsonl','local.jsonl'))
            p=folder/'episode'
            nav=p/'nav_diagnostic'
            def bad(path,reason,edit):
                with self.subTest(reason=reason,path=path):
                    edit(path)
                    try:
                        with self.assertRaisesRegex(ValueError,reason):failure(folder,r)
                    finally:
                        src=source/path.relative_to(folder)
                        if src.exists():shutil.copy2(src,path)
                        else:path.unlink()
            bad(p/'timeline.jsonl','START_STOP',lambda f:f.write_text(f.read_text().replace('STOP_CONFIRMED','STOP_UNKNOWN')))
            bad(p/'timeline.jsonl','START_STOP',lambda f:f.write_text(f.read_text()+'{"kind":"START_ATTEMPT"}\n'))
            bad(p/'cleanup.json','CLEANUP',lambda f:mutate(f,failed=['observer']))
            bad(folder/'removed.json','REMOVE',lambda f:mutate(f,status='running'))
            bad(nav/'observer_status.json','OBSERVER',lambda f:mutate(f,truncated=True))
            bad(nav/'observer_shutdown.json','OBSERVER_CLOSE',lambda f:mutate(f,flush_complete=False))
            for name in ['navigate_feedback.jsonl','navigate_status.jsonl']:
                bad(nav/name,'NAV_EVIDENCE',lambda f:f.write_text('{}\n'))
            bad(p/'commands.jsonl','CONTROL_OUTPUT',lambda f:f.write_text('{}\n'))
            bad(p/'decision_1.json','DISPATCH_UNCERTAIN',lambda f:mutate(f,selected_sequence_source_indices=[0]))
            bad(p/'actions.json','ACTIONS',lambda f:f.write_text('[]'))
            bad(p/'explorer.log','EXHAUSTION',lambda f:f.write_text(''))
if __name__=='__main__':unittest.main()
