import concurrent.futures
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from benchmarks.common.results import seal, verified
from benchmarks.common.scheduler import run, exclusive
from benchmarks.common.state import Queue, lines, read, publish
from benchmarks.common.worker import classify


def config(count):
    return dict(backend="mock", jobs=[dict(id="task%d"%i,policy="AD"[i%2],episode=str(i//2))
                                      for i in range(count)])


def consume(path, slot):
    q = Queue(path)
    try:
        ids = []
        while True:
            job = q.claim(slot, 3, 102)
            if not job:
                break
            q.beat(job)
            ids.append(job["id"])
            q.finish(job,dict(sr=0,reason="no_site"))
        return ids
    finally:
        q.close()


class Scheduling(unittest.TestCase):
    def test_dynamic_order_and_cli(self):
        from run import parser, make_plan
        from benchmarks.uav_on.live import ordered
        a = parser().parse_args(("--platform airsim --scene CabinLake --mode panoramic90 "
                                 "--policies A D --tasks 51 --schedule dynamic --pilot --workers 2").split())
        spec = make_plan(a)
        self.assertEqual(spec["total"],102)
        self.assertEqual(spec["ports"],[41451,41452])
        tasks = [dict(episode_id=str(i)) for i in range(51)]
        ids = ordered(tasks,a.policies,a.scene)
        self.assertEqual(len(set(j["id"] for j in ids)),102)
        self.assertEqual([j["episode"] for j in ids[:6]],["45","45","29","29","25","25"])
        self.assertEqual([j["policy"] for j in ids[:6]],list("ADDAAD"))

    def test_transport_and_live_binding_offline(self):
        from unittest.mock import patch
        from benchmarks.uav_on.live import trial
        from test_adapter import Answers, Fake, TASK
        from types import SimpleNamespace
        import os
        import gzip
        cfg = dict(model="offline",data="offline",scene="CabinLake",port=41451,call_limit=32,
                   mode="panoramic90",max_actions=150)
        job = dict(episode="12",policy="D",slot=2)
        with patch.dict(os.environ,{"VLM_API_KEY":"offline-test-value","UAV_ON_KEY_FILE":""}), \
                patch("benchmarks.uav_on.live.read_tasks",return_value=[TASK]), \
                patch("benchmarks.uav_on.live.Instrumented",return_value=Fake()), \
                patch("requests.post",new=Answers()):
            row = trial(cfg,job,self.path)
        self.assertEqual(row["port"],41452)
        self.assertGreaterEqual(row["observations"],2)
        self.assertTrue((self.path/"official").exists())
        self.assertEqual(row["vlm_calls"],len(list(lines(self.path/"billing.jsonl"))))
        for req in self.path.glob("calls/*.gz"):
            with gzip.open(req) as f:
                payload = f.read()
                self.assertNotIn(b"offline-test-value",payload)
                self.assertNotIn(b"hidden-id",payload)
                self.assertIn(b"rear at scan start",payload)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)

    def test_atomic_claims(self):
        q = Queue(self.path)
        q.init(config(102))
        self.addCleanup(q.close)
        with concurrent.futures.ProcessPoolExecutor(3) as pool:
            runs = list(pool.map(consume,[self.path]*3,[1,2,3]))
        self.assertEqual(len(set(sum(runs,[]))),102)
        self.assertEqual(len(q.attempts()),102)
        self.assertTrue(all(j["state"]=="COMPLETED" and j["success"]==0 for j in q.jobs()))

    @patch("benchmarks.common.state.time.sleep")
    def test_windows_snapshot_lock(self, sleep):
        temp = Mock()
        locked = PermissionError("reader still active")
        locked.winerror = 5
        temp.replace.side_effect = [locked, locked, None]
        publish(temp, self.path / "trials.csv")
        self.assertEqual(temp.replace.call_count, 3)
        self.assertEqual(sleep.call_count, 2)
        temp.reset_mock()
        temp.replace.side_effect = locked
        with self.assertRaises(PermissionError):
            publish(temp, self.path / "progress.json")
        self.assertEqual(temp.replace.call_count, 7)
        temp.reset_mock()
        temp.replace.side_effect = PermissionError("different error")
        with self.assertRaises(PermissionError):
            publish(temp, self.path / "trials.csv")
        self.assertEqual(temp.replace.call_count, 1)

    def test_mock_102(self):
        cfg = config(102)
        run(cfg,self.path,2,limit=6,poll_interval=.025)
        report = run(cfg,self.path,3,resume=True,poll_interval=.025)
        self.assertEqual((report["completed"],report["success"]),(102,51))
        self.assertEqual(len(list(self.path.glob("raw/*/try*"))),102)
        self.assertTrue((self.path/"trials-100.csv").exists())
        events = list(lines(self.path/"events.jsonl"))
        self.assertEqual(len([e for e in events if e["event"]=="start"]),102)
        for arm in ("A","D"):
            self.assertEqual(report["policies"][arm]["n"],51)
        before = (self.path/"attempts.csv").read_bytes()
        run(cfg,self.path,resume=True)
        self.assertEqual(before,(self.path/"attempts.csv").read_bytes())
        with self.assertRaises(ValueError):
            run(dict(cfg,revision="changed"),self.path,resume=True)
        (self.path/"raw/task1/try-01/result.json").write_text("{}")
        with self.assertRaisesRegex(ValueError,"damaged"):
            run(cfg,self.path,resume=True)

    def test_crash_stall_infra_capacity(self):
        cfg = dict(config(9),simulate=dict(task0="crash",task1="hang",task2="infra"))
        report = run(cfg,self.path,timeout=3,poll_interval=.05)
        self.assertEqual(report["completed"],9)
        self.assertLess(report["capacity"],3)
        self.assertEqual(report["retries"],3)
        self.assertIn("worker timeout",[e.get("error") for e in lines(self.path/"events.jsonl")])

    def test_recover_sealed_and_interrupted(self):
        cfg = config(2)
        q = Queue(self.path)
        q.init(cfg)
        job = q.claim(1,2,2)
        folder = self.path/job["folder"]
        folder.mkdir(parents=True)
        seal(folder,job,dict(sr=0,reason="step_limit"))
        q.claim(2,2,2)
        q.close()
        r = run(cfg,self.path,resume=True)
        self.assertEqual(r["completed"],2)
        self.assertEqual(r["retries"],1)
        self.assertFalse((self.path/"raw/task0/try-02").exists())

    def test_failure_types_and_stale_claim(self):
        q = Queue(self.path)
        self.addCleanup(q.close)
        q.init(config(2))
        self.assertTrue(classify(RuntimeError("takeoff failed"))["retryable"])
        self.assertTrue(classify(RuntimeError("stale official4 frame"))["retryable"])
        self.assertFalse(classify(ValueError("invalid algorithm"))["retryable"])
        a = q.claim(1,2,2)
        for i in range(3):
            j = a if not i else q.claim(1,2,2)
            q.finish(j,error="takeoff")
        self.assertEqual(q.jobs()[0]["state"],"INFRA_ERROR")
        with self.assertRaisesRegex(RuntimeError,"stale"):
            q.finish(a,dict(sr=1,reason="stop"))
        q.finish(q.claim(2,2,2),error="unknown error",retryable=False)
        self.assertEqual(q.jobs()[1]["state"],"BLOCKED")
        self.assertIsNone(q.claim(1,2,2))
