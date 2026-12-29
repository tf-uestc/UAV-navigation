"""Rejection of a preflight registration must never turn into a new scored attempt by itself."""
import json
import math
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from benchmarks.common.state import Queue, append, save
from tools.experiments.ego_phase4 import cohort, heading, settle


class HeadingCheck(unittest.TestCase):
    def setUp(self):
        d = TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = root = Path(d.name).resolve()
        self.cfg = dict(phases=[72],revision="fixed",jobs=cohort.jobs())
        q = Queue(root)
        q.init(self.cfg)
        self.key = self.cfg["jobs"][0]["id"]
        for n in range(3):
            job = q.claim(0,1,72)
            folder = root/job["folder"]
            folder.mkdir(parents=True)
            if n:
                append(folder/"events.jsonl",event="heading_gate",measured_enu=math.radians(4.5),
                       prescribed_enu=0.,alignment="sitl_enu",residual_deg=-4.5)
            q.finish(job,error=heading.REJECT if n else "telemetry disconnected or stale")
        q.close()
        self.folder = folder
        save(root/"scores.json", [])
        db = sqlite3.connect(str(root/"wallet.db"))
        db.execute("create table spend(id integer,job text)")
        db.close()

    def attempt(self):
        with patch.object(heading,"revision",return_value="fixed"),patch.object(cohort,"check_carry"), \
                patch.object(heading.full,"Wallet") as wallet:
            wallet.return_value.status.return_value = dict(unknown=0,pending=0,remaining_units=10**8)
            heading.recover(self.root,self.key)

    def test_requeue_once_preserves_attempts_and_scores(self):
        self.assertEqual(heading.inspect(self.root,self.key),(-4.5,3))
        self.attempt()
        q = Queue(self.root)
        try:
            self.assertEqual([a["state"] for a in q.attempts()], ["INFRA_ERROR"]*3)
            self.assertEqual(q.jobs()[0]["state"],"RETRYING")
            self.assertIsNone(q.jobs()[0]["success"])
            self.assertEqual(q.jobs()[1]["state"],"PENDING")
        finally:
            q.close()
        with self.assertRaises(ValueError):
            self.attempt()

    def test_forbid_any_recorded_flight_or_inconsistent_angle(self):
        for filename in ("result.json","trajectory.jsonl","cloud-1.json","verify-1.json"):
            path = self.folder/filename
            path.write_text("{}")
            with self.assertRaises(ValueError):
                self.attempt()
            path.unlink()
        f = self.folder/"events.jsonl"
        record = json.loads(f.read_text())
        for observed, recorded in ((2,-2),(4,-3.1)):
            f.write_text(json.dumps(dict(record, measured_enu=math.radians(observed),residual_deg=recorded))+"\n")
            with self.assertRaises(ValueError):
                self.attempt()
        f.write_text(json.dumps(record)+"\n")
        append(f,event="spawn_check")
        with self.assertRaises(ValueError):
            self.attempt()

    def test_forbid_spend_or_score_even_if_folder_is_clean(self):
        save(self.root/"scores.json",[dict(id=self.key)])
        with self.assertRaises(ValueError):
            self.attempt()
        save(self.root/"scores.json",[])
        db = sqlite3.connect(str(self.root/"wallet.db"))
        db.execute("insert into spend values (?,?)",(cohort.PRIOR["calls"]+1,self.key))
        db.commit()
        db.close()
        with self.assertRaises(ValueError):
            self.attempt()

    def test_other_active_job_prevents_recovery(self):
        q = Queue(self.root)
        q.claim(1,2,72)
        q.close()
        with self.assertRaises(ValueError):
            self.attempt()

    def test_select_longer_existing_unarmed_wait_only_for_last_reject(self):
        self.assertEqual(heading.REJECT,settle.MESSAGE)
        job = dict(id="F3-41",phase=4,episode="41",n=7)
        with self.assertRaises(ValueError):
            settle.request(self.root,job)
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            q = Queue(base)
            try:
                q.init(self.cfg)
                active = None
                for _ in range(72):
                    j = q.claim(0,1,72)
                    if j["id"]=="F3-41":
                        active = j
                    else:
                        q.finish(j,result=dict(sr=0,reason="no_site"))
                self.assertIsNotNone(active)
                with self.assertRaises(ValueError):
                    settle.request(base,job)
                q.db.execute("insert into attempts(id,n,state,reason) values(?,5,'INFRA_ERROR',?)",
                             (active["id"],heading.REJECT))
                q.db.execute("insert into attempts(id,n,state,reason) values(?,6,'INFRA_ERROR',?)",
                             (active["id"],heading.REJECT))
                self.assertEqual(settle.request(base,job),36)
                with self.assertRaises(ValueError):
                    settle.request(base,dict(job,id="L1-41"))
            finally:
                q.close()
