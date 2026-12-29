import tempfile
import unittest
from pathlib import Path

from tools.experiments.ego_report import planner_trace as log, short_legs as legs


def status(n, name="ACCEPTED"):
    return dict(event="planner_status",goal=n,status=name)


def decision(n, reason=""):
    return dict(event="plan",goal=n,s=n*10.,ok=not reason,ms=8011 if reason else 18.,reason=reason)


def segment(d):
    return dict(event="local_goal",start=[0.,0.,0.],goal=[0.,d,0.],destination=[0.,d,0.],generation=1)


class RequestTrace(unittest.TestCase):
    def test_rejections_do_not_shift_the_sequence(self):
        ev=[status(1),status(1,"OK"),status(2,"FAILED"),status(3)]
        raw=log.TRIGGER+log.TRIGGER+log.NEAR*6
        self.assertEqual(log.extract(ev,raw),[[1,0],[3,6]])
        for bad in (raw+log.TRIGGER,raw+b"[TRIG]: unexpected",log.NEAR+raw,log.TRIGGER):
            with self.assertRaises(ValueError):
                log.extract(ev,bad)
        for ids in ([1,1],[3,1]):
            with self.assertRaises(ValueError):
                log.extract([status(n) for n in ids],raw)

    def test_map_retries_without_counting_messages_as_timeouts(self):
        row=dict(job_id="B1-03",episode=3,arm="B1",detail="planner_timeout")
        ev=[segment(1.2),status(1),decision(1),segment(.19),status(2),decision(2,"planner_timeout"),
            segment(.2),status(3),decision(3,"planner_timeout")]
        with tempfile.TemporaryDirectory() as td:
            folder=Path(td)/"attempt-1000000000000"
            folder.mkdir()
            (folder/"events.jsonl").write_bytes(b"test")
            evidence=dict(events=log.digest(b"test"),counted=[[1,0],[2,800],[3,797]])
            plans=legs.requests(row,folder,ev,2.,evidence,[(1000,1100,2)])
            for err in (dict(events="missing"),dict(counted=[[1,0],[3,700]])):
                with self.assertRaises(ValueError):
                    legs.requests(row,folder,ev,2.,dict(evidence,**err),[])
        self.assertEqual([p["terminal_timeout"] for p in plans],[0,0,1])
        self.assertTrue(all(x["stable_slots"]==2 for x in plans))
        report=legs.interpretation(plans,legs.breakdown(plans,["B1"]))
        self.assertEqual(report["overall"]["affected"],1)
        self.assertEqual(report["overall"]["near_timeout"],2)
        self.assertEqual([q["requests"] for q in report["bands"]],[1,1,0,1])
        self.assertIsNone(report["bands"][2]["timeout_rate"])

    def test_slot_boundaries_not_classified(self):
        intervals=[(2,10,1),(10,20,3)]
        self.assertEqual([legs.stable_slots(intervals,t) for t in (2,5,9.5,10,10.5,13,22)],[0,1,0,0,0,3,0])

    def test_missing_trace_never_implies_zero_near_messages(self):
        row=dict(job_id="P1-00",episode=0,arm="P1",detail="stop")
        ev=[segment(.23),status(2),decision(2,"planner_timeout")]
        plans=legs.requests(row,Path("attempt-1"),ev,0.,None,[])
        self.assertIsNone(plans[0]["close_messages"])
        self.assertEqual(legs.interpretation(plans,legs.breakdown(plans,["P1"])),{})
        self.assertEqual(plans[0]["terminal_timeout"],0)
