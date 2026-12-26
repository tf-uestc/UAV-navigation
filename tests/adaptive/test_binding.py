"""Real perception and mapping with synthetic sensor and HTTP boundaries."""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"uavon"))
from test_adapter import Fake, Answers, START

from adapters.airsim.adaptive import can_approach, execute
from adapters.airsim.sim import Flight, Survey
from benchmarks.replay.dataset import read, save, digest
from benchmarks.replay.observation import Tape, MatchClient, Incompatible
from benchmarks.uav_on.runner import run_one, Calls
from navigation_core.exploration.adaptive import SPEC, allow_recovery
from navigation_core.exploration.grid import rasterize
from navigation_core.exploration.scoring import supported_grid
from navigation_core.interfaces import EndEpisode


class TestBinding(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory(dir=".")
        self.addCleanup(temp.cleanup)
        self.p=Path(os.path.relpath(temp.name))
        env=patch.dict(os.environ,VLM_API_KEY="fixture",VLM_MODEL="fixture")
        env.start()
        self.addCleanup(env.stop)
        self.f=Fake()
        self.c=Calls(32,Answers())

    def fly(self,v="B0",mode="official4"):
        return run_one(self.f,START,"bag","A",mode,self.p,self.c,variant=v)

    def capture(self,depth):
        self.f.depth=depth
        cam=Survey(Flight(self.f,START),"official4","bag")
        cam.out=self.p
        cam.survey()
        return cam.flight.pose.enu()

    def test_b0(self):
        trace,reason=self.fly()
        self.assertEqual(reason,"stop")
        self.assertEqual(trace[-1]["action"],"stop")
        self.assertFalse((self.p/"step-000/adaptive.json").exists())

    def test_live_adapter(self):
        trace,reason=self.fly("B9")
        self.assertEqual(reason,"stop")
        self.assertEqual(read(self.p/"step-001/adaptive.json")["action"]["kind"],"stop")
        self.assertEqual(self.f.views,[(0,1,2,3)]*2)
        self.assertEqual(len(trace)-1,len(self.f.actions))

    def test_real_guard(self):
        trace,_=self.fly("B8")
        self.assertIn("veto_stop",read(self.p/"step-001/adaptive.json")["events"])
        self.assertNotEqual(trace[3]["action"] if len(trace)>3 else "", "stop")

    def test_abort_on_bad_mode(self):
        for mode in ("panoramic90","rot8"):
            with self.assertRaises(ValueError):
                self.fly("B8",mode)

    def test_call_cap(self):
        self.c.limit=1
        self.assertEqual(self.fly("B8")[1],"call_limit")
        self.assertEqual(self.c.used,1)

    def test_collision(self):
        self.f.collision=True
        with self.assertRaisesRegex(EndEpisode,"collision"):
            execute(Flight(self.f,START),dict(kind="look",count=6))
        self.assertEqual(len(self.f.actions),1)

    def test_paid_look(self):
        f=Flight(self.f,START)
        execute(f,dict(kind="look",count=6))
        cam=Survey(f,"official4","bag")
        cam.out=self.p
        cam.survey()
        self.assertEqual(self.f.views,[(0,1,2,3)])
        self.assertEqual(self.f.actions,["rotl"]*6)
        self.assertAlmostEqual(f.pose.enu()[3],np.pi)

    def test_saturation(self):
        pose=self.capture(100.)
        free,wall=rasterize([self.p],pose,False)
        orig,_=rasterize([self.p],pose)
        self.assertFalse(wall.any())
        self.assertGreater(orig.sum(),free.sum())
        self.assertLess(int(free.sum()),35)

    def test_invalid_range(self):
        pose=self.capture(float("nan"))
        free,wall=rasterize([self.p],pose,False)
        self.assertFalse(wall.any())
        self.assertLess(int(free.sum()),35)

    def test_near_body_is_not_sensor_support(self):
        pose=self.capture(100.)
        old,_=rasterize([self.p],pose,False)
        direct,_=rasterize([self.p],pose,False,mark_origin=False)
        self.assertEqual(int(old.sum()),29)
        self.assertFalse(direct.any())
        # Even with an open legacy map, only the pose itself is known on empty input.
        ones=np.ones_like(old)
        np.savez(self.p/"navigation-grid.npz",known=ones,seen=ones,wall=np.zeros_like(ones),
                 resolution=.5,origin=pose[:2],clear=ones*20)
        g=supported_grid(self.p,pose,[],True)
        self.assertEqual(int(g.seen.sum()),1)
        self.assertEqual(int(g.free.sum()),1)
        self.assertTrue(g.free[100,100])
        from navigation_core.exploration.scoring import check_segments
        self.assertFalse(check_segments(g,[pose,[pose[0]+5,pose[1]]],SPEC["discrete"])[0])

    def test_anchor_never_unblocks_an_inflated_or_wall_cell(self):
        pose=self.capture(100.)
        ones=np.ones((201,201),np.uint8)
        free=ones.copy()
        free[100,100]=0
        for wall in (0,1):
            np.savez(self.p/"navigation-grid.npz",known=free,seen=ones,wall=(ones-free)*wall,
                     resolution=.5,origin=pose[:2],clear=free*20)
            g=supported_grid(self.p,pose,[],True)
            self.assertFalse(g.free.any())
            self.assertEqual(bool(g.wall[100,100]),bool(wall))

    def test_anchor_without_source_is_not_inserted(self):
        pose=self.capture(100.)
        ones=np.ones((201,201),np.uint8)
        np.savez(self.p/"navigation-grid.npz",known=ones,seen=1-ones,wall=1-ones,
                 resolution=.5,origin=pose[:2],clear=ones*20)
        g=supported_grid(self.p,pose,[],True)
        self.assertFalse(g.seen.any())
        self.assertFalse(g.free.any())

    def test_omitting_prior_preserves_measured_obstacle_cells(self):
        pose=self.capture(10.)
        prior,w=rasterize([self.p],pose,False)
        sensor,z=rasterize([self.p],pose,False,mark_origin=False)
        np.testing.assert_array_equal(w,z)
        self.assertTrue(sensor.any())
        self.assertTrue(np.all(sensor<=prior))

    def test_camera_missing(self):
        with self.assertRaises(FileNotFoundError):
            rasterize([self.p],[0.,0.,10.,0.],False)

    def test_vertical(self):
        pose=self.capture(10.)
        eligible=can_approach(self.p,pose,SPEC["discrete"],5)
        a=dict(kind="descend",target=[0.,0.,-10.])
        self.assertTrue(eligible(a,None))
        np.savez(str(self.p/"view3.npz"),depth=np.ones((256,256)))
        self.assertFalse(eligible(a,None))

    def test_transport_failure(self):
        exc=RuntimeError("bounded cloud retries exhausted; see receipts")
        for i in (1,2):
            save(self.p/("cloud-%d.json"%i),dict(http=503,reply="?",invalid="bad"))
        self.assertFalse(allow_recovery(self.p,exc))

    def test_malformed(self):
        exc=RuntimeError("bounded cloud retries exhausted; see receipts")
        for i in (1,2):
            save(self.p/("cloud-%d.json"%i),dict(http=200,reply="?",invalid="bad"))
            self.assertEqual(allow_recovery(self.p,exc),i==2)
        self.assertFalse(allow_recovery(self.p,RuntimeError("unexpected auth response")))

    def test_repair_without_fabricated_target(self):
        class Broken(Answers):
            def __call__(self,*args,**kwargs):
                answer=super().__call__(*args,**kwargs)
                answer.json=lambda:dict(choices=[dict(message=dict(content="not JSON"))])
                return answer
        self.c=Calls(4,Broken())
        self.fly("B8")
        step=read(self.p/"step-000/adaptive.json")
        self.assertIn("model_abstention",step["events"])
        self.assertIsNone(step["belief"])
        self.assertLessEqual(self.c.used,4)

    def test_tape(self):
        save(self.p/"cloud-1.json",dict(http=200,reply="record",input_sha256=digest({"x":1})))
        tape=Tape()
        tape.at(self.p)
        with self.assertRaisesRegex(Incompatible,"request mismatch"):
            tape.post("",json={"x":2})
        self.assertEqual(tape.count,0)
        tape.at(self.p)
        self.assertTrue(tape.post("",json={"x":1}).ok)
        with self.assertRaises(Incompatible):
            tape.post("",json={"x":1})

    def test_stop_at_first_divergence(self):
        f=Flight(self.f,START)
        f.act("rotl")
        save(self.p/"actions.json",f.trace)
        m=MatchClient(self.p)
        with self.assertRaisesRegex(Incompatible,"divergence"):
            Flight(m,START).act("forward")
        self.assertEqual(m.count,1)
