"""No UE, credentials or remote API required for the boundary and queue tests."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools/experiments/adaptive"))
from analysis_utils import exact, paired, wilson
from online import ARMS, audit
from reference_grid import row_distance
from benchmarks.common.results import seal, recover, checkpoint
from benchmarks.common.state import Queue, save
from benchmarks.uav_on.evaluator import evaluate
from benchmarks.uav_on.live import ordered
from run import parser, make_plan


class TestCampaign(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.q=Queue(self.root)
        self.addCleanup(self.q.close)
        tasks=[dict(episode_id=str(i)) for i in range(51)]
        self.jobs=ordered(tasks,ARMS,"CabinLake")
        self.cfg=dict(jobs=self.jobs,scene="CabinLake",max_actions=150,mode="official4",
                      call_limit=32,variants=ARMS)
        self.q.init(self.cfg)

    def test_complete_crossover(self):
        self.assertEqual(len(self.jobs),153)
        self.assertEqual(len(set(j["id"] for j in self.jobs)),153)
        triplet=[self.q.claim(i,3,153) for i in (1,2,3)]
        self.assertEqual([j["policy"] for j in triplet],ARMS)
        self.assertEqual(len(set(j["episode"] for j in triplet)),1)
        self.q.finish(triplet[2],dict(sr=0,reason="no_site"))
        new=self.q.claim(3,3,153)
        self.assertNotEqual(new["episode"],triplet[2]["episode"])
        self.assertEqual(new["policy"],ARMS[-1])

    def test_resume_identity(self):
        self.q.init(self.cfg,True)
        with self.assertRaises(ValueError):
            self.q.init(dict(self.cfg,call_limit=30),True)

    def test_failure_not_retried(self):
        job=self.q.claim(1,3,1)
        self.q.finish(job,dict(sr=0,reason="step_limit"))
        self.assertIsNone(self.q.claim(1,3,1))

    def test_infra_limit(self):
        for i in range(3):
            job=self.q.claim(1,3,1)
            self.assertEqual(job["n"],i+1)
            self.q.finish(job,error="RPC")
        self.assertIsNone(self.q.claim(1,3,1))

    def test_recover_before_commit(self):
        for i in (1,2,3):
            job=self.q.claim(i,3,3)
            d=self.root/job["folder"]
            d.mkdir(parents=True)
            task=dict(episode_id=job["episode"],pose=[[1,0,-10]],info=dict(geodesic_distance=1.))
            trace=[dict(action=k,ned=[0,0,-10],yaw=0,collision=False) for k in (None,"stop")]
            save(d/"actions.json",trace)
            save(d/"task.json",task)
            result=evaluate(task,trace,"stop")[0]
            result.update(elapsed_s=1.,vlm_calls=2,estimated_cny=0.)
            seal(d,job,result)
        recover(self.q)
        self.assertEqual(len(checkpoint(self.q)),3)
        self.assertFalse(audit(self.root,self.root/"audit"))
        self.assertTrue((self.root/"audit/online.svg").exists())
        save(d/"task.json",{})
        with self.assertRaises(ValueError):
            audit(self.root,self.root/"audit2")

    def test_arguments(self):
        args=parser().parse_args("--platform airsim --scene CabinLake --tasks 51 --schedule dynamic --variants B0 B9 B8 --workers 3 --dry-run".split())
        self.assertEqual(make_plan(args)["total"],153)
        args.variants=["B8","B8"]
        with self.assertRaises(ValueError):
            make_plan(args)

    def test_no_real_control(self):
        args=parser().parse_args("--platform real --variant B8 --dry-run".split())
        with self.assertRaises(ValueError):
            make_plan(args)

    def test_cross_platform_threshold(self):
        src=np.ones((201,201),np.uint8)
        src[100,100]=0
        dist=row_distance(src,cv2.DIST_L2,5)
        self.assertEqual(dist[105,105],7)
        self.assertAlmostEqual(dist[102,101],2.1969,places=5)
        self.assertEqual(dist[100,107],7)
        self.assertEqual(dist[100,100],0)
        self.assertGreater(row_distance(np.ones_like(src),cv2.DIST_L2,5).min(),1e38)

    def test_intervals(self):
        self.assertAlmostEqual(exact(3,0),.25)
        self.assertEqual(exact(0,0),1.)
        self.assertEqual(paired([0.,1.],[1.,0.],True)["diff"],0.)
        self.assertIsNone(wilson(0,0)["rate"])
        self.assertAlmostEqual(wilson(5,10)["rate"],.5)
