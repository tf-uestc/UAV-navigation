"""No model, ROS or simulated motion in this local suite."""
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from adapters.airsim.ego import braking_radius
from adapters.airsim.stack import retire_orphan_gateway
from benchmarks.uav_on.wallet import Wallet, CAP
from navigation_core.continuous import NoPlan, fly_route
from tools.experiments.continuous import full
from tools.experiments.ego_phase3 import cohort


class Phase3Tests(unittest.TestCase):
    def test_full_design_and_ports(self):
        jobs=cohort.jobs()
        self.assertEqual(jobs,cohort.jobs())
        self.assertEqual(len(jobs),60)
        self.assertEqual(len(set(j["id"] for j in jobs)),60)
        self.assertEqual({(j["policy"],int(j["episode"])) for j in jobs},
                         {(arm,i) for arm in cohort.ARMS for i in cohort.TASKS})
        a=NS(data="data",upstream="stream",ue_bin="ue",sitl_build="sitl",lidar=False)
        for k in range(0,60,4):
            paired=jobs[k:k+4]
            self.assertEqual(len(set(j["episode"] for j in paired)),1)
            self.assertEqual(set(j["policy"] for j in paired),set(cohort.ARMS))
        for j in jobs:
            ports=set()
            for slot in range(3):
                c=full.command(a,j,slot,None,Path("dest"))
                opt=lambda x:c[c.index("--"+x)+1]
                self.assertEqual(opt("proposal-mode"),j["prompt"]+"-v3")
                self.assertEqual("--lidar" in c,j["lidar"])
                self.assertEqual("lidar" in cohort.profiles()[j["policy"]],j["lidar"])
                self.assertEqual(opt("variant"),"B0")
                self.assertEqual(opt("call-limit"),"32")
                self.assertEqual(opt("motion"),"ego")
                self.assertEqual(opt("controller"),"px4_sitl")
                self.assertIn(opt("proposal-mode"),full.result_at(Path("dest"),j,None).parts)
                ports.add(opt("port"))
            self.assertEqual(len(ports),3)
            for bad in (dict(lidar=not j["lidar"]),dict(prompt="A4"),dict(variant="B1"),
                        dict(id="wrong"),dict(episode="50")):
                with self.assertRaises(ValueError):
                    full.command(a,dict(j,**bad),0,None,Path("dest"))

    def test_previous_experiment_is_still_255(self):
        self.assertEqual(len(full.jobs()),255)
        self.assertEqual(full.proposal(dict(phase=2,policy="B1"),"P1"),"P1-v3")

    def test_endpoint_requires_real_motion(self):
        for d in (.2,.201,.25,.26,.33,.38,1.,2.4):
            b=braking_radius(d)
            self.assertTrue(.12<=b<=.18)
            self.assertGreater(d-b,.05)
        for d in (0.,.19,.199999,math.nan):
            with self.assertRaises(NoPlan):
                braking_radius(d)

    def test_clipped_vertex_audit_uses_real_18cm_test(self):
        events=[]
        class Vehicle:
            p=[0.,0.,0.,0.]
            def check(self):
                pass
            def pose(self):
                return self.p
            def remaining(self):
                return 200.
            def move(self,goal,ticket):
                self.p=[2.46,0.,0.,0.]
                return True
        fly_route(Vehicle(),[[2.6,0.]],0.,1,lambda e,**kw:events.append((e,kw)))
        self.assertEqual([x for x,_ in events],["local_goal","settled_leg"])
        self.assertFalse(events[-1][1]["used_hysteresis"])
        self.assertTrue(events[-1][1]["clipped"])
        self.assertAlmostEqual(events[-1][1]["gap_m"],.14)

    def test_fresh_account_cannot_reset_the_campaign(self):
        with tempfile.TemporaryDirectory() as tmp:
            wallet=Path(tmp)/"ledger.db"
            Wallet(wallet)
            with self.assertRaises(ValueError):
                cohort.check_carry(wallet)
            with self.assertRaises(ValueError):
                cohort.carry(wallet,wallet)
        self.assertEqual(CAP-cohort.PRIOR["units"],63_453_840)

    def test_does_not_touch_unrelated_ros_homes(self):
        with tempfile.TemporaryDirectory() as tmp,patch("os.kill") as kill:
            root=Path(tmp)
            retire_orphan_gateway(root)
            (root/"ros").mkdir()
            retire_orphan_gateway(root)
            kill.assert_not_called()
