import math
import unittest
import numpy as np

from adapters.airsim.adaptive import commands, can_approach
from adapters.airsim.preview import preview
from navigation_core.exploration.adaptive import Adaptive, SPEC, VARIANTS, abstention
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.exploration.scoring import check_segments, gain, utility
from navigation_core.memory.target_belief import TargetBelief, valid

CFG = SPEC["discrete"]
HERE = [0., 0., 10., 0.]
SITE = dict(id="A", x=10., y=0.)
BAD = abstention()[0]


def world():
    g = KnownRoutes.__new__(KnownRoutes)
    g.origin = np.zeros(2)
    g.mid, g.res = 50, .5
    g.seen = np.ones((101,101),bool)
    g.free = g.seen.copy()
    g.wall = ~g.free
    g.clear = np.full(g.free.shape, 8.)
    return g


def target(x=8., y=0., support=44):
    return dict(x=x,y=y,z=10.,support=support)


def agent(name="B8", **opts):
    return Adaptive(name,"discrete",preview,**opts)


def step(p, g=None, sites=(), d=None, t=None, o=HERE, budget=150, calls=30, **kw):
    return p.plan(o,g or world(),sites,d or {},t,[],budget,calls,**kw)


class TestRoute(unittest.TestCase):
    def setUp(self):
        self.g = world()
        self.seg = [HERE,[5.,0.]]

    def result(self, outward=False):
        return check_segments(self.g,self.seg,CFG,outward)[1]

    def test_inside(self):
        self.assertEqual(self.result(),"known")

    def test_invalid_position(self):
        for bad in (float("nan"),float("inf"),100.):
            self.seg[-1][0] = bad
            self.assertEqual(self.result(),"outside")

    def test_rotation(self):
        self.seg[1] = [0.,0.,10.,1.]
        self.assertEqual(self.result(),"no_translation")

    def test_unsupported(self):
        self.g.seen[50,52]=False
        self.assertEqual(self.result(True),"unobserved")

    def test_obstacle(self):
        self.g.wall[50,55]=True
        self.assertEqual(self.result(True),"obstacle")

    def test_nan_distance(self):
        self.g.clear[50,57]=np.nan
        self.assertEqual(self.result(True),"obstacle")

    def test_diagonal(self):
        self.g.wall[50,51]=True
        self.seg[1]=[5.,5.]
        self.assertEqual(self.result(),"corner")

    def test_band(self):
        self.g.free[50,50:53]=False
        self.g.clear[50,50:54]=[2.,2.5,3.,3.5]
        self.assertEqual(self.result(),"inflation")
        self.assertEqual(self.result(True),"outward")
        self.g.clear[50,50]=1.8
        self.assertEqual(self.result(True),"inflation")

    def test_side_inflation_cannot_use_departure_exception_from_free_space(self):
        self.seg[1]=[3.5,3.5]
        self.g.free[50,51]=False
        self.g.clear[50,51]=3.0
        self.assertEqual(self.result(True),"inflation")
        self.assertEqual(self.result(),"inflation")

    def test_non_monotone(self):
        self.g.free[50,50:53]=False
        self.g.clear[50,50:54]=[2.6,2.2,3.,3.5]
        self.assertEqual(self.result(True),"non_egress")

    def test_cannot_finish_in_band(self):
        self.g.free[50,50:61]=False
        self.g.clear[50,50:61]=2.5
        self.assertEqual(self.result(True),"inflation")

    def test_wall_hides_unknown(self):
        self.g.seen[:,53:]=False
        self.assertGreater(gain(self.g,HERE,6.),0.)
        self.g.wall[:,52]=True
        self.assertEqual(gain(self.g,HERE,6.),0.)

    def test_gain_no_edge_incentive(self):
        self.assertEqual(gain(self.g,[25.,25.],6.),0.)

    def test_budget(self):
        for n in (0,1):
            self.assertEqual(step(agent("B1"),sites=[SITE],d=BAD,budget=n)["action"]["kind"],"halt")

    def test_single_known_stride(self):
        self.g.seen[:,63:]=False
        r=step(agent("B1"),self.g,[SITE],BAD)
        self.assertEqual(r["events"],["model_abstention","verified_prefix","repaired"])
        self.assertEqual(commands(HERE,r["action"])[0],["forward"])

    def test_no_prefix_unknown(self):
        self.g.seen[:,58:]=False
        self.assertEqual(step(agent("B1"),self.g,[SITE],BAD)["action"]["kind"],"halt")

    def test_quantization(self):
        a,points=preview(HERE,[[0.,8.]])
        self.assertEqual(a,["rotl"]*6+["forward"]*2)
        self.assertAlmostEqual(points[-1][1],10.)

    def test_overshoot(self):
        self.g.wall[50,70]=True
        r=step(agent("B2",overrides={"prefix_steps":0}),self.g,[dict(SITE,x=8.)],dict(site="A"))
        self.assertEqual(r["action"]["kind"],"halt")

    def test_up_has_no_view(self):
        self.assertFalse(can_approach(None,HERE,CFG,50)(dict(kind="ascend",target=[0,0,30]),self.g))


class TestPlan(unittest.TestCase):
    def test_versions(self):
        self.assertEqual(set(VARIANTS),{"B%d"%k for k in range(10)})
        self.assertEqual(agent("B0").features,set())
        with self.assertRaises(ValueError):
            Adaptive("B8","discrete")
        with self.assertRaises(ValueError):
            agent("B")

    def test_rescue_only_b1(self):
        for b in ("B0","B2","B3","B4","B5","B6"):
            self.assertEqual(step(agent(b),sites=[SITE],d=BAD)["action"]["reason"],"schema_failure")
        self.assertEqual(step(agent("B1"),sites=[SITE],d=BAD)["action"]["kind"],"visit")

    def test_rejected_target_never_promoted(self):
        a=agent()
        step(a,t=target())
        r=step(a,sites=[SITE],t=target(),d=dict(BAD,site="A"))
        self.assertIsNone(r["preferred"])
        self.assertIsNone(r["belief"])
        self.assertEqual(r["action"]["kind"],"visit")

    def test_no_call_budget(self):
        self.assertEqual(step(agent(),sites=[SITE],d=BAD,calls=1)["action"]["reason"],"call_limit")

    def test_b9_passes_selection(self):
        d=dict(site="A")
        self.assertEqual(step(agent("B9"),sites=[SITE],d=d)["action"],step(agent("B0"),sites=[SITE],d=d)["action"])

    def test_egress(self):
        r=step(agent("B3"))
        self.assertEqual(r["events"],["local_escape"])
        self.assertEqual(len(r["candidates"]),48)
        self.assertIn(commands(HERE,r["action"])[0],(["forward"],["forward"]*2))

    def test_band_never_allows_two_steps(self):
        g=world()
        g.clear[:,50:53]=[2.,2.5,3.]
        g.free[:,50:53]=False
        g.seen[:,:50]=False
        r=step(agent("B3"),g)
        accepted=[s for s in r["candidates"] if s["feasible"]]
        self.assertTrue(accepted)
        for s in accepted:
            self.assertEqual(s["reason"],"outward")
            self.assertEqual(s["actions"].count("forward"),1)

    def test_escape_cap(self):
        a=agent("B3")
        a.recoveries=3
        self.assertEqual(step(a)["action"]["kind"],"halt")

    def test_active_sensing_cost(self):
        r=step(agent("B4"))
        self.assertEqual(commands(HERE,r["action"])[0],["rotl"]*6)

    def test_active_caps(self):
        a=agent("B4")
        self.assertEqual(step(a,budget=7)["action"]["kind"],"halt")
        self.assertEqual([step(a)["action"]["kind"] for i in range(5)],["look","halt","look","halt","halt"])

    def test_loop(self):
        a=agent()
        step(a)
        step(a,o=[5,0,10,0])
        r=step(a)
        self.assertTrue(r["loop"])
        self.assertEqual(r["action"]["reason"],"loop")

    def test_blind(self):
        g=world()
        g.seen.fill(False)
        self.assertEqual(step(agent("B3"),g)["action"]["kind"],"halt")
        self.assertEqual(step(agent("B8"),g)["action"]["kind"],"look")

    def test_semantic_preference(self):
        r=step(agent("B2"),sites=[dict(SITE,y=5.),dict(SITE,id="B",y=-5.)],d=dict(site="B"))
        self.assertEqual(r["action"]["site"],"B")
        p=r["candidates"][1]["parts"]
        self.assertEqual(p["semantic"],1.)
        self.assertGreater(utility(p,SPEC["weights"]),utility(dict(p,revisit=1.),SPEC["weights"]))

    def test_indoor(self):
        a=Adaptive("B8","continuous")
        self.assertEqual(step(a,t=target())["action"]["kind"],"confirm")
        g=world()
        g.free.fill(False)
        self.assertEqual(step(a,g)["action"]["kind"],"halt")

    def test_blocked_target(self):
        r=step(agent(),t=target(36),motion_check=lambda *args:False)
        self.assertIn("blocked_approach",r["events"])


class TestObject(unittest.TestCase):
    def setUp(self):
        self.b=TargetBelief(SPEC["belief"],CFG)

    def test_invalid(self):
        for t in (None,{},target(support=7),target(float("nan")),target(support=math.inf)):
            self.assertFalse(valid(t))

    def test_instances(self):
        self.b.update(target(),HERE,0)
        self.assertEqual(self.b.update(target(-10.),HERE,1)["track"],1)

    def test_bound(self):
        for i in range(10):
            self.b.update(target(i*10.),HERE,i)
        self.assertLessEqual(len(self.b.tracks),6)

    def test_same_origin(self):
        self.b.update(target(),HERE,0)
        self.assertEqual(self.b.update(target(),HERE,1)["views"],1)

    def test_fused(self):
        self.b.update(target(),HERE,0)
        q=self.b.update(target(9),[5,0,10,0],1)
        self.assertEqual(q["views"],2)
        self.assertTrue(8<q["fused"][0]<9)

    def test_decay(self):
        self.b.update(target(),HERE,0)
        self.b.update(None,HERE,1)
        self.assertLess(self.b.support([8,0],1,5),.72)
        self.b.update(None,HERE,5)
        self.assertEqual(self.b.support([8,0],5,5),0.)

    def test_consensus(self):
        a=agent()
        step(a,t=target())
        r=step(a,t=target(),o=[5,0,10,0])
        self.assertEqual(r["action"]["kind"],"stop")

    def test_no_stop_from_track(self):
        a=agent()
        step(a,t=target())
        step(a)
        self.assertNotEqual(step(a,t=target(),o=[5,0,10,0])["action"]["kind"],"stop")

    def test_range_never_extended(self):
        a=agent()
        step(a,t=target(11.9),o=[-3,0,10,0])
        self.assertEqual(step(a,t=target(12.1))["action"]["kind"],"approach")

    def test_parallax(self):
        for v,expected in [("B0","stop"),("B6","check")]:
            a=agent(v)
            step(a,t=target())
            self.assertEqual(step(a,t=target())["action"]["kind"],expected)

    def test_keep_older_confirmation(self):
        a=agent("B6")
        for xy in ([-3.,0.,10.,0.],HERE):
            step(a,t=target(),o=xy)
        self.assertEqual(step(a,t=target())["action"]["kind"],"stop")

    def test_no_stuck_veto(self):
        a=agent("B6")
        step(a,t=target())
        step(a,t=target())
        self.assertEqual(step(a,t=target())["action"]["kind"],"halt")
