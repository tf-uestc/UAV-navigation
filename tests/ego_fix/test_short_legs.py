import math
from types import SimpleNamespace as NS
import sys
import unittest
from unittest.mock import patch

import numpy as np

from adapters.airsim.ego import LIMITS, Planner, trajectory
from navigation_core.continuous import MOTION, NoPlan, fly_route, settled_leg, stage
from navigation_core.interfaces import EndEpisode


class Flight:
    def __init__(self, stops, accepted=True):
        self.p, self.stops, self.goals, self.events = [0.,0.,1.], list(stops), [], []
        self.accepted = accepted

    def check(self):
        pass

    def pose(self):
        return self.p+[0.]

    def remaining(self):
        return 200.

    def move(self, goal, ticket):
        self.goals.append(goal)
        self.p = list(self.stops.pop(0))
        return self.accepted

    def run(self, *destinations):
        fly_route(self, destinations, 1., 3, lambda e, **kw:self.events.append((e,kw)))


class ArrivalTests(unittest.TestCase):
    def test_settling_band_is_conditional(self):
        self.assertEqual(MOTION["arrival_m"],.18)
        self.assertEqual(MOTION["ego_min_request_m"],.2)
        self.assertLess(MOTION["ego_settled_m"],.35)
        for residual in (.1801,.19,.2,.2422,.25):
            f = Flight([[1.-residual, 0.,1.]])
            f.run([1.,0.])
            self.assertEqual(len(f.goals),1)
            self.assertTrue(f.events[-1][1]["used_hysteresis"])
        self.assertFalse(settled_leg([1.,0.,1.],[1.05,0.,1.],[.99,0.,1.]))
        self.assertFalse(settled_leg([1.,0.,1.],[1.,0.,1.],[.749,0.,1.]))

    def test_no_credit_for_empty_unmoved_or_unaccepted(self):
        with self.assertRaisesRegex(NoPlan,"empty_route"):
            Flight([]).run([.1,0.])
        with self.assertRaisesRegex(NoPlan,"no_progress"):
            Flight([[.01,0.,1.]]).run([.23,0.])
        for accepted in [False, None]:
            f = Flight([[.78,0.,1.],[1.,0.,1.]],accepted)
            f.run([1.,0.])
            self.assertEqual(len(f.goals),2)

    def test_clips_and_corners_do_not_disappear(self):
        f = Flight([[2.30,0.,1.],[2.50,0.,1.],[2.5,1.,1.]])
        f.run([2.52,0.],[2.52,1.])
        np.testing.assert_allclose(f.goals, [[2.4,0.,1.],[2.52,0.,1.],[2.52,1.,1.]])
        f = Flight([[.74,0.,1.],[1.,0.,1.]])
        f.run([1.,0.])
        self.assertEqual(len(f.goals),2)
        with self.assertRaisesRegex(EndEpisode,"distance_limit"):
            stage([0.,0.,1.],[1.,0.,1.],.17)

    def test_turn_and_map_reset_recheck(self):
        p = Planner.__new__(Planner)
        events = []
        p.log = lambda e, **kw: events.append((e,kw))
        p.seq = 17
        now = np.zeros(3)
        p.telemetry = NS(current=lambda: (now.copy(),None))
        def warm(check,goal):
            now[0] = .12
            return {}
        p.ensure = warm
        with patch.dict(sys.modules, {"rospy":NS(),"std_msgs.msg":NS(String=str)}):
            for distance in (.19,.31):
                with self.assertRaisesRegex(NoPlan, "goal_too_close"):
                    p.follow([distance,0.,0.],0.,lambda:None,None)
        self.assertEqual(p.seq,17)
        self.assertEqual([x[0] for x in events],["request_skipped"]*2)
        self.assertAlmostEqual(p.request_distance([.32,0.,0.],lambda:None),.20)
        with self.assertRaisesRegex(NoPlan, "invalid_local_goal"):
            p.request_distance([math.nan,0.,0.],lambda:None)

    def test_no_recovery_on_transport_error(self):
        p = Planner.__new__(Planner)
        def fail(*args):
            raise RuntimeError("lost telemetry")
        p.follow = fail
        with self.assertRaisesRegex(RuntimeError,"lost telemetry"):
            p.track([1.,0.,0.],0.,None,None,None)


def spline(xyz, knots=None):
    return NS(pos_pts=[NS(x=x,y=y,z=z) for x,y,z in xyz], emergency_stop=False, order=3,
              knots=knots or [0.]*4+[1.]*4, start_time=NS(to_sec=lambda:3.),
              mission_id="local", goal_id=3, planner_session_id="planner", traj_id=9)


class LimitsTests(unittest.TestCase):
    def setUp(self):
        self.logs = []

    def audit(self, msg):
        return trajectory(msg,0.,lambda e, **kw:self.logs.append((e,kw)))

    def test_original_limits_and_timing(self):
        self.assertEqual(LIMITS,dict(x_m=19.,y_m=19.,z_m=3.5,speed_mps=.95,acceleration_mps2=1.2))
        t = self.audit(spline([(i*.2,0.,1.) for i in range(4)]))
        self.assertAlmostEqual(t.points[-1].t,1.)
        self.assertAlmostEqual(t.points[6].velocity[0],.6)
        self.assertEqual(t.start,3.)
        self.assertNotIn("knots",self.logs[-1][1])

    def test_separate_axes_and_norms(self):
        for pts,expected in [
            ([(19.01,0.,1.)]*4,["x_m"]),
            ([(0.,-19.1,1.)]*4,["y_m"]),
            ([(0.,0.,-3.6)]*4,["z_m"]),
            ([(.25*i,.25*i,1.) for i in range(4)],["speed_mps"]),
            ([(0.,0.,1.),(0.,0.,1.),(.25,0.,1.),(.25,0.,1.)],["acceleration_mps2"])]:
            with self.assertRaisesRegex(NoPlan,"spline_outside_limits"):
                self.audit(spline(pts))
            rec = self.logs[-1][1]
            self.assertEqual(rec["exceeded"],expected)
            np.testing.assert_allclose(rec["xyz"],pts)
            self.assertEqual(rec["degree"],3)

    def test_intersample_acceleration_peak(self):
        dt = .025
        pts = [(v*1.4*dt**2,0.,1.) for v in [0,0,0,1,2]]
        with self.assertRaisesRegex(NoPlan,"spline_outside_limits"):
            self.audit(spline(pts,[(i-3)*dt for i in range(9)]))
        peak = self.logs[-1][1]["peaks"]["acceleration_mps2"]
        self.assertAlmostEqual(peak["value"],1.4)
        self.assertAlmostEqual(peak["t"],.025)
