"""Offline gates for the SITL handover, offline scoring, and read-only input check."""
import math
import unittest
import numpy as np
from run import make_plan,parser
from adapters.real.check import body_pose
from tools.localization.sitl_ekf import flags
from tools.localization.metrics import quality


class Audit(unittest.TestCase):
    def test_no_flight_on_hardware(self):
        base="--platform real --localization fast_livo --camera d435i"
        def options(s):
            return make_plan(parser().parse_args(s.split()))
        for line in (base,base+" --check-only --scene warehouse",
                     "--platform gazebo --scene warehouse --check-only",
                     "--platform real --check-only"):
            with self.assertRaises(ValueError):
                options(line)
        self.assertTrue(options(base+" --check-only")["read_only"])

    def test_real_requires_own_mount(self):
        self.assertIsNone(body_pose([1,2,3],[0,0,0,1],None))
        pose=body_pose([1,2,3],[0,0,0,1],[.1,0,0,0,0,0])
        np.testing.assert_allclose(pose[:3,3],[.9,2,3])

    def test_all_reporting_estimators_must_agree(self):
        ok="Instance 0:\n cs_gps: False\n cs_ev_pos: True\n cs_ev_hgt: True\n"
        self.assertTrue(flags(ok+"Instance 1:\n",False))
        self.assertFalse(flags("",False))
        self.assertFalse(flags(ok,True))
        self.assertFalse(flags(ok+ok.replace("cs_ev_hgt: True","cs_ev_hgt: False"),False))

    @staticmethod
    def motion(scale=1.):
        d=dict(truth=[],estimate=[],health=[])
        for i,t in enumerate(np.linspace(10,14,201)):
            x=t-10
            a=math.sqrt(.5)*(-1 if i%2 else 1)
            d["truth"].append([t,t,t,[x,0,1,0,0,0,1]])
            d["estimate"].append([t,t+.04,t,[2,x*scale-3,2,0,0,a,a]])
        return d

    def test_origin_and_sign_do_not_bias_metrics(self):
        m,_=quality(self.motion())
        for k in ("ate_m","rpe_1s_m","yaw_deg"):
            self.assertAlmostEqual(m[k],0.)
        self.assertAlmostEqual(m["odom_hz"],50.)
        self.assertAlmostEqual(m["age_p95_ms"],40.)

    def test_cannot_fit_away_scale_drift(self):
        m,_=quality(self.motion(2.))
        self.assertAlmostEqual(m["rpe_1s_m"],1.,places=2)
        self.assertGreater(m["max_m"],3.)

    def test_controller_descent_error_is_separate_from_navigation(self):
        from copy import deepcopy
        d=self.motion()
        d["px4"]=deepcopy(d["estimate"])
        for key in ("truth","estimate","px4"):
            for row in d[key][-20:]:
                row[3][2]-=.9
        d["px4"][-10][3][2]-=1.5
        m,_=quality(d)
        self.assertAlmostEqual(m["ate_m"],0.)
        self.assertAlmostEqual(m["px4_air_ate_m"],0.)
        self.assertGreater(m["px4_ate_m"],.1)
        self.assertAlmostEqual(m["px4_peak_truth_z_m"],.1)
        self.assertAlmostEqual(m["px4_peak_dz_m"],-1.5)
        self.assertAlmostEqual(m["px4_post_air_max_abs_dz_m"],1.5)

    def test_no_extrapolation_across_truth_dropout(self):
        d=self.motion()
        del d["truth"][50:100]
        m,_=quality(d)
        self.assertLess(m["coverage"],.76)
