import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, TargetView
from navigation_core.outdoor._ranging_geometry import reject
from navigation_core.outdoor.recovery import recover


class LaserRecovery(unittest.TestCase):
    def setUp(self):
        self.camera=lambda t,x: CameraModel(t,512,512,np.array([[256.,0,255.5],[0,256.,255.5],[0,0,1.]]),
                                             [x,0,0],np.eye(3),"view")
        self.first=self.camera(1_000_000_000,0.)
        self.last=self.camera(2_000_000_000,.5)
        self.box=(450,400,650,600)
        self.current=(400,400,600,600)
        self.cluster=np.array([[.5+x,y,5.] for x in np.arange(-.4,.41,.08) for y in np.arange(-.4,.41,.08)])
        self.ring=np.array([[.5+x,y,8.] for x in [-2.,2.] for y in np.arange(-1.,1.,.1)])
        self.d={}

    def run_hit(self, points=None, box=True, stamp=1_950_000_000, votes=3):
        points=np.vstack((self.cluster,self.ring)) if points is None else points
        view=TargetView(self.last,self.current,(Cloud(stamp,points,self.last.origin),))
        value=recover(self.first,self.box if box else None,view,votes,evidence=self.d)
        if value.surface_enu:
            self.assertEqual(tuple(view.scans[-1].points_enu[self.d["selected_row"]]),value.surface_enu)
            self.assertEqual(value.source,"lidar")
        return value

    def test_actual_scan_only_and_repeat(self):
        a=self.run_hit()
        self.assertIsNotNone(a.surface_enu)
        points=np.vstack((self.cluster,self.ring))
        b=self.run_hit(np.repeat(points[::-1],10,axis=0))
        self.assertEqual(a,b)

    def test_free_of_fabricated_ray(self):
        x=np.repeat([[.5,0,5.]],500,axis=0)
        self.assertIsNone(self.run_hit(np.vstack((x,self.ring))).surface_enu)

    def test_grazing_plane_extends_across_collar(self):
        x,y=np.meshgrid(np.arange(-1.54,1.55,.074),np.arange(-1.54,1.55,.074))
        for k in (.25,.32,.35,.4,-.30):
            z=5/(1-.2*k*x)
            points=np.column_stack([.5+.2*x.ravel()*z.ravel(),.2*y.ravel()*z.ravel(),z.ravel()])
            self.assertIsNone(self.run_hit(points).surface_enu)
            with patch("navigation_core.outdoor.recovery.foreground",return_value=reject("no_foreground")):
                self.assertEqual(self.run_hit(points).reason,"shared_background_continuation")

    def test_disjoint_angular_islands_do_not_offer_joint_support(self):
        for gap in (.25,.28,.30,.32,.35,.4):
            d=np.array([[.5+sx*gap+i*.03,sy*gap+j*.03,5.] for sx in [-1,1] for sy in [-1,1]
                        for i in range(2) for j in range(2)])
            block=np.vstack([d,self.ring])
            for cloud in (block,np.repeat(block[::-1],25,axis=0)):
                self.assertIsNone(self.run_hit(cloud).surface_enu)

    def test_history_cannot_rescue_missing_or_competing_latest_surface(self):
        previous=Cloud(1_810_000_000,np.vstack((self.cluster,self.ring)),self.last.origin)
        latest=Cloud(1_950_000_000,self.ring,self.last.origin)
        value=recover(self.first,self.box,TargetView(self.last,self.current,(previous,latest)),3,evidence=self.d)
        self.assertIsNone(value.surface_enu)
        with patch("navigation_core.outdoor.recovery.foreground",return_value=reject("ambiguous_foreground")):
            self.assertEqual(self.run_hit().reason,"ambiguous_foreground")

    def test_two_box_evidence(self):
        with patch("navigation_core.outdoor.recovery.foreground",return_value=reject("no_foreground")):
            a=self.run_hit()
            self.assertTrue(a.surface_enu)
            self.assertEqual(self.d["method"],"shared_frustum")
            self.assertIn(self.d["selected_row"],self.d["supporting_rows"])
            self.assertEqual(self.run_hit(votes=1).reason,"weak_shared_geometry")
            self.assertIsNone(self.run_hit(self.cluster).surface_enu)
            self.assertIsNone(self.run_hit(np.vstack([self.cluster,self.ring*[.625,.625,.625]])).surface_enu)
        self.box=(0,0,50,50)
        self.assertEqual(self.run_hit().reason,"disjoint_frusta")

    def test_camera_time_and_parallax(self):
        self.assertEqual(self.run_hit(stamp=1_799_999_999).reason,"unsynchronized_scan")
        self.assertEqual(self.run_hit(stamp=self.first.stamp_ns).reason,"invalid_reobservation")
        self.first=self.camera(1_000_000_000,.45)
        self.assertEqual(self.run_hit().reason,"invalid_reobservation")
        self.first=self.camera(2_000_000_000,0)
        self.assertEqual(self.run_hit().reason,"invalid_reobservation")

    def test_ambiguous_and_empty(self):
        self.assertEqual(self.run_hit(box=False,votes=1).reason,"unsupported_new_target")
        self.assertEqual(self.run_hit(votes=True).reason,"no_detection_support")
        self.assertEqual(self.run_hit(votes=0).reason,"no_detection_support")
        self.assertEqual(self.run_hit(votes=7).reason,"no_detection_support")
        self.assertFalse(self.run_hit(np.empty((0,3))).surface_enu)
        self.assertNotIn("selected_row",self.d)


if __name__=="__main__":
    unittest.main()
