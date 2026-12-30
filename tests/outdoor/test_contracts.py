import unittest

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.cam = CameraModel(100, 4, 4, np.array([[2,0,2],[0,2,2],[0,0,1]]),
                               [1,2,3], [[1,0,0],[0,0,1],[0,-1,0]], "front")

    def test_off_axis_and_behind(self):
        p = np.array([[3,4,3], [1,1,3], [1,4,4]])
        uv, z = self.cam.project(p)
        np.testing.assert_allclose(uv, [[4,2],[2,2],[2,1]])
        np.testing.assert_allclose(z, [2,-1,2])
        for i in (0,2):
            d = Estimate(p[i], None, "lidar", .9, 3).range_m(self.cam)
            np.testing.assert_allclose(self.cam.origin + self.cam.rays(uv[i])*d, p[i])
        self.assertGreater(d, z[2])

    def test_freeze_and_reject_future(self):
        a = np.ones((2,3))
        scan = Cloud(50, a, [2,5,0])
        a *= 3
        self.assertEqual(scan.points_enu.max(), 1)
        self.assertFalse(scan.points_enu.flags.writeable)
        for scans in ([scan,scan], [Cloud(101,a,[0,0,0])]):
            with self.assertRaises(ValueError):
                TargetView(self.cam,(0,0,1000,1000),scans)
        with self.assertRaises(ValueError):
            TargetView(self.cam,(200,0,20,800),[scan])
        with self.assertRaises(ValueError):
            Estimate(None,(0,0,0),"unknown",.2,0,"missing")
        self.assertIsNone(Estimate(None,None,"unknown",0.,0,"missing").range_m(self.cam))

    def test_rotation_rejected(self):
        with self.assertRaises(ValueError):
            CameraModel(100, 4, 4, self.cam.K, [0,0,0], np.diag([1,1,-1]), "mirror")
