import unittest
import numpy as np

from adapters.airsim.geometry import (
    NED_ENU, History, ExposureClock, Reject, Registration, enu_flu, optical, rotation, slerp, matrix,
    cloud, RAY_NORM, depth_packet, vector
)
from adapters.airsim.sim import Pose

Q = [0., 0., 0., 1.]


class Sensors(unittest.TestCase):
    def test_coordinates(self):
        p, r = enu_flu([1., 2., -3.], Q)
        np.testing.assert_allclose(p, [2., 1., 3.])
        np.testing.assert_allclose(NED_ENU @ p, [1., 2., -3.])
        np.testing.assert_allclose(r, rotation(np.pi/2), atol=1e-9)
        for index in range(4):
            center, basis = optical(p, r, index)
            old = Pose((1., 2., -3.), 0.).frame(index, index, 10)
            np.testing.assert_allclose(center, old["pose"][:3], atol=1e-10)
            np.testing.assert_allclose(basis, old["optical_to_world"], atol=1e-10)
            self.assertAlmostEqual(np.linalg.det(basis), 1)
        reg = Registration([1., -2., 1.5], .15, [51., 11., 10.], -1.4)
        np.testing.assert_allclose(reg.local(reg.world(p)), p)

    def test_interpolation(self):
        h = History(.15)
        self.assertTrue(h.push(1, [0, 1, 2], Q))
        self.assertFalse(h.push(1, [0, 1, 2], Q))
        h.push(100000001, [2, 3, 4], [0, 0, 1, 0])
        xyz, r = h.at(50000001)
        np.testing.assert_allclose(xyz, [1, 2, 3])
        np.testing.assert_allclose(r, rotation(np.pi/2), atol=1e-9)
        np.testing.assert_allclose(slerp(Q, -np.array(Q), .5), Q)
        h.push(400000001, [2, 3, 4], Q)
        for t in (0, 200000001, 400000002):
            with self.assertRaises(Reject):
                h.at(t)
        for bad in ([0]*4, [np.nan]*4):
            with self.assertRaises(Reject):
                matrix(bad)
        with self.assertRaises(Reject):
            vector([0, np.inf, 1])

    def test_clock(self):
        c = ExposureClock()
        c.anchor(1000, 10, 20)
        left = c.anchor(1100, 210, 220)
        self.assertEqual(c.map(1050, left, 220), 115)
        for stamp, now in ((1050, 221), (900, 220), (1200, 220), (1060, 300000000)):
            with self.assertRaises(Reject):
                c.map(stamp, left, now)
        for arg in [(1100, 230, 231), (1300, 215, 90000000)]:
            with self.assertRaises(Reject):
                c.anchor(*arg)

    def test_cloud(self):
        a = 3.*RAY_NORM
        a[0, :6] = [np.nan, np.inf, -1, .02, 100., 0.]
        z, mm = depth_packet(a)
        self.assertTrue((mm[0, :6] == 1).all())
        self.assertTrue((mm[1:] == 3000).all())
        points = cloud(z, 1)
        self.assertEqual(points.shape, (256*256-6, 3))
        self.assertTrue((points[:, 2] == 3).all())
        with self.assertRaises(Reject):
            depth_packet(np.zeros_like(a))

    def test_native_depth_isolated_from_benchmark_saturation(self):
        a = np.full((256, 256), 2096., dtype=np.float32)
        a[0,:7] = [np.nan, np.inf, -1., .01, 100., 4096., 65504.]
        with self.assertRaises(Reject):
            depth_packet(a)
        z, mm = depth_packet(a, native=True)
        self.assertTrue((mm[0,:7] == 1).all())
        self.assertTrue((mm[1:] == 65000).all())
        self.assertGreater(z[128,128], 2000)
        with self.assertRaises(Reject):
            depth_packet(np.full_like(a,100.), native=True)
