"""Two synthetic stations in one ENU coordinate system, without files or labels."""
from dataclasses import replace
import math
import unittest

import cv2
import numpy as np

from navigation_core.outdoor import second
from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate


K = np.array([[256., 0., 255.5], [0., 256., 255.5], [0., 0., 1.]])
A = CameraModel(1_000_000_000, 512, 512, K, [0., 0., 0.], np.eye(3), "first")
B = replace(A, name="second", stamp_ns=2_000_000_000, origin=[1.024, 0., 0.])
IMAGE = np.random.default_rng(58317).integers(0, 256, (512, 512, 3), np.uint8)
HIT = np.array([0., 0., 4.096])
OLD = np.array([0., 0., 8.192])
EMPTY = Estimate(None, None, "rgb_sgbm", 0., 0, "no_consistent_dense_patch")
VISION = Estimate(tuple(OLD), None, "rgb_sgbm", .53, 7, "dense_bilateral")


def _box(camera, point, radius=16, offset=0.):
    u, v = camera.project(point)[0]
    return tuple(np.asarray([u-radius+offset, v-radius, u+radius+offset, v+radius])*1000./512.)


def _votes(box, count=3, start=1):
    return tuple(second.Vote(box, "v%d" % (start+i), start+i, i < 2, False) for i in range(count))


def _scan(camera, target=HIT, age=30_000_000, extent=1):
    uv, z = camera.project(target)
    points = np.array([uv+[3*x, 3*y] for x in range(-extent, extent+1)
                       for y in range(-extent, extent+1)])
    cloud = camera.origin+np.column_stack([(points-255.5)*z/256., np.full(len(points), z)])
    return Cloud(camera.stamp_ns-age, cloud, camera.origin+[0., .08, -1.])


def station(camera, count=3, source=None, scans=None, radius=16, offset=0.):
    cloud = _scan(camera)
    if source is None and camera is B:
        source = Estimate(tuple(map(float, cloud.points_enu[4])), None, "lidar", .85, 9, "measured")
    box = _box(camera, HIT, radius, offset)
    sides = tuple((replace(camera, stamp_ns=camera.stamp_ns+4_000_000_000+sign,
                           origin=camera.origin+[sign*.64, 0., 0.]),
                   cv2.warpAffine(IMAGE, np.float32([[1, 0, -sign*40], [0, 1, 0]]), (512, 512)))
                  for sign in (-1, 1))
    return second.Station(camera, (cloud,) if scans is None else scans, box, source or EMPTY,
                          _votes(box, count, 1 if camera is A else 100), IMAGE, sides)


class Selection(unittest.TestCase):
    def test_single_station_preservation_and_verified_replacement(self):
        old = station(A, source=VISION)
        later = station(B)
        self.assertEqual(second.select(old, later)[1], "protected_initial")
        self.assertEqual(second.select(old, later, verify=True)[1], "measured_correction")
        accepted = replace(old, value=replace(later.value, surface_enu=tuple(old.scans[0].points_enu[4])))
        self.assertTrue(second.trigger(accepted)["protected"])
        self.assertFalse(second.select(accepted, later, verify=True)[0])
        self.assertEqual(second.select(station(A), later)[1], "recovered")
        self.assertFalse(second.select(station(A), replace(later, value=EMPTY))[0])

    def test_repeated_inputs_bills_cuts_and_disjoint_votes(self):
        first, later = station(A), station(B)
        a, b = later.votes[:2]
        for votes in ((a, a), (a, replace(b, bill=a.bill)), (a, replace(b, digest=a.digest)),
                      (a, replace(b, cut=True)), first.votes):
            self.assertFalse(second.select(first, replace(later, votes=votes))[0])
        rival = _votes((10., 10., 30., 50.), 2, 300)
        self.assertFalse(second.select(first, replace(later, votes=later.votes+rival))[0])
        reliable_rgb = replace(VISION, confidence=.8, support=40)
        old = station(A, source=reliable_rgb)
        self.assertFalse(second.trigger(old)["reasons"])
        self.assertEqual(second.trigger(replace(old, votes=old.votes+rival))["reasons"], ["divided_vote"])
        self.assertEqual(second.trigger(replace(old, votes=old.votes[:1]))["reasons"], ["weak_vote"])

    def test_sustained_multiscan_conflict_and_stale_or_repeated_points(self):
        value = replace(VISION, confidence=.85, support=40)
        two = station(A, source=value, scans=(_scan(A, age=150_000_000), _scan(A)))
        self.assertEqual(second.trigger(two)["reasons"], ["two_scan_conflict"])
        stale = replace(two, scans=(_scan(A, age=200_000_001), _scan(A)))
        self.assertFalse(second.trigger(stale)["reasons"])
        repeated = tuple(replace(s, points_enu=np.repeat(s.points_enu[4:5], 60, axis=0)) for s in two.scans)
        self.assertFalse(second.trigger(replace(two, scans=repeated))["reasons"])
        self.assertFalse(second.select(station(A), replace(station(B), scans=(_scan(B, age=201_000_000),)))[0])
        with self.assertRaises(ValueError):
            second.trigger(replace(two, scans=two.scans[::-1]))

    def test_two_box_edges_neighbour_and_invalid_station(self):
        for offset, allowed in ((15., True), (15.3, False)):
            self.assertEqual(second.select(station(A, offset=offset), station(B))[0], allowed)
        for offset, allowed in ((10.2, True), (10.5, False)):
            self.assertEqual(second.select(station(A, offset=offset, source=VISION), station(B), verify=True)[0],
                             allowed)
        other = station(A, source=replace(VISION, surface_enu=(.12, 0., HIT[2])))
        self.assertFalse(second.select(other, station(B), verify=True)[0])
        flipped = replace(B, optical_to_enu=np.diag([-1., 1., -1.]))
        self.assertFalse(second.select(station(A), replace(station(B), camera=flipped))[0])
        self.assertFalse(second.select(station(A), replace(station(B), camera=A))[0])
        self.assertFalse(second.select(station(A), replace(station(B), box=(10., 10., 95., 95.)))[0])

    def test_tiny_intersection_angles(self):
        for sine, allowed in ((0., False), (.0249, False), (.0251, True)):
            position = [(HIT[2]+1.)*math.tan(math.asin(sine)), 0., -1.]
            cam = replace(B, origin=position)
            scan = _scan(cam)
            value = replace(station(B).value, surface_enu=tuple(scan.points_enu[4]))
            later = station(cam, source=value, scans=(scan,))
            self.assertEqual(second.select(station(A), later)[0], allowed)

    def test_plane_occlusion_and_two_supported_hypotheses(self):
        first, later = station(A), station(B)
        wall = _scan(A, extent=10)
        self.assertFalse(second.select(replace(first, scans=(wall,)), later)[0])
        mask = _scan(A, HIT*.5)
        self.assertFalse(second.select(replace(first, scans=(mask,)), later)[0])
        # Two lateral neighbourhoods can support different ranges. The older
        # image is never sacrificed just because both readings look plausible.
        alternative = np.array([.47, 0., 8.192])
        cloud = _scan(A, alternative)
        both = replace(cloud, points_enu=np.vstack([cloud.points_enu, _scan(A).points_enu]))
        source = replace(VISION, surface_enu=tuple(alternative))
        old = station(A, count=1, source=source, scans=(both,), radius=24)
        self.assertFalse(second.select(old, later, verify=True)[0])

    def test_no_first_box_demands_actual_laser_and_unambiguous_sides(self):
        first = replace(station(A), box=None, votes=())
        later = station(B)
        self.assertEqual(second.select(first, later)[1], "no_first_box_crosschecked")
        self.assertFalse(second.select(first, station(B, count=2))[0])
        self.assertFalse(second.select(replace(first, scans=()), later)[0])
        self.assertFalse(second.select(replace(first, sides=()), later)[0])
        wrong = tuple((cam, first.sides[1-i][1]) for i, (cam, _) in enumerate(first.sides))
        self.assertFalse(second.select(replace(first, sides=wrong), later)[0])
        self.assertFalse(second.select(replace(first, color=np.zeros_like(IMAGE)), later)[0])

    def test_visual_upgrade_requires_measured_reverse_projection_and_real_parallax(self):
        old = station(A, source=VISION, scans=())
        self.assertEqual(second.select(old, station(B), verify=True)[1], "bilateral_correction")
        self.assertFalse(second.select(replace(old, sides=()), station(B), verify=True)[0])
        self.assertFalse(second.select(old, station(B, radius=30), verify=True)[0])
        rgb = replace(station(B), value=replace(VISION, surface_enu=tuple(HIT)))
        self.assertFalse(second.select(old, rgb, verify=True)[0])
