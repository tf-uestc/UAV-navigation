"""No flight data or scores. Exact synthetic beams, depth and backgrounds."""
import json
from dataclasses import replace
import unittest

import numpy as np

from tests.outdoor.test_relief import (BODY, EMPTY, NATIVE, SCALE, STAMP, U, V,
                                       VIEW, laser, packet, plane, roof, samples)
from navigation_core.outdoor.near_pair import supplement
from tools.outdoor.infer import _relief_controls


def run(view, d):
    proof = {}
    result = supplement(EMPTY, view, None if d is None else packet(d), evidence=proof)
    json.dumps(proof, allow_nan=False)
    if result.surface_enu is not None:
        assert tuple(view.scans[-1].points_enu[proof["selected_row"]]) == result.surface_enu
        assert result.source == "lidar"
        assert len(proof["agree"]) == result.support
    return result, proof


class Pairs(unittest.TestCase):
    def test_measured_point_and_protected_baseline(self):
        for d in [roof(), plane(), roof(40.)]:
            view = laser(samples(d))
            value, proof = run(view, d)
            self.assertIsNotNone(value.surface_enu, proof)
            self.assertGreaterEqual(value.support, 8)
            self.assertIs(supplement(value, None, None), value)
            for i in [0,1]:
                mirror = np.flip(d, axis=i)
                reflected = run(laser(samples(mirror)), mirror)[0]
                self.assertIsNotNone(reflected.surface_enu)
                self.assertLess(abs(value.range_m(NATIVE)-reflected.range_m(NATIVE)), .12)

    def test_absent_stale_wrong_or_misaligned_observations(self):
        d = roof()
        view = laser(samples(d))
        self.assertIs(run(view, None)[0], EMPTY)
        self.assertIs(run(VIEW, d)[0], EMPTY)
        self.assertIs(run(laser(samples(d),age=201_000_000), d)[0], EMPTY)
        with self.assertRaises(ValueError):
            laser(samples(d), age=-1)
        for camera in (replace(NATIVE, stamp_ns=STAMP-30_000_000),
                       replace(NATIVE, origin=NATIVE.origin+.02), replace(NATIVE, name="different")):
            self.assertIs(supplement(EMPTY, view, replace(packet(d), camera=camera)), EMPTY)
        for z in [np.full_like(d,np.nan), np.zeros_like(d), d+.75, np.full_like(d,1.4),
                  np.full_like(d,1.4)+np.random.default_rng(0).normal(0.,.00025,d.shape)]:
            self.assertIs(run(view,z)[0], EMPTY)

    def test_far_values_never_admit_or_modify_a_candidate(self):
        d = roof(8.)
        view = laser(samples(d))
        value, proof = run(view, d)
        self.assertIsNotNone(value.surface_enu)
        for x in [np.nan, np.inf, 99., .1, 3.01]:
            test = np.where(d>3, x, d)
            self.assertEqual(run(view,test),(value,proof))
        controls = _relief_controls(view, EMPTY, EMPTY, value, packet(d), view.camera, "F9")
        self.assertEqual(len(controls), 11)
        self.assertFalse(controls["keep_near"]["changed_vs_actual"])
        self.assertFalse(controls["shift_all"]["changed_vs_base"])

    def test_spatial_spread_and_duplicate_beams(self):
        d = roof()
        for track in (samples(d,y=(120,123)),samples(d,x=(114,132),y=(120,133))):
            self.assertIs(run(laser(track*50), d)[0], EMPTY)
        a, b = run(laser(samples(d)), d), run(laser(samples(d)*4), d)
        self.assertEqual(a[0],b[0])
        self.assertEqual(a[1]["beam_count"],b[1]["beam_count"])

    def test_occlusion_and_multi_level_disagreement(self):
        d = roof()
        base = samples(d)
        for offset in (-.32, .72):
            data = [(x, y, r+offset if i%2 else r) for i,(x,y,r) in enumerate(base)]
            # Co-located test origins make the crossing unambiguous.
            self.assertIs(run(laser(data,offset=(0.,0.,0.)), d)[0], EMPTY)
        two = plane()
        two[80:176,128:176] = (1.92*SCALE)[80:176,128:176]
        self.assertIs(run(laser(samples(two)), two)[0], EMPTY)
        grid = roof()
        grid[(U//2+V//2)%2==0] += .48
        self.assertIs(run(laser(samples(grid)),grid)[0],EMPTY)

    def test_ground_wall_edges_and_clipped_background(self):
        fence = np.full_like(SCALE,9.)
        fence[100:151,124:132] = roof()[100:151,124:132]
        for d in (1.6*SCALE, 1.5*SCALE/(1.+.003*(U-125)+.002*(V-125)), plane(10.), fence,
                  2.92*SCALE, np.minimum(plane(10.),3.)):
            self.assertIs(run(laser(samples(d)), d)[0], EMPTY)

    def test_bridge_lost_after_erosion_cannot_join_two_depths(self):
        for thickness in (0,1,2):
            d = plane()
            d[99:157,133:166] = (1.64*SCALE)[99:157,133:166]
            d[99:157,125:133] = 9.
            strip = np.s_[126:126+thickness,125:133]
            d[strip] = np.linspace(1.37,1.61,8)[None,:]*SCALE[strip]
            for image in (d, d[:,::-1], d[::-1,:], d.T):
                captured, proof = run(laser(samples(image)),image)
                self.assertIs(captured, EMPTY, proof)

    def test_offset_and_subpixel_registration(self):
        d = roof()
        points = samples(d,x=(99,156),y=(108,156))
        xyz = [(x+.22,y-.27,value) for x,y,value in points]
        value, _ = run(laser(xyz,offset=(.07,.02,-.2)),d)
        self.assertIsNotNone(value.surface_enu)
        wrong = np.roll(d,37,axis=1)
        self.assertIs(run(laser(xyz,offset=(0.,0.,0.)),wrong)[0],EMPTY)
