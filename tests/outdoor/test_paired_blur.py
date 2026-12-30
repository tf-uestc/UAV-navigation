"""Local evidence perturbations. No socket, evaluation, simulator or API."""
from dataclasses import replace
import unittest

import cv2
import numpy as np

from navigation_core.outdoor import paired_blur as pb
from tests.outdoor.test_focus import A, B, WHITE, cases, obs


def packet(old, responses=()):
    q, v, _, _ = cases(old)
    d, w = pb.plan(q,v,WHITE)
    fresh = [obs(z,b,i+7) for i,(z,b) in enumerate(zip(w,responses))]
    return q,v,fresh,d


def result(old,responses):
    return pb.decide(*packet(old,responses))


class Blur(unittest.TestCase):
    def test_opacity_pixel_center_and_pair(self):
        a = pb.opacity([100,100,200,200])
        self.assertEqual(a[70,70],256)
        self.assertEqual(a[120,120],0)
        self.assertEqual(a[50,50],256)
        self.assertGreater(a[45,48],0)
        self.assertEqual(a[45,45],a[100,45])
        raw = np.random.default_rng(314).integers(0,256,(512,512,3),np.uint8)
        q,v,_,_ = cases([A])
        d,w = pb.plan(q,v,raw)
        self.assertEqual(len(w),2)
        self.assertEqual(w[0].describe()["region"],d["targets"][0]["box"])
        self.assertEqual(w[0].project(A),(A,False))
        self.assertNotEqual(w[0].describe(),w[1].describe())
        p,n = [z.pixels(raw) for z in w]
        blurred = cv2.GaussianBlur(raw,(49,49),8.,borderType=cv2.BORDER_REFLECT_101)
        expected = [cv2.resize(x,(1024,1024),interpolation=cv2.INTER_CUBIC)
                    for x in (raw,blurred)]
        for image, (inside,outside) in [(p,expected),(n,expected[::-1])]:
            np.testing.assert_array_equal(image[140:174,130:171],inside[140:174,130:171])
            np.testing.assert_array_equal(image[:40],outside[:40])
        with self.assertRaises(ValueError):
            replace(w[0],mirror=True).pixels(raw)
        with self.assertRaises(ValueError):
            pb.plan(q,v,raw[:,:,0])

    def test_recover_only_actual_raw_box(self):
        q,v,f,d = packet([None,None,A],[A,None])
        self.assertIsNone(q["box"])
        r = pb.decide(q,v,f,d)
        self.assertEqual(r["box"],v[2]["box"])
        self.assertNotEqual(r["box"],f[0]["box"])
        self.assertEqual(r["change"],"recovered")
        self.assertIsNone(result([None,None,A],[A,A])["box"])
        self.assertIsNone(result([None,None,A],[B,None])["box"])
        self.assertEqual(result([],[])["change"],"none")

    def test_ambiguity_no_change(self):
        self.assertEqual(result([A,A,A],[])["change"],"protected")
        self.assertEqual(result([A,A,B,B],[])["change"],"multiple")
        # Consensus ranks scale2 (B) first. The reciprocal response confirms both.
        self.assertEqual(result([A,B],[B,A,A,B])["change"],"conflict")
        self.assertEqual(result([A,B],[A,B,B,A])["change"],"unresolved")
        self.assertEqual(result([A,B],[B,B,A,None])["box"],B)
        self.assertEqual(result([A,B],[None,None,A,None])["box"],A)
        self.assertEqual(result([A,B],[B,None,A,None])["box"],B)
        self.assertEqual(result([A,B],[A,A,A,None])["box"],A)
        self.assertEqual(result([A,B],[A,None,B,None])["box"],B)

    def test_protected_double_support_and_denial(self):
        self.assertEqual(result([A,A,B],[None,None,B,None])["box"],A)
        self.assertEqual(result([A],[None,None])["change"],"withdrawn")
        self.assertEqual(result([A],[A,None])["change"],"confirmed")
        self.assertEqual(result([A],[A,A])["box"],A)
        self.assertEqual(result([A],[None,A])["box"],A)
        self.assertEqual(result([[0,0,7,8]],[])["change"],"scale")
        self.assertEqual(result([[0,1,790,900]],[])["change"],"scale")

    def test_changed_identity_and_ledger_reuse(self):
        q,v,f,d = packet([A],[None,None])
        self.assertEqual(pb.decide(q,v,[f[0],dict(f[1],status="bad_box")],d)["box"],A)
        self.assertEqual(pb.decide(q,v,[f[0],dict(f[1],ledger_id=7,digest="7")],d)["box"],A)
        with self.assertRaises(ValueError):
            pb.decide(q,v,[f[0],dict(f[1],digest="7")],d)
        with self.assertRaises(ValueError):
            pb.decide(q,v,f[::-1],d)
        with self.assertRaises(ValueError):
            pb.decide(q,v,f,dict(d,targets=[]))
        with self.assertRaises(ValueError):
            pb.decide(q,v,f[:1],d)
        with self.assertRaises(ValueError):
            pb.decide(dict(q,box=B),v,f,d)

    def test_cut_and_edge_cases(self):
        c = [24,220,112,331]
        self.assertEqual(result([A,B,c],[])["change"],"too_many")
        # The proposal hits a cut edge inside the original frame.
        self.assertEqual(result([None,None,[530,240,656,366]],[])["change"],"none")
