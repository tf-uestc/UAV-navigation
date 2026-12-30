"""Q6 geometry and decision tests. Every fixture is synthetic, with no external I/O."""
from dataclasses import replace
import unittest

import cv2
import numpy as np

from navigation_core.outdoor import relook as q
from tools.outdoor.consensus import choose as original_choose


A = [105, 115, 195, 205]
B = [455, 445, 555, 545]


def localized(window, box):
    if box is None:
        return None
    x, y, r, b = window.rect
    l, t, h, end = [(u*.512-origin)*1000/(r-x) for u, origin in zip(box, (x, y, x, y))]
    return [1000-h, t, 1000-l, end] if window.mirror else [l, t, h, end]


def obs(window, box, key, status=None):
    return q.observe(window, dict(box=localized(window, box), ledger_id=key, digest=str(key),
                                 status=status or ("ok" if box else "not_found")))


def scene(sources):
    observations = [obs(w, sources.get(w.name), i+1)
                    for i, w in enumerate(q.ORIGINAL+q.SEARCH)]
    q2 = original_choose([localized(w, sources.get(w.name)) for w in q.ORIGINAL])
    return q2, observations


def reviews(q2, observations, boxes):
    nominees = q.nominate(q2, observations)
    return [[obs(w, b, 100+2*i+j) for j, (w, b) in enumerate(zip(q.contexts(i, n), pair))]
            for i, (n, pair) in enumerate(zip(nominees, boxes))]


class Geometry(unittest.TestCase):
    def test_projection_mirror_crop_and_internal_cut(self):
        for window in q.SEARCH+q.ORIGINAL:
            desc = window.describe()
            p = np.array([[11., 75., 1.], [698., 912., 1.]])
            transform = np.array(desc["to_original"])
            rays = p @ transform.T
            expected = [rays[:, 0].min(), rays[:, 1].min(), rays[:, 0].max(), rays[:, 1].max()]
            actual, _ = window.project([11., 75., 698., 912.])
            np.testing.assert_allclose(actual, expected)
        mirrored = replace(q.SEARCH[0], mirror=True)
        self.assertTrue(mirrored.project([20., 60., 300., 970.])[1])
        self.assertFalse(mirrored.project([21., 60., 999., 970.])[1])
        self.assertEqual(q.SEARCH[4].project([0, 0, 1000, 1000]), ([312.5, 312.5, 687.5, 687.5], True))
        for invalid in ([0, 0, 999, float("nan")], [False, 1, 2, 3], [1, 2, 3], [-1, 2, 3, 4]):
            with self.assertRaises(ValueError):
                q.SEARCH[1].project(invalid)

    def test_neutral_full_coverage_and_fixed_image_processing(self):
        source = np.random.default_rng(552).integers(0, 256, (512, 512, 3), np.uint8)
        before = source.copy()
        cover = np.zeros((512, 512), int)
        for i, w in enumerate(q.SEARCH[:9]):
            x, y = 160*(i % 3), 160*(i//3)
            crop = source[y:y+192, x:x+192]
            actual = w.pixels(source)
            np.testing.assert_array_equal(actual, cv2.resize(crop, (512, 512), interpolation=cv2.INTER_CUBIC))
            cover[y:y+192, x:x+192] += 1
        self.assertGreater(cover.min(), 0)
        lab = cv2.cvtColor(source, cv2.COLOR_BGR2LAB)
        lab[:, :, 0] = cv2.createCLAHE(2., (8, 8)).apply(lab[:, :, 0])
        expected = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)[:, ::-1]
        np.testing.assert_array_equal(expected, q.SEARCH[-1].pixels(source))
        np.testing.assert_array_equal(before, source)
        with self.assertRaises(ValueError):
            q.SEARCH[0].pixels(source[:, :511])

    def test_trigger_and_disjoint_repeated_support(self):
        heads = {"detector.json": A, "scale2.json": A, "tile0.json": A}
        q2, original = scene(heads)
        self.assertEqual(q.trigger(q2, original[:6]), [])
        q2, original = scene(dict(heads, **{"tile1.json": B, "tile2.json": B}))
        self.assertEqual(q.trigger(q2, original[:6]), ["competing_groups"])
        original[4].update(ledger_id=4, digest="4")
        self.assertEqual(q.trigger(q2, original[:6]), [])
        original[4].update(digest="different")
        with self.assertRaises(ValueError):
            q.trigger(q2, original[:6])
        for entries, reason in (({}, "empty"), ({"scale2.json": A}, "few_supporters"),
                                ({"detector.json": B, "scale2.json": A}, "full_disagreement"),
                                ({"scale2.json": [4, 4, 32, 99]}, "short_edge")):
            q2, original = scene(entries)
            self.assertIn(reason, q.trigger(q2, original[:6]))

    def test_context_geometry_across_edges(self):
        for box in (A, B, [1, 1, 65, 55], [960, 949, 1000, 1000]):
            first, second = q.contexts(1, dict(box=box))
            self.assertNotEqual(first.rect, second.rect)
            self.assertTrue(first.contains(box) and second.contains(box))
            self.assertFalse(first.mirror)
            self.assertTrue(second.mirror)
            for window in (first, second):
                np.testing.assert_allclose(window.project(localized(window, box))[0], box)
        # A large target cannot be squeezed into a 384-wide context.
        contexts = q.contexts(0, dict(box=[0, 0, 1000, 1000]))
        self.assertEqual(len(contexts), 1)


class Selection(unittest.TestCase):
    def test_directional_confirmation_and_real_medoid(self):
        q2, items = scene({"detector.json": A, "scale2.json": A, "search4": B, "contrast": B})
        b1, b2 = [451, 440, 551, 540], [449, 439, 549, 539]
        checks = reviews(q2, items, [(None, None), (b1, b2)])
        result = q.choose(q2, items, checks)
        self.assertEqual(result["change"], "replaced")
        np.testing.assert_allclose(result["box"], b1)
        self.assertEqual(result["selected"], "check1_0")
        self.assertEqual(result["evidence"][1]["score"], 2.)
        self.assertEqual(result["evidence"][1]["final_score"], 4.)
        checks = reviews(q2, items, [(A, A), (B, B)])
        conflict = q.choose(q2, items, checks)
        self.assertEqual(conflict["change"], "conflicting_confirmations")
        self.assertEqual(conflict["box"], q2["box"])

    def test_single_search_family_cannot_overrule_two_original_votes(self):
        for name in ("contrast", "search4"):
            q2, items = scene({"detector.json": A, "scale2.json": A, name: B})
            checks = reviews(q2, items, [(None, None), (B, B)])
            self.assertEqual(q.choose(q2, items, checks)["box"], q2["box"])
        q2, items = scene({"search4": B})
        checks = reviews(q2, items, [(B, B)])
        self.assertEqual(q.choose(q2, items, checks)["change"], "recovered")
        checks[0][0].update(ledger_id=checks[0][1]["ledger_id"], digest=checks[0][1]["digest"])
        self.assertIsNone(q.choose(q2, items, checks)["box"])
        checks[0][0].update(ledger_id=items[10]["ledger_id"], digest=items[10]["digest"])
        self.assertIsNone(q.choose(q2, items, checks)["box"])

    def test_only_explicit_null_pair_can_withdraw_a_lone_box(self):
        q2, items = scene({"scale2.json": A})
        checks = reviews(q2, items, [(None, None)])
        self.assertEqual(q.choose(q2, items, checks)["change"], "withdrawn")
        for status in ("bad_json", "bad_schema", "bad_box"):
            checks[0][1]["status"] = status
            self.assertEqual(q.choose(q2, items, checks)["box"], q2["box"])
        checks = reviews(q2, items, [(None, A)])
        self.assertEqual(q.choose(q2, items, checks)["box"], q2["box"])
        checks[0][1]["cut"] = True
        self.assertEqual(q.choose(q2, items, checks)["box"], q2["box"])
        q2, items = scene({"scale2.json": A, "search0": A})
        checks = reviews(q2, items, [(None, None)])
        self.assertEqual(q.choose(q2, items, checks)["box"], q2["box"])

    def test_incomplete_nonoverlap_and_unverified_proposals(self):
        q2, items = scene({})
        self.assertIsNone(q.choose(q2, items, [])["box"])
        with self.assertRaises(ValueError):
            q.choose(q2, items[:-1], [])
        q2, items = scene({"search4": B})
        checks = reviews(q2, items, [(B, None)])
        self.assertIsNone(q.choose(q2, items, checks)["box"])
        with self.assertRaises(ValueError):
            q.choose(q2, items, [checks[0][::-1]])
        checks = reviews(q2, items, [([425, 445, 525, 545], [485, 445, 585, 545])])
        self.assertIsNone(q.choose(q2, items, checks)["box"])
        # Distinct candidates require a direct overlap, never chained support.
        self.assertTrue(q.overlap(B, [425, 445, 525, 545]) > .35)
        self.assertTrue(q.overlap(B, [485, 445, 585, 545]) > .35)
