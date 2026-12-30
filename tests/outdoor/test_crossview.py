"""Geometric consistency only. All station pairs in this file are synthetic."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from navigation_core.outdoor import crossview as q, second
from navigation_core.outdoor.contracts import Estimate
from tests.outdoor.test_second import A, B, HIT, OLD, IMAGE, EMPTY, VISION, _box


def station(cam, boxes, box, value, start, cut=()):
    votes = tuple(second.Vote(b, "test-"+str(j+start), j+start, j < 2, j in cut)
                  for j, b in enumerate(boxes+[None]*(6-len(boxes))))
    return second.Station(cam, (), box, value, votes, IMAGE, ())


def example():
    point = HIT + [1., 0., 0.]
    good = Estimate(tuple(point), None, "rgb_sgbm", .55, 70, "bilateral")
    a = _box(A, point)
    b = _box(B, point)
    wrong = _box(A, OLD)
    one = station(A, [wrong,a], wrong, VISION, 1)
    two = station(B, [b,b,b], b, good, 10)
    return one, two, good, a, b


class TwoStation(unittest.TestCase):
    def test_unique_pair_is_real_proposal(self):
        one, two, good, a, _ = example()
        with patch.object(q.dense, "estimate", return_value=good) as run:
            switched, box, value, label, log = q.select(one, two)
            self.assertFalse(switched)
            self.assertEqual(label, "paired_original_vote")
            self.assertEqual(box, a)
            self.assertIs(value, good)
            self.assertEqual(len(log["links"]), 1)
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args[0][0].box, a)

    def test_protected_gate_never_touches_other_station(self):
        one, two, _, a, _ = example()
        self.assertEqual(q.eligible(two), "")
        self.assertEqual(q.select(two, object())[3], "protected")
        self.assertEqual(q.select(one, None)[3], "not_requested")
        self.assertEqual(q.select(replace(one, value=EMPTY), None)[2], EMPTY)
        no_alternative = station(A, [a,a], a, VISION, 1)
        self.assertEqual(q.eligible(no_alternative), "")

    def test_partial_or_duplicate_votes(self):
        one, two, _, a, b = example()
        partial = station(A, [one.box,None,a], one.box, one.value, 1, (2,))
        self.assertEqual(len(q.candidates(partial)), 1)
        self.assertEqual(q.select(partial, two)[3], "no_rival")
        with self.assertRaises(ValueError):
            q.candidates(replace(partial, box=a))
        with self.assertRaises(ValueError):
            q.candidates(replace(one, votes=one.votes[:5]))
        with self.assertRaises(ValueError):
            q.select(one, replace(two, votes=one.votes))
        with self.assertRaises(ValueError):
            q.candidates(station(A, [(-1,0,1,2)], None, EMPTY, 3))
        with self.assertRaises(ValueError):
            q.candidates(replace(one, votes=one.votes[:-1]+(one.votes[2],)))
        with self.assertRaises(ValueError):
            q.select(one, replace(two, camera=A))
        self.assertEqual(q.candidates(station(A, [a,b], a, VISION, 1))[0].box, a)

    def test_wrong_depth_or_different_position(self):
        one, two, good, _, _ = example()
        for pos in (OLD, [-1.,0.,4.096], [1.,0.,-1.]):
            with patch.object(q.dense, "estimate", return_value=replace(good, surface_enu=pos)):
                self.assertEqual(q.select(one, two)[3], "unsupported")
        with patch.object(q.dense, "estimate", return_value=EMPTY):
            self.assertEqual(q.select(one, two)[3], "unsupported")
        with patch.object(q.dense, "estimate", return_value=good):
            other = replace(two, camera=replace(B, origin=[0.,0.,.30]))
            self.assertEqual(q.select(one, other)[3], "unsupported")

    def test_never_replace_two_supported_instances(self):
        one, two, good, a, b = example()
        right_old = _box(B, OLD)
        two = station(B, [b,right_old,b,right_old,b,right_old], b, good, 10)
        def original(view, *_):
            return VISION if view.box == right_old else good
        with patch.object(q.dense, "estimate", side_effect=original):
            result = q.select(one, two)
            self.assertEqual(result[3], "ambiguous")
            self.assertEqual(len(result[4]["links"]), 2)
            self.assertEqual(result[2], one.value)
        weak = station(B, [b,b], b, good, 10)
        with patch.object(q.dense, "estimate", return_value=good):
            self.assertNotEqual(q.select(one, weak)[3], "paired_original_vote")

    def test_never_average_or_accept_unilateral(self):
        one, two, good, _, _ = example()
        silent = station(B, [], None, EMPTY, 10)
        with patch.object(q.dense, "estimate", return_value=good) as run:
            self.assertEqual(q.select(one, silent)[2], one.value)
            run.assert_not_called()
        self.assertEqual(q.select(replace(one, value=EMPTY), silent)[2], EMPTY)
