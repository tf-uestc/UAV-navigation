"""Offline tests for the three-layer verifier receiver (dependency-free).

Covers layer-1 salvage, layer-3 strict validation, the format-only nature of the
feedback errors, and replays the 22 real rejected rounds (44 receipts) captured
from the frozen fd4526b batch as fixtures.
"""
import json
import os
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "phase2"))
from receiver import normalize_reply, validate_decoded

FIX = Path(__file__).with_name("fixtures_verifier_failures.json")


class NormalizeTests(unittest.TestCase):
    def test_fenced(self):
        self.assertEqual(normalize_reply('```json\n{"target": null}\n```'), {"target": None})

    def test_prose_wrapped(self):
        self.assertEqual(normalize_reply('Here is the result: {"target": null} hope it helps'),
                         {"target": None})

    def test_single_element_array_unwrap(self):
        self.assertEqual(normalize_reply('[{"target": null}]'), {"target": None})

    def test_multi_array_not_unwrapped(self):
        self.assertIsInstance(normalize_reply('[{"a":1},{"a":2}]'), list)

    def test_non_string_raises(self):
        with self.assertRaises(ValueError):
            normalize_reply(None)


class ValidateTests(unittest.TestCase):
    def setUp(self):
        os.environ["PHASE2_POLICY"] = "B"

    def tearDown(self):
        os.environ.pop("PHASE2_POLICY", None)

    def good(self):
        return dict(target={"view": 3, "box": [10, 20, 300, 400]}, reference=None,
                    needs_reference=False, relation=False, color="red",
                    evidence="red backpack on table", status="confirmed")

    def test_accepts_good_interaction(self):
        d = validate_decoded(self.good(), 8, ("B", None), False)
        self.assertEqual(d["target"]["view"], 3)

    def test_target_string_rejected(self):
        d = self.good(); d["target"] = "红色背包"
        with self.assertRaises(ValueError) as ctx:
            validate_decoded(d, 8, ("B", None), False)
        self.assertIn("target must be an object", str(ctx.exception))

    def test_target_list_rejected(self):
        d = self.good(); d["target"] = [{"view": 1, "box": [0, 0, 1, 1]}]
        with self.assertRaises(ValueError):
            validate_decoded(d, 8, ("B", None), False)

    def test_missing_target_rejected(self):
        d = self.good(); del d["target"]
        with self.assertRaises(ValueError) as ctx:
            validate_decoded(d, 8, ("B", None), False)
        self.assertIn("missing required key: target", str(ctx.exception))

    def test_root_array_rejected(self):
        with self.assertRaises(ValueError) as ctx:
            validate_decoded([self.good(), self.good()], 8, ("B", None), False)
        self.assertIn("array of length 2", str(ctx.exception))

    def test_bad_box_rejected(self):
        d = self.good(); d["target"]["box"] = [300, 20, 10, 400]
        with self.assertRaises(ValueError):
            validate_decoded(d, 8, ("B", None), False)

    def test_bad_view_rejected(self):
        d = self.good(); d["target"]["view"] = 9
        with self.assertRaises(ValueError):
            validate_decoded(d, 8, ("B", None), False)

    def test_missing_status_rejected(self):
        d = self.good(); del d["status"]
        with self.assertRaises(ValueError):
            validate_decoded(d, 8, ("B", None), False)

    def test_D_requires_next_prompt(self):
        d = self.good()
        with self.assertRaises(ValueError):
            validate_decoded(d, 8, ("D", "p"), False)
        d["next_prompt"] = "check strap"
        validate_decoded(d, 8, ("D", "p"), False)

    def test_baseline_A_no_status_needed(self):
        d = dict(target={"view": 3, "box": [10, 20, 300, 400]}, reference=None,
                 needs_reference=False, relation=False)
        validate_decoded(d, 8, None, False)

    def test_errors_are_format_only(self):
        d = self.good(); d["target"] = "红色背包"
        try:
            validate_decoded(d, 8, ("B", None), False)
            self.fail("expected rejection")
        except ValueError as e:
            self.assertNotIn("红色", str(e))
            self.assertNotIn("red", str(e))


class RealFailureFixtures(unittest.TestCase):
    def test_all_rejected_round_replies_still_rejected(self):
        fixtures = json.loads(FIX.read_text(encoding="utf-8"))
        self.assertGreaterEqual(len(fixtures), 40)
        os.environ["PHASE2_POLICY"] = "B"
        try:
            for f in fixtures:
                inter = (f["policy"], None) if f["policy"] != "A" else None
                with self.subTest(order=f["order"], shape=f["shape"]):
                    try:
                        d = normalize_reply(f["reply"])
                    except ValueError:
                        continue  # unparseable -> repair path
                    with self.assertRaises(ValueError):
                        validate_decoded(d, 8, inter, False)
        finally:
            os.environ.pop("PHASE2_POLICY", None)


if __name__ == "__main__":
    unittest.main()