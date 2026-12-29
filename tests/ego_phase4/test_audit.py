"""Synthetic tests for paired attribution and the phase-4 receipt contract."""
import copy
import json
import unittest

from tools.experiments.ego_phase4 import compare, contracts
from tools.experiments.ego_phase3.verify import verify_manifest
from tools.experiments.ego_support import dispatch, ready
from tools.experiments.ego_phase4 import cohort
from tools.experiments.continuous import full
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from tempfile import TemporaryDirectory


def reply(blob, arm="P1", fault=None, strict=False):
    record = dict(reply=json.dumps(blob), experiment=arm+"-v3", invalid=fault)
    if not strict:
        record["require_landmarks"] = False
    before = copy.deepcopy(record)
    info = contracts.comparison(record, {"A"}, arm, strict)
    assert before == record
    return info


def design():
    return [dict(job_id="%s-03" % a, arm=a, episode=3, period=4 if a in cohort.ARMS else 1,
                 prompt="P3" if a.endswith("3") else "P1", name="example", task_m=50,
                 sr=int(a == "L1"), osr=1, spl=.5 if a == "L1" else 0, collision=0, lidar=a == "L1",
                 start_inside=0, reason="stop" if a == "L1" else "planner_exhausted",
                 detail="stop" if a == "L1" else "planner_timeout", planner_end=int(a != "L1"))
            for a in compare.ARMS]


class Contracts(unittest.TestCase):
    base = dict(site="A", target=None, reason="visible")

    def test_only_missing_list(self):
        for strict in (True, False):
            q = reply(self.base, fault="schema" if strict else None, strict=strict)
            self.assertEqual((q["changed"], q["missing"], q["malformed"]), (1, 1, 0))
            self.assertEqual(q["intent_if_relaxed"], "SELECT")

    def test_null_or_scalar_is_not_an_omission(self):
        for invalid in (None, 0, False, "[]", {}):
            q = reply(dict(self.base, landmarks=invalid), fault="schema")
            self.assertEqual((q["changed"], q["missing"], q["malformed"]), (0, 0, 1))

    def test_scores_still_needed(self):
        q = reply(self.base, "P3", "scores")
        self.assertEqual((q["changed"], q["error_changed"]), (0, 1))
        q = reply(dict(self.base, scores={"A": .8}, uncertain=False), "P3")
        self.assertEqual(q["changed"], 1)

    def test_omission_does_not_create_a_site(self):
        q = reply(dict(self.base, site=None), fault="site")
        self.assertFalse(q["changed"])
        self.assertEqual(q["relaxed_error"], "site")

    def test_low_score_is_not_empty_candidate_list(self):
        q = reply(dict(self.base, landmarks=[], scores={"A":.1}, uncertain=False), "P3")
        self.assertEqual((q["max_score"], q["uncertain"], q["source_if_relaxed"]), (.1,False,"low_score"))
        self.assertEqual(q["intent_if_relaxed"], "LOOK")
        self.assertTrue(q["valid_named"])

    def test_motion_requires_more_than_an_issued_visit(self):
        r = dict(sr=0, osr=0, detail="no_site", reason="no_site", issued=1, moved=0, period=4,
                 proposal_calls=1, verifier_calls=0, vlm_calls=1)
        s = dict(verified=0, issued=1, n_choices=1, step="step-001", proposal_calls=1, d0_m=60,
                 score_move=1, model_move=0, geometric_move=0, moved=0, stop=0)
        q = reply(dict(self.base, landmarks=[], scores={"A":.3}, uncertain=True), "P3")
        q.update(step=s["step"], request=1)
        compare.tag(r, [s], [q])
        self.assertEqual((r["rank_motion"],r["no_site_origin"]),(0,"uncertain"))
        s["n_choices"]=0
        compare.tag(r, [s], [q])
        self.assertEqual(r["no_site_origin"], "empty_list")

    def test_legacy_contract_cannot_be_silently_relabelled(self):
        rec = dict(reply=json.dumps(dict(self.base, landmarks=[])), experiment="P1-v3")
        with self.assertRaises((ValueError, AssertionError, RuntimeError)):
            contracts.comparison(rec, {"A"}, "P1", False)

    def test_contract_version_summary_counts_steps_once(self):
        v = reply(self.base)
        records = [dict(v, job_id="L1-03", period=4, episode=3, request=i, success=1,
                        linked=1, action="visit", model_move=1, score_move=0) for i in (1, 1)]
        sums = contracts.breakdown(records)
        self.assertEqual((sums["cases"], sums["successful_cases"], sums["linked"]), (1, 1, 2))


class Pairs(unittest.TestCase):
    def test_preplanning_change_requires_two_observations(self):
        from tools.experiments.ego_phase4.analysis import input_summary
        records = [dict(job_id=k, step="step-000", n_choices=0, action="visit" if v else "look",
                        verified=v, issued=1, approach=v)
                   for k,v in (("P3-03",1),("F3-03",0),("P3-04",1))]
        inputs = {k: dict(proposal=None, verifier=None) for k in ("P3-03","P3-04","F3-03","F3-04")}
        base = dict(phase="new36",base="P3",arm="F3")
        tests = [dict(base,n=2,lost=[3,4])]
        rows = [dict(base,episode=i) for i in (3,4)]
        input_summary(tests,rows,inputs,records)
        self.assertEqual(tests[0]["initial_n"],1)
        self.assertEqual(tests[0]["lost_both_verification_and_success"],[3])
        self.assertEqual(rows[0]["base_first_action"],"approach")
        self.assertEqual(rows[0]["arm_first_action"],"look")
        self.assertIsNone(rows[1]["arm_first_verified"])
        with self.assertRaises(ValueError):
            input_summary(tests,rows,inputs,records+records[:1])

    def test_identity_and_denominator(self):
        compare.validate(design(), [3])
        for change in ({"period": 3}, {"lidar": True}, {"arm": "P3"}, {"episode": 4}, {"sr": 1, "osr": 0}):
            rows = design()
            rows[0].update(change)
            with self.assertRaises((ValueError, AssertionError, RuntimeError)):
                compare.validate(rows, [3])
        for rows in (design()[1:], design()+design()[:1]):
            with self.assertRaises((ValueError, AssertionError, RuntimeError)):
                compare.validate(rows, [3])

    def test_no_p_value_on_mixed_or_historical_comparisons(self):
        for base, treatment in compare.CONTRASTS:
            for s in compare.SPLITS:
                result, pairs = compare.contrast(design(), base, treatment, s, False)
                self.assertEqual("p_exact" in result, (base, treatment, s) == ("F3", "L1", "new36"))
                self.assertEqual(result["n"], 1)
                self.assertEqual(result["wins"], int(treatment == "L1"))
                self.assertEqual(result["wins"] - result["losses"], pairs[0]["sr"])

    @patch.object(full, "read_tasks", return_value=[dict(episode_id=i) for i in range(51)])
    def test_frozen_source(self, _):
        self.assertEqual((dispatch.SHA, ready.SHA), (contracts.SCHEDULER, contracts.ADAPTER))
        with TemporaryDirectory() as folder:
            root = Path(folder)
            spec = full.manifest(SimpleNamespace(phase4=True, out=root, limit=72, execute=False,
                                                  data=root, lidar=False, wallet=root/"wallet.db"))
            verify_manifest(spec, cohort, contracts.FLIGHT)
            spec["jobs"][0]["lidar"] = True
            with self.assertRaises((ValueError, AssertionError, RuntimeError)):
                verify_manifest(spec, cohort, contracts.FLIGHT)
