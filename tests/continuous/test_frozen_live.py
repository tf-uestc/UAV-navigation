import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.continuous import Decisions
from navigation_core.exploration.adaptive import allow_recovery
from navigation_core.perception.proposal import observe


class Treatment(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        self.sites = [dict(id=k, x=x, y=0, bearing=0, path_m=x, gain=5, private=888) for x,k in enumerate("AB", 1)]
        self.view = dict(task=dict(subject="bird", landmark=None), origin=[1,2,3,0],
                         frames=[dict(id="view%d"%i, pose=[0]*4, direction=str(i)) for i in range(4)])
        (self.folder/"views.json").write_text(json.dumps(self.view))
        self.prompts = []
        self.base = dict(site="B", target=None, reason="", landmarks=[], rejected=True)

    def invoke(self, arm, replies, verify=None):
        def post(url, **kw):
            text = kw["json"]["messages"][0]["content"][0]["text"]
            self.assertNotIn("888", text)
            self.prompts.append(text)
            response = dict(choices=[dict(message=dict(content=json.dumps(replies.pop(0))))])
            return SimpleNamespace(status_code=200, raise_for_status=lambda: None, json=lambda:response)
        with patch.dict(os.environ, VLM_API_KEY="offline", VLM_MODEL="test"), \
            patch("cv2.imread", return_value=np.zeros((8, 8, 3), np.uint8)), \
            patch("navigation_core.perception.proposal.project", return_value=None):
            return observe(self.folder, "bird", self.sites, [], "A",
                           SimpleNamespace(post=post, verify=lambda *a,**k:verify), arm)[0]

    def test_fault_specific_and_untrusted_extra_fields(self):
        d = self.invoke("P1-v3", [dict(self.base,site=None),self.base])
        self.assertIn("Invalid site", self.prompts[1])
        self.assertNotIn("rejected", d)
        self.assertEqual(d["site"], "B")

    def test_omitted_landmarks_one_call_preserves_raw_receipt(self):
        answer = dict(site="B", target=None, reason="clear", rejected=True)
        d = self.invoke("P1-v3", [answer])
        self.assertEqual((d["site"], d["landmarks"]), ("B", []))
        self.assertNotIn("rejected", d)
        receipt = json.loads((self.folder/"cloud-1.json").read_bytes())
        self.assertEqual(json.loads(receipt["reply"]), answer)
        self.assertNotIn("invalid", receipt)
        self.assertFalse((self.folder/"cloud-2.json").exists())
        self.assertEqual(len(self.prompts), 1)
        self.assertEqual(self.invoke("P1-v3", []), d)
        self.assertEqual(len(self.prompts), 1)

    def test_legacy_proposal_defaults_only_an_omitted_list(self):
        d = self.invoke("legacy", [dict(site="B", target=None, reason="clear")])
        self.assertEqual((d["site"], d["landmarks"]), ("B", []))
        self.assertEqual(len(self.prompts), 1)

    def test_pre_change_cache_keeps_strict_retry(self):
        bad = dict(site="B", target=None, reason="shore")
        self.invoke("P1-v3", [bad])
        path = self.folder/"cloud-1.json"
        rec = json.loads(path.read_bytes())
        del rec["require_landmarks"]
        rec["invalid"] = "schema"
        path.write_text(json.dumps(rec))
        original = path.read_bytes()
        d = self.invoke("P1-v3", [dict(self.base,site="A")])
        self.assertEqual(d["site"], "A")
        self.assertIn("Repair the last response", self.prompts[-1])
        self.assertEqual(path.read_bytes(), original)

    def test_omitted_landmarks_preserves_check_and_score_backup(self):
        answer = dict(site="B", reason="candidate", target=dict(view=2, box=[1,2,30,40]),
                      scores={"A":.9, "B":.4}, uncertain=False)
        d = self.invoke("P3-v3", [answer])
        self.assertEqual(d["landmarks"], [])
        self.assertEqual((d["proposal"]["intent"], d["backup"]["intent"], d["site"]),
                         ("CHECK", "SELECT", "A"))
        self.assertEqual(len(self.prompts), 1)

    def test_null_still_retries_and_keeps_supplied_list(self):
        marks = [dict(label="tree", view=0, box=[10,20,30,40])]
        d = self.invoke("P1-v3", [dict(self.base, landmarks=None), dict(self.base, landmarks=marks)])
        self.assertEqual(d["landmarks"], marks)
        self.assertEqual(json.loads((self.folder/"cloud-1.json").read_bytes())["invalid"], "schema")
        self.assertEqual(len(self.prompts), 2)

    def test_missing_landmarks_does_not_hide_two_invalid_selections(self):
        bad = dict(site=None, target=None, reason="unknown")
        with self.assertRaises(RuntimeError) as err:
            self.invoke("P1-v3", [bad, bad])
        self.assertIn("Invalid site", self.prompts[1])
        self.assertTrue(allow_recovery(self.folder, err.exception))

    def test_abstention_never_coerced(self):
        self.sites = self.sites[:1]
        with self.assertRaises(RuntimeError) as err:
            self.invoke("P1-v3", [dict(self.base,site=None)]*2)
        self.assertTrue(allow_recovery(self.folder, err.exception))

    def test_rank_is_independent(self):
        d = self.invoke("P3-v3", [dict(self.base,scores={"A":.8,"B":.5},uncertain=False)])
        self.assertEqual((d["site"], d["model_site"]), ("A","B"))

    def test_check_backup(self):
        d = self.invoke("P3-v3", [dict(self.base, scores={"A":.2,"B":.3},uncertain=False,
                                        target=dict(view=1,box=[1,2,3,4]))])
        self.assertEqual((d["proposal"]["intent"], d["backup"]["intent"]), ("CHECK","LOOK"))
        self.assertIsNone(d["site"])

    def test_no_visit_on_uncertainty(self):
        d = self.invoke("P3-v3", [dict(self.base,scores={"A":.9,"B":.1},uncertain=True)])
        s = Decisions("B0", "P3-v3", object(), "bird", SimpleNamespace(used=2, limit=10))
        self.assertEqual(s.resolve([0]*4, None, self.sites, d, None)["action"]["kind"], "look")
        s.policy.history.append(self.folder)
        self.assertEqual(s.resolve([0]*4, None, self.sites, d, None)["action"]["kind"], "halt")
