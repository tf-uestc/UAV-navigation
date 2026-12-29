import json
import os
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from navigation_core.perception.prompt_decision import prompt, resolve, unpack, validate
from tools.experiments.prompt_decision.common import ARMS, units
from tools.experiments.prompt_decision.runner import run_one, Wallet, bill, RESERVE

OBS = dict(subject="a blue bench", location=[0, 1], candidates=[dict(id="A"), dict(id="B")])
IDS = {"A", "B"}
BASE = dict(site="A", target=None, reason="open view", landmarks=[])
BOX = dict(view=2, box=[11, 22, 33, 44])


class Output(unittest.TestCase):
    def test_only_omitted_landmarks_default_to_empty(self):
        base = dict(site="A", target=None, reason="view")
        for arm, extra in [("P1", {}), ("P2", dict(state="SELECT")),
                           ("P3", dict(scores={"A":.2,"B":.7}, uncertain=False))]:
            obj = dict(base, **extra)
            self.assertIsNone(validate(obj, IDS, arm))
            self.assertEqual(resolve(obj, IDS, arm), resolve(dict(obj, landmarks=[]), IDS, arm))
            self.assertNotIn("landmarks", obj)
            for bad in (None, False, 0, "", {}, "[]"):
                self.assertEqual(validate(dict(obj, landmarks=bad), IDS, arm), "schema")
            for required in base:
                incomplete = {k:v for k,v in obj.items() if k != required}
                self.assertEqual(validate(incomplete, IDS, arm), "schema")
        self.assertEqual(validate({}, IDS, "P1"), "json")
        self.assertEqual(validate(dict(base, reason=None), IDS, "P1"), "schema")
        self.assertEqual(validate(dict(base, target={}), IDS, "P1"), "target")
        self.assertEqual(validate(dict(base, site="C"), IDS, "P1"), "site")
        self.assertEqual(validate(base, set(), "P1"), "empty")
        self.assertEqual(validate(base, IDS, "P2"), "state")
        self.assertEqual(validate(base, IDS, "P3"), "scores")

    def test_avoid_target_leak(self):
        for arm in ARMS:
            for version in ["pilot", "v2", "v3"]:
                ctx = dict(OBS, success=True, ground_truth="SECRET", next_frame="unseen_frame_9F71")
                actual = prompt(ctx, arm, version)
                self.assertNotIn("SECRET", actual)
                self.assertNotIn("unseen_frame_9F71", actual)
                self.assertEqual(actual, prompt(OBS, arm, version))

    def test_null_is_not_no_site(self):
        self.assertEqual(validate(dict(BASE, site=None), IDS, "P1"), "site")
        self.assertEqual(resolve(BASE, IDS, "P1")["intent"], "SELECT")
        self.assertEqual(validate(BASE, set(), "P1"), "empty")
        self.assertEqual(resolve(dict(BASE, site=None), set(), "P1")["intent"], "LOOK")
        self.assertIsNone(resolve(dict(BASE, site="invalid"), IDS, "P1")["site"])

    def test_check_never_stops(self):
        a = dict(BASE, site=None, state="CHECK", target=BOX)
        self.assertEqual(resolve(a, IDS, "P2")["intent"], "CHECK")
        self.assertEqual(resolve(dict(BASE, target=BOX), IDS, "P1")["intent"], "CHECK")
        self.assertEqual(validate(dict(a, target=None), IDS, "P2"), "state")
        self.assertEqual(validate(dict(a, site="B"), IDS, "P2"), "state")
        self.assertEqual(validate(dict(a, state="LOOK"), IDS, "P2"), "state")

    def test_look_not_a_selection(self):
        a = dict(BASE, state="LOOK", site=None)
        self.assertEqual(resolve(a, IDS, "P2")["intent"], "LOOK")
        self.assertEqual(resolve(a, IDS, "P2", look_allowed=False)["intent"], "HALT")
        self.assertEqual(validate(dict(a, state="SELECT"), IDS, "P2"), "site")
        self.assertEqual(validate(dict(a, state="SELECT"), set(), "P2"), "state")

    def test_numeric_scores(self):
        a = dict(BASE, scores=dict(A=.25, B=.75), uncertain=False)
        self.assertEqual(resolve(a, IDS, "P3")["site"], "B")
        self.assertEqual(a["site"], "A")
        self.assertEqual(resolve(dict(a, uncertain=True), IDS, "P3")["intent"], "LOOK")
        self.assertEqual(resolve(dict(a, uncertain=True, target=BOX), IDS, "P3")["intent"], "CHECK")
        for values in [{"A": True, "B": .7}, {"A": -.1, "B": 10}, {"A": .9}, {"A": .2, "B": float("nan")}]:
            self.assertEqual(validate(dict(a, scores=values), IDS, "P3"), "scores")
        self.assertEqual(validate(dict(a, uncertain=1), IDS, "P3"), "scores")
        self.assertEqual(resolve(dict(a, scores=dict(A=.1, B=.3)), IDS, "P3")["intent"], "LOOK")

    def test_malformed(self):
        for raw in ("[{}]", '[{"site":null}]', "!", "null", "3", '{"x": 4'):
            self.assertEqual(validate(unpack(raw), IDS, "P1"), "json")
        for box in [dict(BOX, view=4), dict(BOX, box=[30,30,20,50]),
                    dict(BOX, box=[1,1,True,100]), dict(BOX, box=[1,1,500,1024]), []]:
            self.assertEqual(validate(dict(BASE, target=box), IDS, "P1"), "target")
        self.assertEqual(validate(dict(BASE, site=[]), IDS, "P1"), "site")

    def test_error_specific_feedback(self):
        prompts = {prompt(OBS, "P3", "v2", reason) for reason in
                   ("json", "target", "state", "site", "empty", "schema", "scores")}
        self.assertEqual(len(prompts), 7)


class Mock:
    def __init__(self, answers):
        self.answers = iter(answers)
        self.prompts = []

    def ready(self):
        pass

    def send(self, payload):
        self.prompts.append(json.loads(payload)["messages"][0]["content"][0]["text"])
        r = next(self.answers)
        if isinstance(r, Exception):
            raise r
        class Response:
            status_code = 200

            def json(self):
                return dict(choices=[dict(message=dict(content=json.dumps(r)))],
                            usage=dict(prompt_tokens=100, completion_tokens=9, total_tokens=109))

            def raise_for_status(self):
                pass
        return Response()


class Receipts(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def invoke(self, client, ctx=OBS, cap=10**6):
        return run_one(self.root, "tune", "v2", "00-001", "P1", (ctx, []),
                       Wallet(self.root, cap), client)

    def test_billing(self):
        self.assertEqual(units(dict(prompt_tokens=130, prompt_tokens_details=dict(cached_tokens=50),
                                    completion_tokens=1, total_tokens=131)), 717)
        with self.assertRaises(ValueError):
            units(dict(prompt_tokens=11, completion_tokens=2, total_tokens=8))

    def test_repair_cache(self):
        client = Mock([dict(BASE, site=None), BASE])
        self.assertEqual(self.invoke(client), (2, None))
        self.assertIn("Invalid site", client.prompts[1])
        self.assertEqual(bill(self.root)["calls"], 2)
        self.invoke(client)
        self.assertEqual(len(client.prompts), 2)
        with self.assertRaises(RuntimeError):
            self.invoke(client, dict(OBS, subject="other task"))
        self.assertEqual(len(client.prompts), 2)

    def test_new_receipts_accept_omitted_list_but_old_scores_stay_strict(self):
        from tools.experiments.prompt_decision.evaluate import decision, records
        obj = dict(site="B", target=None, reason="view")
        client = Mock([obj])
        self.assertEqual(self.invoke(client), (1, None))
        self.assertEqual(self.invoke(client), (1, None))
        self.assertEqual(len(client.prompts), 1)

        def replay():
            rec, = records(self.root, None, "tune", "00-001", "P1", IDS)
            return decision("P1", rec, IDS)["intent"]

        self.assertEqual(replay(), "SELECT")
        first = self.root/"receipts/tune/00-001/P1/1.json"
        old = json.loads(first.read_bytes())
        del old["require_landmarks"]
        old["fault"] = "schema"
        first.write_text(json.dumps(old))
        self.assertEqual(replay(), "HALT")

    def test_two_attempts(self):
        client = Mock([{}, {}, BASE])
        self.assertEqual(self.invoke(client), (2, "json"))
        self.assertEqual(len(client.prompts), 2)

    def test_budget(self):
        client = Mock([BASE])
        with self.assertRaises(RuntimeError):
            self.invoke(client, cap=RESERVE-1)
        self.assertFalse(client.prompts)

    def test_windows_reader_lock_does_not_rebill(self):
        client = Mock([BASE])
        original = os.replace
        attempts = []

        def replace(src, dest):
            attempts.append(dest)
            if len(attempts) == 2:
                raise PermissionError("reader")
            return original(src, dest)

        with patch("os.replace", side_effect=replace):
            self.assertEqual(self.invoke(client), (1, None))
        self.assertEqual(len(attempts), 3)
        self.assertEqual(len(client.prompts), 1)
        self.assertEqual(bill(self.root)["pending"], 0)

    def test_transport_not_a_refusal(self):
        client = Mock([TimeoutError(), BASE])
        with self.assertRaises(RuntimeError):
            self.invoke(client)
        self.assertEqual(bill(self.root)["pending"], 1)
        with self.assertRaises(RuntimeError):
            self.invoke(client)
        self.assertEqual(len(client.prompts), 1)
