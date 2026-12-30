"""Offline Q7 accounting and protocol tests. The transport and temporary session are synthetic."""
from contextlib import closing, redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from navigation_core.storage import write_json
from tools.outdoor import grounding as original, q7


def _usage(n=1160, m=20, cached=570):
    return dict(prompt_tokens=n, completion_tokens=m, total_tokens=n+m,
                prompt_tokens_details=dict(cached_tokens=cached), completion_tokens_details=dict(reasoning_tokens=0))


def _valid():
    return dict(id="test-result", model="qwen3-vl-plus-2025-12-19",
                choices=[dict(message=dict(role="assistant", content='{"box":[1,40,399,520]}'),
                              finish_reason="stop")], usage=_usage())


class Sensitivity(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.temp = Path(tmp.name)
        self.sensor = self.temp/"sensor"
        self.work = self.temp/"work"
        self.sensor.mkdir()
        self.token = "inert-synthetic-lease"
        self.provider = Mock()
        self.provider.__enter__ = Mock(return_value=self.provider)
        self.provider.__exit__ = Mock(return_value=False)
        self.provider.post.side_effect = self.send
        self.result = _valid()
        self.status = 200
        for effect in (patch.multiple(original, LOG=self.temp/"test.sqlite", CACHE=self.temp/"old",
                                      STOP=10**12, get=Mock(return_value=self.token)),
                       patch.object(q7, "Q1_D", None),
                       patch.object(q7.requests, "Session", return_value=self.provider)):
            effect.start()
            self.addCleanup(effect.stop)
        self.base = original.StudyWallet(original.LOG)
        self.threads = cv2.getNumThreads()
        cv2.setNumThreads(1)
        self.addCleanup(cv2.setNumThreads, self.threads)

    def seed(self, number, reuse=False):
        code = 0 if reuse else number
        key = "%016x" % number
        folder = self.sensor/key
        folder.mkdir()
        if reuse:
            for path in (self.sensor/("0"*16)).iterdir():
                if path.name != "q7.json":
                    (folder/path.name).write_bytes(path.read_bytes())
            q7.Q1_D = self.pin()
            return folder
        query = "synthetic object "+str(code)
        small = np.random.default_rng(91+code).integers(0, 256, (18, 18, 3), np.uint8)
        bgr = cv2.resize(small, (512, 512))
        (folder/"image.png").write_bytes(cv2.imencode(".png", bgr)[1].tobytes())
        write_json(folder/"sensor.json", dict(query=query))
        pixels = cv2.resize(bgr, (1024, 1024), interpolation=cv2.INTER_CUBIC)
        request = original.payload_for(pixels, query)
        digest = original.envelope(original.API, request)
        line = self.base.reserve(key+"-scale2", "test", 1, digest)
        fee = self.base.finish(line, _usage(), "test-baseline-"+key)
        rec = dict(query=query, digest=digest, model=original.MODEL, request_id="test-baseline-"+key,
                   prompt_sha256=sha256(original.PROMPT.encode()).hexdigest(), box=None,
                   status="not_found", reply='{"box":null}', usage=_usage(), elapsed_s=.8,
                   ledger_id=line, cost_cny=fee)
        write_json(folder/"scale2.json", rec)
        q7.Q1_D = self.pin()
        return folder

    def send(self, url, *, headers, data, allow_redirects, timeout):
        self.assertEqual(url, original.API)
        self.assertFalse(self.provider.trust_env)
        self.assertFalse(allow_redirects)
        self.assertEqual(timeout, (8, 65))
        self.assertEqual(headers["Authorization"], "Bearer "+self.token)
        self.assertEqual(headers["Content-Type"], "application/json")
        self.assertEqual(json.loads(data)["model"], q7.MODEL)
        # A real outbound request could only occur after both limits were
        # checked in one transaction and the exact digest had a durable hold.
        with closing(self.base.connect()) as db:
            hold = db.execute("SELECT status, units FROM spend WHERE digest=?",
                              (sha256(data).hexdigest(),)).fetchone()
        self.assertEqual(hold, ("reserved", 350000))
        body = dict(self.result, id="fixture-"+str(self.provider.post.call_count))
        return Mock(status_code=self.status, content=json.dumps(body).encode())

    def pin(self):
        stream = "".join(sha256(p.read_bytes()).hexdigest()+"  sensor/"+p.parent.name+"/scale2.json\n"
                         for p in sorted(self.sensor.glob("*/scale2.json")))
        return sha256(stream.encode()).hexdigest()

    def run_q7(self, **kw):
        kw.setdefault("q1_sha", self.pin())
        with redirect_stdout(io.StringIO()):
            return q7.run(self.sensor, self.work, **kw)

    def test_full_roster_pilot_and_exact_payload(self):
        folders = [self.seed(i) for i in range(9)]
        dry = self.run_q7(limit=8)
        pin = dry["manifest_sha"]
        self.assertEqual((dry["N"], dry["selected"]), (9, 8))
        with self.assertRaises(ValueError):
            self.run_q7(execute=True, manifest_sha=pin)
        self.assertFalse(self.provider.post.called)
        old = (folders[0]/"scale2.json").read_bytes()
        before = self.base.status()["charged_or_held_cny"]
        pilot = self.run_q7(execute=True, limit=8, manifest_sha=pin)
        self.assertEqual(pilot["N"], 8)
        self.assertEqual(self.run_q7(verify=True, limit=8, manifest_sha=pin), pilot)
        self.assertFalse((folders[-1]/"q7.json").exists())
        result = self.run_q7(execute=True, manifest_sha=pin)
        self.assertEqual(result["billed_units"], 9*(1160*10+20*100))
        self.assertAlmostEqual(self.base.status()["charged_or_held_cny"]-before, result["billed_units"]/1.e7)
        self.assertEqual(self.run_q7(verify=True, manifest_sha=pin), result)
        self.assertEqual(self.provider.post.call_count, 9)
        self.assertEqual(old, (folders[0]/"scale2.json").read_bytes())
        output = q7._read(folders[0]/"q7.json")
        self.assertEqual(output["box"], [1, 40, 399, 520])
        self.assertEqual(output["model"], q7.MODEL)
        self.assertEqual(output["returned_model"], self.result["model"])
        data = (self.work/"requests"/(output["digest"]+".json")).read_bytes()
        expected = json.loads(data)
        self.assertFalse(expected.pop("enable_thinking"))
        expected.update(model=original.MODEL, modalities=["text"], reasoning_effort="none")
        self.assertEqual(original.envelope(original.API, expected), output["q1_digest"])
        self.assertEqual(sha256(data).hexdigest(), output["digest"])
        self.assertEqual(data, self.provider.post.call_args_list[0][1]["data"])
        self.assertTrue(all(self.token.encode() not in f.read_bytes() for f in self.temp.rglob("*.json")))
        ledger = q7.Ledger(self.pin())
        row = ledger.lookup(output["digest"])
        self.assertEqual(row["job"], "Q7-"+self.pin()+"-"+folders[0].name)
        self.assertEqual((row["cached"], row["units"]), (570, 13600))
        with self.assertRaises(RuntimeError):
            ledger.reserve(folders[0].name, output["digest"])
        with self.assertRaises(RuntimeError):
            ledger.reserve(folders[0].name, "f"*64)

    def test_cannot_open_a_second_q7_group(self):
        self.seed(0)
        wrong = "6"*64
        with self.assertRaises(ValueError):
            q7.Ledger(wrong)
        with self.assertRaises(ValueError):
            self.run_q7(q1_sha=wrong)
        ledger = q7.Ledger(self.pin())
        key = "Q7-"+wrong+"-"+"3"*16
        # Even a manually inserted foreign prefix cannot reopen a fresh allowance.
        line = self.base.reserve(key, "test", 1, "e"*64)
        self.base.finish(line, _usage(), "other-batch")
        with self.assertRaises(ValueError):
            ledger.lookup("e"*64)
        with patch.object(q7, "CAP", q7.HOLD):
            self.assertGreater(ledger.total(), 0)
            self.assertIsNone(ledger.reserve("3"*16, "d"*64))
            stop = q7._no_funds(ledger, "d"*64, q7.time.time())
            self.assertEqual(stop["group_units"], ledger.total())
        self.assertFalse(self.provider.post.called)

    def test_refused_parameter_redaction_hold_and_no_remaining_requests(self):
        for i in range(3):
            self.seed(i)
        self.status = 400
        self.result = dict(error=dict(message="enable_thinking unsupported "+self.token))
        pin = self.run_q7(limit=8)["manifest_sha"]
        for _ in range(2):
            with self.assertRaisesRegex(RuntimeError, "stopped without retry"):
                self.run_q7(execute=True, limit=8, manifest_sha=pin)
        self.assertEqual(self.provider.post.call_count, 1)
        self.assertEqual(len(list(self.sensor.glob("*/q7.json"))), 1)
        stop = q7._read(self.work/"blocked.json")
        self.assertTrue(stop["halted"])
        self.assertEqual(stop["pending_units"], 350000)
        self.assertEqual(stop["http"], 400)
        self.assertTrue(all(self.token.encode() not in f.read_bytes() for f in self.temp.rglob("*.json")))

    def test_interruption_before_raw_never_reposts(self):
        self.seed(0)
        pin = self.run_q7()["manifest_sha"]
        with patch.object(q7, "_transport", side_effect=KeyboardInterrupt()), self.assertRaises(KeyboardInterrupt):
            self.run_q7(execute=True, manifest_sha=pin)
        with self.assertRaisesRegex(RuntimeError, "without retry"):
            self.run_q7(execute=True, manifest_sha=pin)
        self.assertFalse(self.provider.post.called)
        self.assertEqual(self.base.status()["unknown"], 1)
        self.assertEqual(q7.Ledger(self.pin()).total(), q7.HOLD)

    def test_interruption_after_raw_settles_once_and_reuses_identical_input(self):
        self.seed(0)
        self.seed(1, reuse=True)
        dry = self.run_q7()
        self.assertEqual(dry["unique"], 1)
        pin = dry["manifest_sha"]
        with patch.object(q7.Ledger, "settle", side_effect=KeyboardInterrupt()), self.assertRaises(KeyboardInterrupt):
            self.run_q7(execute=True, manifest_sha=pin)
        report = self.run_q7(execute=True, manifest_sha=pin)
        self.assertEqual(self.provider.post.call_count, 1)
        self.assertEqual(report["billed_units"], 13600)
        self.assertEqual(report["pending_units"], 0)
        self.assertEqual(report["reused"], 1)

    def test_group_stop_preserves_the_remaining_denominator(self):
        for i in range(3):
            self.seed(i)
        with patch.object(q7, "CAP", q7.HOLD):
            pin = self.run_q7()["manifest_sha"]
            report = self.run_q7(execute=True, manifest_sha=pin)
            self.assertEqual(report["N"], 3)
            self.assertEqual(report["statuses"], {"ok": 1, "budget_incomplete": 2})
            self.assertEqual(self.run_q7(verify=True, manifest_sha=pin), report)
            self.assertEqual(self.provider.post.call_count, 1)

    def test_global_stop_and_foreign_inflight_hold(self):
        self.seed(0)
        ledger = q7.Ledger(self.pin())
        with patch.object(original, "OUTDOOR_CAP", q7.HOLD):
            self.assertIsNone(ledger.reserve("0"*16, "8"*64))
        self.base.reserve("earlier", "pending", 1, "6"*64)
        with self.assertRaisesRegex(RuntimeError, "pending"):
            ledger.reserve("0"*16, "8"*64)
        self.assertFalse(self.provider.post.called)

    def test_wrong_model_reasoning_token_price_and_tampered_input(self):
        self.assertEqual(q7.charge(_usage(32768, 180)), 345680)
        for usage in (_usage(32769), _usage(1010, 181), _usage(3), dict(_usage(), total_tokens=1),
                      dict(_usage(), completion_tokens_details={"reasoning_tokens": 1})):
            with self.assertRaises(ValueError):
                q7.charge(usage)
        with self.assertRaises(ValueError):
            q7._answer(dict(_valid(), model="other"))
        result = _valid()
        result["choices"][0]["message"]["reasoning_content"] = "unexpected"
        with self.assertRaises(ValueError):
            q7._answer(result)
        folder = self.seed(0)
        pin = self.run_q7()["manifest_sha"]
        with self.assertRaises(ValueError):
            self.run_q7(execute=True, manifest_sha="0"*64)
        with self.assertRaises(ValueError):
            self.run_q7(q1_sha="a"*64)
        write_json(folder/"sensor.json", dict(query="changed text"))
        with self.assertRaises(ValueError):
            self.run_q7(execute=True, manifest_sha=pin)
        self.assertFalse(self.provider.post.called)

    def test_ledger_and_raw_response_cannot_be_changed(self):
        folder = self.seed(0)
        pin = self.run_q7()["manifest_sha"]
        self.run_q7(execute=True, manifest_sha=pin)
        out = q7._read(folder/"q7.json")
        path = self.work/"responses"/(out["digest"]+".json")
        body = q7._read(path)
        write_json(path, dict(body, body="{}"))
        with self.assertRaises(ValueError):
            self.run_q7(verify=True, manifest_sha=pin)
        write_json(path, body)
        with closing(self.base.connect()) as db, db:
            db.execute("UPDATE spend SET units=units-1 WHERE id=?", (out["ledger_id"],))
        with self.assertRaises(ValueError):
            self.run_q7(verify=True, manifest_sha=pin)
