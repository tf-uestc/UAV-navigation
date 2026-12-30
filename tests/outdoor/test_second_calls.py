"""Single-case wallet fixtures. No real credential, simulation or transport."""
from contextlib import redirect_stdout
import io
import unittest
from unittest.mock import patch

from tests.outdoor import test_f6 as fixtures
from tools.outdoor import f6, second_calls as calls
from navigation_core.storage import write_json


class PairedRequests(unittest.TestCase):
    def setUp(self):
        self.fx = fixtures.Integration()
        self.fx.setUp()
        self.addCleanup(self.fx.doCleanups)
        self.out = self.fx.work.parent/"f8"
        self.pin = self.invoke()

    def invoke(self, **opts):
        with redirect_stdout(io.StringIO()):
            return calls.run(self.fx.env, self.out, 1, self.fx.h.roster(), **opts)

    def test_five_only_no_repurchase(self):
        self.assertFalse(self.fx.h.calls)
        raw = self.fx.second/"detector.json"
        before = raw.read_bytes()
        trial = self.invoke(manifest_sha=self.pin, execute=True, workers=2, pilot=True)
        whole = self.invoke(manifest_sha=self.pin, execute=True)
        self.assertEqual(whole, trial)
        self.assertEqual(whole, self.invoke(manifest_sha=self.pin, verify=True))
        self.assertEqual(whole["unique_bills"], 6)
        self.assertEqual(whole["attempts"], {"billed": 5})
        self.assertEqual(before, raw.read_bytes())
        self.assertEqual(len(self.fx.h.calls), 5)
        self.assertGreater(whole["gross_units"], whole["new_or_held_units"])

    def test_f6_receipt_reuse_and_byte_binding(self):
        p = self.fx.run_pipeline()
        with patch.object(f6.recovery, "recover", side_effect=fixtures._observed):
            self.fx.run_pipeline(execute=True, manifest_sha=p["manifest_sha"])
        whole = self.invoke(manifest_sha=self.pin, execute=True)
        self.assertEqual(len(self.fx.h.calls), 5)
        self.assertEqual(whole["new_or_held_units"], 0)
        self.assertEqual(whole["attempts"], {"reused": 5})
        self.assertEqual(whole["complete"], 1)
        self.assertEqual(self.invoke(manifest_sha=self.pin, verify=True), whole)
        ticket = self.fx.second/"tile3.json"
        write_json(ticket, dict(f6._load(ticket), ledger_id=0))
        with self.assertRaises(ValueError):
            self.invoke(manifest_sha=self.pin, verify=True)
        self.assertEqual(len(self.fx.h.calls), 5)

    def test_unbound_input_before_billing(self):
        with self.assertRaises(ValueError):
            self.invoke(manifest_sha="c"*64, execute=True)
        with self.assertRaises(ValueError):
            calls.run(self.fx.env, self.out, 10, self.fx.h.roster())
        ask = self.fx.env.asks/(self.fx.key+".json")
        write_json(ask, dict(f6._load(ask), input="xxx"))
        with self.assertRaises(ValueError):
            self.invoke(manifest_sha=self.pin, execute=True)
        self.assertFalse(self.fx.h.calls)

    def test_capped_keeps_rejection_without_inventing_votes(self):
        with patch.object(f6, "CAP", 1):
            pin = calls.run(self.fx.env, self.out.parent/"stop", 1, self.fx.h.roster())
            report = calls.run(self.fx.env, self.out.parent/"stop", 1, self.fx.h.roster(),
                               execute=True, manifest_sha=pin)
        self.assertFalse(self.fx.h.calls)
        self.assertEqual(report["missing"], [self.fx.key])
        self.assertFalse((self.fx.second/"consensus.json").exists())
