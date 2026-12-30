"""Shared operator, entirely local synthetic invoices. Network disabled in setUp."""
from contextlib import redirect_stdout
import io
import json
import unittest
from unittest.mock import patch

from tools.outdoor import focus_search
from tests.outdoor import test_relook_operator as local


class Study(unittest.TestCase):
    def setUp(self):
        self.source = local.Operator()
        self.source.setUp()
        self.addCleanup(self.source.doCleanups)
        self.folders = [self.source.packet(i,stable=2 <= i < 8) for i in range(9)]

    def run_local(self, action, *, variant="Q13", **options):
        with patch.multiple(focus_search, COUNT=9,Q2=self.source.roster()), redirect_stdout(io.StringIO()):
            return focus_search.run(self.source.root,self.source.work,action=action,
                                    method=variant,**options)

    def test_invoice_prefix_and_replay(self):
        pin = self.run_local("prepare")
        plan = json.loads((self.source.work/"manifest.json").read_bytes())
        self.assertEqual(plan["method"],"Q13")
        self.assertEqual(len(plan["sources"]),9)
        self.assertEqual(plan["report"]["windows"],6)
        self.assertFalse(self.source.calls)
        with self.assertRaises(ValueError):
            self.run_local("execute",variant="Q12",pin=pin)
        with self.assertRaises(ValueError):
            self.run_local("execute",variant="Q14",pin=pin)
        self.assertFalse(self.source.calls)
        pilot = self.run_local("execute",pin=pin,pilot=True,workers=2)
        self.assertEqual(pilot["requests"],4)
        self.assertEqual(pilot,self.run_local("verify",pin=pin,pilot=True))
        self.assertFalse((self.folders[-1]/"q13.json").exists())
        full = self.run_local("execute",pin=pin,workers=2)
        self.assertEqual(full, self.run_local("verify",pin=pin))
        self.assertEqual(full["requests"],6)
        self.assertEqual(len(self.source.calls),6)
        self.assertTrue(all(job.startswith("Q13-") for job,_ in self.source.calls))
        for folder in self.folders:
            self.assertFalse((folder/"q12.json").exists())
        evidence = self.folders[-1]/"q13.json"
        d = json.loads(evidence.read_bytes())
        d["change"] = "invented"
        evidence.write_text(json.dumps(d),encoding="utf8")
        with self.assertRaises(ValueError):
            self.run_local("verify",pin=pin)
        self.assertEqual(len(self.source.calls),6)

    def test_unknown_debit(self):
        pin = self.run_local("prepare")
        self.source.fail = True
        run = self.run_local("execute",pin=pin)
        self.assertEqual(run["changes"]["incomplete"],3)
        self.assertEqual(len(self.source.calls),3)
        self.assertGreater(run["additional_pending_units"],0)
        self.assertEqual(run,self.run_local("verify",pin=pin))
        self.assertEqual(len(self.source.calls),3)
        for folder in self.folders:
            a,b = [json.loads((folder/f).read_bytes()) for f in ("q13.json","consensus.json")]
            self.assertEqual(a["box"],b["box"])
