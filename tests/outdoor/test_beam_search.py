"""Anonymous synthetic sensors and an isolated wallet, with all transport disabled."""
from contextlib import redirect_stdout
import io
import json
import unittest
from unittest.mock import patch

from tools.outdoor import beam_search as cmd
if __package__:
    from . import test_relook_operator as setup
    from .test_proposals import CAM, site
else:
    import test_relook_operator as setup
    from test_proposals import CAM, site


class TestBeamJob(unittest.TestCase):
    setUp = setup.Operator.setUp
    roster = setup.Operator.roster
    packet = setup.Operator.packet
    bill = setup.Operator.bill
    synthetic_detect = setup.Operator.synthetic_detect

    def prepared(self):
        folders = [self.packet(i,stable=i not in (0,8)) for i in range(9)]
        for f in folders:
            (f/"lidar.npz").write_bytes(b"synthetic")
        read = patch.object(cmd.sensors,"read_observation",return_value=(CAM,(site(),)))
        read.start()
        self.addCleanup(read.stop)
        return folders

    def run_case(self, **kw):
        with redirect_stdout(io.StringIO()):
            return cmd.run(self.root,self.work,consensus_sha=self.roster(),**kw)

    def test_charge_once_verify_and_preserve(self):
        folders = self.prepared()
        pin = self.run_case()
        self.assertEqual(len(self.calls),0)
        with self.assertRaises(ValueError):
            self.run_case(execute=True,manifest_sha="f"*64)
        first = self.run_case(execute=True,pilot=True,manifest_sha=pin,workers=2)
        self.assertEqual((first["processed"],first["requests"],len(self.calls)),(8,2,2))
        self.assertFalse((folders[8]/"q9.json").exists())
        full = self.run_case(execute=True,manifest_sha=pin,workers=2)
        self.assertEqual((full["processed"],full["requests"],len(self.calls)),(9,4,4))
        self.assertEqual(full["additional_billed_units"],2*(setup.g.amount(setup.usage(512))+
                                                         setup.g.amount(setup.usage(1024))))
        self.assertEqual(full,self.run_case(verify=True,manifest_sha=pin))
        self.assertEqual(first,self.run_case(verify=True,pilot=True,manifest_sha=pin))
        self.assertEqual(full,self.run_case(execute=True,manifest_sha=pin))
        self.assertEqual(len(self.calls),4)
        raw = json.loads((folders[1]/"consensus.json").read_bytes())
        new = json.loads((folders[1]/"q9.json").read_bytes())
        self.assertEqual(raw["box"],new["box"])
        self.assertEqual(new["ledger_id"],raw["ledger_id"])
        (folders[0]/"lidar.npz").write_bytes(b"changed")
        with self.assertRaises(ValueError):
            self.run_case(verify=True,manifest_sha=pin)

    def test_unsettled_refuses_and_does_not_rebill(self):
        folders = self.prepared()
        pin = self.run_case()
        self.fail = True
        row = self.run_case(pilot=True,execute=True,manifest_sha=pin)
        self.assertGreater(row["additional_pending_units"],0)
        self.assertEqual(len(self.calls),1)
        self.assertEqual(row,self.run_case(pilot=True,verify=True,manifest_sha=pin))
        self.assertEqual(json.loads((folders[0]/"q9.json").read_bytes())["change"],"incomplete")
        self.assertEqual(len(self.calls),1)

    def test_shared_envelope(self):
        self.prepared()
        with patch.object(cmd.f6,"CAP",1):
            pin = self.run_case()
            row = self.run_case(execute=True,manifest_sha=pin)
            self.assertEqual(row["receipts"],{"group_limit":2})
            self.assertEqual(row["changes"]["incomplete"],2)
            self.assertFalse(self.calls)
            self.assertEqual(row,self.run_case(verify=True,manifest_sha=pin))
