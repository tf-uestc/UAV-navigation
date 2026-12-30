"""Isolated test ledger and synthetic receipts. No real credentials, sensors or model."""
from contextlib import closing, redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.storage import write_json
from tools.outdoor import consensus, grounding as g, relook as cmd, relook_report
if __package__:
    from .test_relook import A, localized
else:
    from test_relook import A, localized


def usage(size):
    n = 390 if size == 512 else 1158
    return dict(prompt_tokens=n, completion_tokens=20, total_tokens=n+20)


class Operator(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        tmp = Path(self.temp.name)
        self.root, self.work = tmp/"sensor", tmp/"work"
        self.root.mkdir()
        self.patcher = patch.multiple(g, LOG=tmp/"spend.db", CACHE=tmp/"cache",
                                      STOP=10**12, detect=self.synthetic_detect)
        self.patcher.start()
        self.addCleanup(self.patcher.stop)
        # Prevent any transport even if the shared detector is called by mistake.
        self.guard = patch.object(g.requests, "Session", side_effect=AssertionError("no network"))
        self.guard.start()
        self.addCleanup(self.guard.stop)
        g.CACHE.mkdir()
        self.wallet = g.StudyWallet(g.LOG)
        self.calls = []
        self.fail = self.interrupt = False
        self.threads = cv2.getNumThreads()
        cv2.setNumThreads(1)
        self.addCleanup(cv2.setNumThreads, self.threads)

    def bill(self, image, query, job, box):
        digest = g.envelope(g.API, g.payload_for(image, query))
        data = usage(len(image))
        index = self.wallet.reserve(job, digest[:8], 1, digest)
        cost = self.wallet.finish(index, data, "test-%d" % index)
        rec = dict(model=g.MODEL, query=query, digest=digest, box=box, status="ok" if box else "not_found",
                   reply=json.dumps(dict(box=box)), usage=data, ledger_id=index, cost_cny=cost,
                   prompt_sha256=sha256(g.PROMPT.encode()).hexdigest(),
                   elapsed_s=1., request_id="test-%d" % index)
        write_json(g.CACHE/(digest+".json"), rec)
        return rec

    def synthetic_detect(self, image, query, job):
        self.calls.append((job, len(image)))
        if self.fail:
            key = self.wallet.reserve(job, "unknown", 1, cmd._request(image, query))
            self.wallet.unknown(key)
            raise RuntimeError("simulated transport failure")
        rec = self.bill(image, query, job, None)
        if self.interrupt:
            raise KeyboardInterrupt()
        return rec, False

    def packet(self, i=0, stable=False, repeated=False):
        folder = self.root/("%016x" % i)
        folder.mkdir()
        query = "Test item %d" % i
        small = np.random.default_rng(612+i).integers(0, 256, (32, 32, 3), np.uint8)
        src = cv2.resize(small, (512, 512), interpolation=cv2.INTER_LINEAR)
        if repeated:
            src = np.tile(src[:160, :160], (4, 4, 1))[:512, :512].copy()
        jpg = cv2.imencode(".jpg", src, [cv2.IMWRITE_JPEG_QUALITY, 97])[1]
        (folder/"rgb.jpg").write_bytes(jpg.tobytes())
        (folder/"image.png").write_bytes(cv2.imencode(".png", src)[1].tobytes())
        write_json(folder/"sensor.json", dict(query=query))
        for j, w in enumerate(cmd.q6.ORIGINAL):
            picture = cv2.imdecode(jpg, cv2.IMREAD_COLOR) if j == 0 else w.pixels(src)
            selected = j == 1 or (stable and j < 3)
            box = localized(w, A) if selected else None
            rec = self.bill(picture, query, "prior", box)
            write_json(folder/w.name, rec)
        write_json(folder/"consensus.json", consensus.aggregate(folder))
        return folder

    def roster(self):
        stream = sha256()
        for path in sorted(self.root.glob("*/consensus.json")):
            stream.update((sha256(path.read_bytes()).hexdigest()+"  sensor/"+path.parent.name+
                           "/consensus.json\n").encode())
        return stream.hexdigest()

    def task(self, **flags):
        pin = self.roster()
        flags.setdefault("consensus_sha", pin)
        with redirect_stdout(io.StringIO()):
            return cmd.run(self.root, self.work, **flags)

    def test_frozen_first_eight_actual_jpeg_replay_and_completion(self):
        folders = [self.packet(i, stable=i not in (0, 1, 8)) for i in range(9)]
        first = self.task(limit=8)
        self.assertEqual(first["total"], 9)
        self.assertEqual(first["triggered"], 3)
        self.assertEqual(first["maximum_requests"], 42)
        self.assertEqual(first["selected_triggers"], 2)
        self.assertEqual(first["first_eight"], [f.name for f in folders[:8]])
        self.assertFalse(self.calls)
        pin = first["manifest_sha"]
        with self.assertRaises(ValueError):
            self.task(execute=True, manifest_sha="0"*64)
        self.assertFalse(self.calls)
        pilot = self.task(limit=8, execute=True, manifest_sha=pin, workers=2)
        self.assertEqual(pilot["processed"], 8)
        self.assertEqual(pilot["changes"], dict(not_triggered=6, withdrawn=2))
        self.assertEqual(len(self.calls), 24)
        self.assertFalse((folders[-1]/"q6.json").exists())
        full = self.task(execute=True, manifest_sha=pin, workers=2)
        self.assertEqual(full["processed"], 9)
        self.assertEqual(full["changes"], dict(not_triggered=6, withdrawn=3))
        self.assertEqual(full["additional_billed_units"], 3*(11*g.amount(usage(512))+g.amount(usage(1024))))
        self.assertEqual(full, self.task(verify=True, manifest_sha=pin))
        self.assertEqual(pilot, self.task(verify=True, limit=8, manifest_sha=pin))
        self.assertEqual(len(self.calls), 36)
        # A new query, changed pixel bytes, or changed ledger must abort.
        with self.assertRaises(ValueError):
            self.task(verify=True, manifest_sha=pin, consensus_sha="a"*64)
        f = folders[-1]/"image.png"
        saved = f.read_bytes()
        f.write_bytes((folders[1]/"image.png").read_bytes())
        with self.assertRaises(ValueError):
            self.task(verify=True, manifest_sha=pin)
        f.write_bytes(saved)
        with closing(self.wallet.connect()) as db, db:
            db.execute("UPDATE spend SET units=0 WHERE id=1")
        with self.assertRaises(ValueError):
            self.task(verify=True, manifest_sha=pin)

    def test_duplicate_search_images_are_billed_once(self):
        folder = self.packet(repeated=True)
        dry = self.task()
        self.assertEqual(dry["distinct_search_beyond_q2"], 2)
        report = self.task(execute=True, manifest_sha=dry["manifest_sha"])
        self.assertEqual(len(self.calls), 4)
        self.assertEqual(report["receipts"], dict(billed=4, reused=8))
        out = json.loads((folder/"q6.json").read_bytes())
        self.assertEqual(len(out["ledger_id"]), 10)
        self.assertEqual(out["calls"], 10)
        self.assertGreater(out["cost_cny"], out["new_units"]/1e7)

    def test_mid_case_incremental_stop_never_becomes_negative_evidence(self):
        folder = self.packet(0)
        second = self.packet(1)
        with patch.object(cmd, "GROUP_CAP", g.RESERVE):
            pin = self.task()["manifest_sha"]
            result = self.task(execute=True, manifest_sha=pin, workers=2)
            self.assertEqual(result["changes"], dict(budget_incomplete=2))
            self.assertEqual(result["additional_billed_units"], g.amount(usage(512)))
            self.assertEqual(len(self.calls), 1)
            self.assertEqual(result, self.task(verify=True, manifest_sha=pin))
            for entry in (folder, second):
                original = json.loads((entry/"consensus.json").read_bytes())
                new = json.loads((entry/"q6.json").read_bytes())
                self.assertEqual(new["box"], original["box"])
                self.assertEqual(new["change"], "budget_incomplete")

    def test_shared_wallet_ceiling_and_unknown_charges(self):
        self.packet()
        with patch.object(g, "OUTDOOR_CAP", 0):
            pin = self.task()["manifest_sha"]
            out = self.task(execute=True, manifest_sha=pin)
            self.assertEqual(out["changes"], dict(wallet_stopped=1))
            self.assertEqual(out["additional_billed_units"], 0)
            self.assertEqual(self.task(verify=True, manifest_sha=pin), out)

    def test_pending_transport_is_retained_no_retry(self):
        folder = self.packet()
        self.fail = True
        pin = self.task()["manifest_sha"]
        report = self.task(execute=True, manifest_sha=pin)
        self.assertEqual(report["additional_pending_units"], g.RESERVE)
        self.assertEqual(report["changes"], dict(request_incomplete=1))
        self.assertEqual(self.task(execute=True, manifest_sha=pin), report)
        self.assertEqual(len(self.calls), 1)
        self.assertIsNotNone(json.loads((folder/"q6.json").read_bytes())["box"])

    def test_resume_after_shared_bill_before_local_commit(self):
        self.packet()
        pin = self.task()["manifest_sha"]
        self.interrupt = True
        with self.assertRaises(KeyboardInterrupt):
            self.task(execute=True, manifest_sha=pin)
        self.interrupt = False
        report = self.task(execute=True, manifest_sha=pin)
        self.assertEqual(report["receipts"], dict(billed=12))
        self.assertEqual(len(self.calls), 12)
        self.assertEqual(report, self.task(verify=True, manifest_sha=pin))

    def test_manifest_inputs_prompt_and_receipt_integrity(self):
        folder = self.packet()
        with patch.object(g, "PROMPT", "changed"):
            with self.assertRaises(ValueError):
                self.task()
        with patch.object(g, "MODEL", "other"):
            with self.assertRaises(ValueError):
                self.task()
        pin = self.task()["manifest_sha"]
        self.task(execute=True, manifest_sha=pin)
        item = self.work/folder.name/"search1.json"
        value = json.loads(item.read_bytes())
        value["receipt"]["reply"] = '{"box":[0,0,11,11]}'
        write_json(item, value)
        with self.assertRaises(ValueError):
            self.task(verify=True, manifest_sha=pin)

    def test_real_bill_cannot_be_hidden_behind_a_false_interruption(self):
        folder = self.packet()
        row, q2, _, _, image = cmd._input(folder, self.wallet)
        budget = cmd.Budget(self.wallet, self.roster())
        args = self.work, row, cmd.q6.SEARCH[0], image, q2["query"], budget
        receipt = cmd._attempt(*args, False)
        path = self.work/folder.name/"search0.json"
        for state in ("request_incomplete", "wallet_stopped", "budget_incomplete"):
            for bill in (None, receipt["bill"]):
                value = dict(receipt, outcome=state, bill=bill, receipt=None,
                             stopped=budget.snapshot(cmd.time.time()))
                write_json(path, value)
                write_json(path.with_suffix(".stop"), value)
                with self.assertRaises(ValueError):
                    cmd._attempt(*args, True)
        # No request ever reached the provider on this second digest. Even a
        # matching local refusal snapshot is insufficient without wallet proof.
        inputs = dict(receipt["inputs"], digest="0"*64)
        for state in ("request_incomplete", "wallet_stopped", "budget_incomplete"):
            value = dict(inputs=inputs, outcome=state, bill=None, receipt=None,
                         stopped=budget.snapshot(cmd.time.time()))
            with self.assertRaises(ValueError):
                cmd._verify_interruption(budget, value)


class PairedReport(unittest.TestCase):
    def test_pairs_and_invisible_false_positives(self):
        with tempfile.TemporaryDirectory() as tmp:
            folders = [Path(tmp)/"old", Path(tmp)/"new"]
            for index, folder in enumerate(folders):
                folder.mkdir()
                write_json(folder/"summary.json", dict(plan_sha256="f", categories=dict(observable=3, absent=1)))
                rows = [dict(id=i, mode="F", group="synth", detected=True if i < 3 else bool(index),
                             matched=found, returned=found or i == 3, valid=found, hit05=found,
                             **{"class": "absent" if i == 3 else "observable"})
                        for i, found in enumerate(((True, False, False, False),
                                                   (False, True, True, False))[index])]
                write_json(folder/"rows.json", rows)
            groups = relook_report.compare(*folders, "F")["groups"]
            self.assertEqual(groups["observable"]["gained_matched"], 2)
            self.assertEqual(groups["observable"]["lost_matched"], 1)
            self.assertEqual(groups["observable"]["net_matched"], 1)
            self.assertEqual(groups["absent"]["Q6_incorrect_box"], 1)
            write_json(folders[1]/"rows.json", rows[:-1])
            with self.assertRaises(ValueError):
                relook_report.compare(*folders, "F")
