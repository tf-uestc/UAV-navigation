"""Use only temporary, mocked production captures. Real runs are never auto-discovered."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.storage import write_json
from tests.outdoor import replay_exposure as replay
from tests.outdoor.test_scan_index import KEY, T, exposure
from tools.outdoor import grounding, infer


class ReadOnlyParity(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)/"D"
        self.sensor = self.root/"sensor"
        self.predictions = self.root/"full07"

    def make(self, stamps, box):
        folder = exposure(self.root, stamps)
        pixels = cv2.imdecode(np.frombuffer((folder/"rgb.jpg").read_bytes(), np.uint8), cv2.IMREAD_COLOR)
        query = grounding.envelope(grounding.API, grounding.payload_for(pixels, "sample"))
        write_json(folder/"detector.json", dict(query="sample", box=box, reply=json.dumps({"box": box}),
                   status="ok" if box else "not_found", ledger_id=1, digest=query,
                   prompt_sha256=replay._sha(grounding.PROMPT.encode()), elapsed_s=.1, cost_cny=.001))
        with redirect_stdout(io.StringIO()):
            infer.run(self.sensor, self.predictions, list(replay.MODES), base="R3", negative=True)
        self.sensor_sha = replay.sensor_manifest([folder])

    def check(self):
        with patch.object(replay, "LEGACY_D", frozenset({KEY})), patch.object(
                grounding, "detect", side_effect=AssertionError("not allowed")):
            return replay.verify(self.sensor, self.predictions, self.sensor_sha)

    def test_equivalence_does_not_touch_archived_inputs(self):
        self.make([T-1_000_000_000, T-10_000_000], [410, 425, 590, 575])
        def before():
            return {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in self.root.rglob("*") if p.is_file()}
        files = before()
        result = self.check()
        self.assertEqual(result["old_sha"], result["new_sha"])
        self.assertEqual(result["rows"], 6)
        self.assertEqual(before(), files)
        with self.assertRaisesRegex(ValueError, "roster"):
            replay.verify(self.sensor, self.predictions, self.sensor_sha)
        with self.assertRaisesRegex(ValueError, "D/sensor"):
            replay.verify(self.root/"invalid", self.predictions, self.sensor_sha)

    def test_missing_and_modified_decisions_or_q0_input_do_not_pass(self):
        self.make([], None)
        self.assertEqual(self.check()["rows"], 6)
        pred = self.predictions/(KEY+".json")
        old = replay._read(pred)
        old["estimates"][0]["range_m"] = 1.
        write_json(pred, old)
        with self.assertRaisesRegex(ValueError, "mismatch"):
            self.check()
        receipt = self.sensor/KEY/"detector.json"
        write_json(receipt, dict(replay._read(receipt), digest="a"*64))
        with self.assertRaisesRegex(ValueError, "identity"):
            self.check()
        old["identity"] = replay._sha((receipt.parent/"sensor.json").read_bytes()+receipt.read_bytes())
        write_json(pred, old)
        with self.assertRaisesRegex(ValueError, "unbound Q0"):
            self.check()
        self.sensor_sha = "f"*64
        with self.assertRaisesRegex(ValueError, "sensor bundle"):
            self.check()
