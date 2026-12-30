"""Excluding the two actual approaches must not depend on flight success."""
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.outdoor import exclude_video as x
from tools.outdoor.corridors import prior_areas


class VideoFootprints(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.out = self.root / "exclude"

    def fixture(self, name, complete):
        p = self.root / name
        p.mkdir()
        (p / "route.json").write_bytes(x.canonical(dict(
            id="loc", kind="video", split="D", start_enu=[21, 14, 1.5], vertices=[])))
        (p / "attempt.json").write_bytes(x.canonical(dict(
            route_id="loc", run_id=name, complete=complete, ended_ns=777)))
        (p / "events.jsonl").write_bytes(x.canonical(dict(
            event="flight_begin", vertices=[[23, 20, 1.7]])))
        (p / "trajectory.jsonl").write_bytes(b'{"ned":[14,21,-1.6]}\n{"ned":[19,23,-1.7]}\n')
        return p

    def test_aborted_and_finished_share_rules_and_order_is_stable(self):
        a = self.fixture("movie01", False)
        b = self.fixture("movie02", True)
        result = x.run([b, a], self.out)
        self.assertEqual(x.run([a, b], self.root/"others"), result)
        manifest = self.out/"manifest.json"
        self.assertEqual(result["manifest_sha"], sha256(manifest.read_bytes()).hexdigest())
        self.assertEqual(result["inputs"][a.name]["trajectory.jsonl"],
                         sha256((a/"trajectory.jsonl").read_bytes()).hexdigest())
        rows, bounds = prior_areas([manifest])
        self.assertEqual(bounds, [])
        self.assertEqual([r["id"] for r in rows],
                         ["movie01-requested", "movie01-measured",
                          "movie02-requested", "movie02-measured"])
        self.assertEqual(rows[1]["vertices"], [[21,14,1.6],[23,19,1.7]])
        self.assertEqual(rows[2]["vertices"], [[23,20,1.7]])
        self.assertRaises(FileExistsError, x.run, [b,a], self.out)

    def test_refuse_missing_or_invalid_real_track(self):
        p = self.fixture("video", False)
        track = p/"trajectory.jsonl"
        for raw in (b"", b'{"ned":[2,3]}', b'{"ned":[0,NaN,0]}', b'{"ned":[1,true,3]}'):
            track.write_bytes(raw)
            self.assertRaises(ValueError, x.run, [p], self.out)
        track.unlink()
        self.assertRaises(ValueError, x.run, [p], self.out)
        self.assertFalse(self.out.exists())

    def test_require_development_input_and_unambiguous_identity(self):
        p = self.fixture("video", True)
        self.assertRaises(ValueError, x.run, [p,p], self.out)
        route = p/"route.json"
        initial = json.loads(route.read_bytes())
        for update in (dict(split="H"), dict(kind="straight"), dict(id="other")):
            route.write_bytes(x.canonical(dict(initial, **update)))
            self.assertRaises(ValueError, x.run, [p], self.out)
        route.write_bytes(x.canonical(initial))
        events = p/"events.jsonl"
        events.write_bytes((events.read_bytes()+b"\n")*2)
        self.assertRaises(ValueError, x.run, [p], self.out)
        events.write_bytes(b"")
        self.assertRaises(ValueError, x.run, [p], self.out)


if __name__ == "__main__":
    unittest.main()
