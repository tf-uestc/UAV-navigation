"""Offline F8 integration with two synthetic exposures and a temporary SQLite ledger."""
from contextlib import closing, redirect_stdout
import io
import json
import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.storage import write_json
from tools.outdoor import active, consensus, f6, f8, f8_score, infer, relook as ops
from tests.outdoor import test_f6 as fixture, test_relook_operator as synthetic
from tests.outdoor.test_relook import localized


def _capture(folder, when, location, yaw, data):
    meta = fixture._meta(folder, when, location, yaw, data)
    meta["depth_ns"] = when-1
    write_json(folder/"sensor.json", meta)
    np.savez(folder/"depth.npz", perspective=np.full((256, 256), 47., np.float32))
    return f6.read_observation(folder)[0]


def _images(folder, root, seed, camera, when):
    image = np.random.default_rng(seed).integers(0, 256, (512, 512, 3), np.uint8)
    (folder/"image.png").write_bytes(cv2.imencode(".png", image)[1].tobytes())
    (folder/"rgb.jpg").write_bytes(cv2.imencode(".jpg", image)[1].tobytes())
    packets = []
    for sign, suffix in ((-1, "-l"), (1, "-r")):
        name = folder.name+suffix
        side = root/name
        side.mkdir(parents=True)
        # Deliberately textureless side images cannot fabricate a stereo hit.
        side_image = np.full_like(image, 84+sign)
        (side/"image.png").write_bytes(cv2.imencode(".png", side_image)[1].tobytes())
        info = f6._load(folder/"sensor.json")
        p = np.asarray(info["first_body_enu"])+sign*.64*camera.optical_to_enu[:, 0]
        info.update(first_ns=when-10, time_ns=when+sign, last_ns=when+10,
                    first_body_enu=p.tolist(), last_body_enu=p.tolist(), side=sign,
                    central_sha=f6._hash(folder/"sensor.json"), exposure_sha=f6._hash(folder/"image.png"),
                    sensor_id=folder.name, png_sha=f6._hash(side/"image.png"))
        write_json(side/"side.json", info)
        hashes = {f.relative_to(root.parent).as_posix(): f6._hash(f) for f in side.iterdir()}
        packets.extend([dict(name=name, ok=False, elapsed_s=.03), dict(name=name, ok=True, elapsed_s=.27, hashes=hashes)])
    (root.parent/"capture.jsonl").write_text("".join(json.dumps(r)+"\n" for r in packets))
    return image


def _q2(wallet, folder, image, box, prefix, old=None):
    for i, window in enumerate(ops.q6.ORIGINAL):
        source = ops._pixels((folder/"rgb.jpg").read_bytes()) if i == 0 else window.pixels(image)
        job = (old if old and i == 1 else prefix)+folder.name+"-"+window.name[:-5]
        raw = wallet.bill(source, "Test item 0", job if i else "Q0", localized(window, box))
        write_json(folder/window.name, raw)
    write_json(folder/"consensus.json", consensus.aggregate(folder))
    return ops._sha((f6._hash(folder/"consensus.json")+"  sensor/"+folder.name+"/consensus.json\n").encode())


class Replay(unittest.TestCase):
    def setUp(self):
        self.h = synthetic.Operator()
        self.h.setUp()
        self.addCleanup(self.h.doCleanups)
        self.silent = redirect_stdout(io.StringIO())
        self.silent.__enter__()
        self.addCleanup(self.silent.__exit__, None, None, None)
        root = self.h.root.parent
        self.work = root/"F8"
        self.inputs = f8.Inputs(self.h.root, root/"later"/"sensor", root/"r3", root/"asks",
                                root/"q2", root/"later_f4", root/"stereo"/"sensor", root/"stereo2"/"sensor")
        self.key = "1"*16
        self.first = self.inputs.first/self.key
        self.later = self.inputs.second/self.key
        self.first.mkdir()
        self.later.mkdir(parents=True)
        a = _capture(self.first, 2_000_000_000, [0., 0., 0.], 0., np.empty((0, 3)))
        image = _images(self.first, self.inputs.stereo, 201, a, 7_000_000_000)
        self.box = [430., 430., 570., 570.]
        first_sha = _q2(self.h, self.first, image, self.box, "old-")
        infer.run(self.inputs.first, self.inputs.r3, ["R3"])
        active.process(self.inputs.first, self.inputs.r3, "R3", self.inputs.asks)
        self.ask = self.inputs.asks/(self.key+".json")
        action = f6._load(self.ask)["decision"]
        self.assertTrue(action["review"])
        t, position, yaw = 4_000_000_000, action["body_enu"], action["yaw_enu"]
        b = _capture(self.later, t, position, yaw, np.empty((0, 3)))
        point = a.origin+a.rays([256., 256.])*5.
        (u, v), z = b.project(point)
        b_box = (np.array([u-35, v-35, u+35, v+35])*1000./512.).tolist()
        uv = [(x, y) for x in range(-54, 55, 6) for y in range(-54, 55, 6)
              if max(abs(x), abs(y)) <= 21 or max(abs(x), abs(y)) >= 42]
        depths = np.array([z if max(abs(x), abs(y)) <= 21 else z+2. for x, y in uv])
        rays = b.rays(np.array(uv)+[u, v])
        xyz = b.origin+rays*(depths/(rays@b.optical_to_enu[:, 2]))[:, None]
        matrix = np.array(f6._load(self.later/"sensor.json")["first_flu_to_enu"])
        local = (xyz-position)@matrix+[0., 0., .08]
        b = _capture(self.later, t, position, yaw, local)
        image2 = _images(self.later, self.inputs.stereo2, 202, b, 9_000_000_000)
        purchase = "a"*64
        second_sha = _q2(self.h, self.later, image2, b_box, "F8-"+purchase+"-", "F6-"+first_sha+"-")
        self.pins = dict(consensus_sha=first_sha, second_sha=second_sha, purchase_sha=purchase)
        for sensors, prediction, sides in ((self.inputs.first, self.inputs.q2, self.inputs.stereo),
                                           (self.inputs.second, self.inputs.later, self.inputs.stereo2)):
            infer.run(sensors, prediction, ["F4", "F4N"], negative=True, receipt="consensus.json", lateral=sides)
        self.shift = action["shift_m"]
        self.position = [12., 15., 0.]
        fixture._reference(self.first, self.box, 5., self.position)
        self.reference = b_box, float(math.dist(point, b.origin))
        self.action = action
        self.record_later(self.position)
        self.before = self.h.wallet.status()

    def record_later(self, location):
        fixture._reference(self.later, *self.reference, location)
        path = self.inputs.second.parent/"plan.json"
        data = f6._load(path)
        x, y, z = self.action["body_enu"]
        data[0].update(ned=[y, x, -z], yaw=math.pi/2-self.action["yaw_enu"])
        write_json(path, data)

    def replay(self, **flags):
        return f8.run(self.inputs, self.work, **dict(self.pins, **flags))

    def execute(self):
        pin = self.replay()["manifest_sha"]
        return self.replay(execute=True, manifest_sha=pin)

    def score(self, result, label="test"):
        a, b = self.inputs.first.parent, self.inputs.second.parent
        with patch.dict(f8_score.judge.FROZEN, {"synthetic": f6._hash(a/"plan.json")}):
            return f8_score.evaluate(a, b, self.inputs.stereo.parent, self.inputs.stereo2.parent, self.work,
                                     self.work/label, manifest_sha=result["manifest_sha"], stream_sha=result["stream_sha"])

    def test_saturated_confidence_at_symmetric_49_return_revisit(self):
        modes = ["R3", "R4", "R5", "R7"]
        rows = infer.infer(self.later, modes, base="R3")
        for row in rows:
            self.assertEqual(row["support"], 49)
            self.assertEqual(row["confidence"], 1.)
            self.assertEqual(row["source"], "lidar")
            self.assertIsNotNone(row["surface_enu"])
        self.assertEqual(rows[0]["surface_enu"], rows[3]["surface_enu"])
        from navigation_core.outdoor import _ranging_clusters as clusters
        original = clusters._choose

        def inject(value):
            def altered(*args):
                winner, why = original(*args)
                return clusters._Cluster(winner.points, value), why
            return patch.object(clusters, "_choose", altered)

        for bad in (np.nextafter(np.nextafter(1., 2.), 2.), np.inf, np.nan, -.1):
            with inject(bad), self.assertRaisesRegex(ValueError,"invalid measurement metadata"):
                infer.infer(self.later, ["R3"])
        exact = np.nextafter(1., 0.)
        with inject(exact):
            self.assertEqual(infer.infer(self.later, ["R3"])[0]["confidence"], exact)

    def test_all_branches_replay_and_range_analysis_compatibility(self):
        preview = self.replay(limit=8)
        self.assertEqual(preview["paid"], {"new": 4, "cached_f6": 1, "original_q0": 1})
        pin = preview["manifest_sha"]
        self.replay(execute=True, manifest_sha=pin, limit=8)
        run = self.replay(execute=True, manifest_sha=pin)
        self.assertEqual(run, self.replay(verify=True, manifest_sha=pin))
        self.assertEqual(self.h.wallet.status(), self.before)
        self.assertFalse(self.h.calls)
        report = self.score(run)
        self.assertEqual(report["modes"]["F4"]["M"], 0)
        self.assertEqual(report["N"], 1)
        for mode in f8.TAGS:
            self.assertEqual(report["modes"][mode]["hit05"], 1)
            self.assertEqual(report["paired"][mode]["valid"]["net"], 1)
            self.assertEqual(report["paired"][mode]["timelines"], {"before_or_during_stereo": 1})
            self.assertAlmostEqual(report["paired"][mode]["acquisition_s"], 1.60)
            self.assertAlmostEqual(report["paired"][mode]["shift_m"], self.shift)
            self.assertEqual(report["modes"][mode]["model_s"], 12.)
        self.assertAlmostEqual(report["actual_increment_cny"], preview["new_units"]/1e7)
        self.assertEqual(self.score(run), report)

    def test_json_arrays_match_immutable_enu_tuples_exactly(self):
        ledger = f8.Ledger(f8.grounding.LOG, self.pins["purchase_sha"])
        path = self.inputs.later/(self.key+".json")
        data = f6._load(path)
        current = next(r for r in data["estimates"] if r["mode"] == "F4N")
        saved = current["base_estimate"]["surface_enu"]
        self.assertIsInstance(saved, list)
        read = f8._estimate

        def immutable(record):
            raw = read(record)
            return f8.replace(raw, **{k: tuple(record[k]) for k in ("surface_enu", "center_enu")
                                      if record[k] is not None})

        def replay():
            return f8._station(self.later, self.inputs.later, self.inputs.stereo2, ledger, True, True)

        with patch.object(f8, "_estimate", immutable):
            self.assertEqual(replay()[1].value.surface_enu, tuple(saved))
            saved[0] = float(np.nextafter(saved[0], np.inf))
            write_json(path, data)
            with self.assertRaisesRegex(ValueError, "F4N base"):
                replay()

    def test_real_infer_controls_keep_rejection_diagnostics_without_creating_a_range(self):
        # Re-use the synthetic empty station as a candidate. infer wrote both
        # F4 and F4N for it, including None and all four corrupt depth fields.
        ledger = f8.Ledger(f8.grounding.LOG, self.pins["purchase_sha"])
        _, station, packet = f8._station(self.first, self.inputs.q2, self.inputs.stereo, ledger, True, True)
        self.assertIsNone(station.value.surface_enu)
        controls = packet["f4n"]["controls"]
        self.assertTrue(controls["none"]["changed_vs_base"])
        self.assertIn("unaligned_native_depth", controls["none"]["reason"])
        self.assertTrue(all(not c["valid"] and c["r"] is None for c in controls.values()))
        view = f8.view_for(station.camera, station.scans, station.box)
        for name in controls:
            for mutation in (dict(reason="unverified"), dict(valid=True), dict(r=1.4)):
                altered = dict(controls, **{name: dict(controls[name], **mutation)})
                with self.assertRaises(ValueError):
                    f8._controls(station.value, view, altered)
        path = self.inputs.q2/(self.key+".json")
        data = f6._load(path)
        next(r for r in data["estimates"] if r["mode"] == "F4N")["depth_error"] = "ValueError"
        write_json(path, data)
        with self.assertRaises(ValueError):
            f8._station(self.first, self.inputs.q2, self.inputs.stereo, ledger, True, False)

    def test_moved_actor_and_wrong_instance(self):
        result = self.execute()
        self.record_later([13., 15., 0.])
        score = self.score(result)
        self.assertEqual(score["modes"]["F8"]["M"], 0)
        self.assertEqual(score["compatible"]["F8"]["M"], 1)
        self.assertEqual(score["modes"]["F8"]["wrong_outputs"], 1)
        path = self.inputs.second.parent/"plan.json"
        item = f6._load(path)[0]
        write_json(path, [dict(item, actor="elsewhere")])
        with self.assertRaises(ValueError):
            self.score(result, "wrong")

    def test_disappearance_and_initial_absence_preserve_denominator_and_all_false_returns(self):
        result = self.execute()
        for sensor in (self.later, self.first):
            root = sensor.parent.parent
            ref = root/"evaluation"/self.key
            mask = ref/"mask.png"
            mask.write_bytes(cv2.imencode(".png", np.zeros((512, 512), np.uint8))[1].tobytes())
            path = ref/"reference.json"
            data = f6._load(path)
            data.update(mask_repeat_pixels=0, measurable_surface=False)
            data.pop("surface_m")
            write_json(path, data)
            log = root/"capture.jsonl"
            rows = [json.loads(line) for line in log.read_bytes().splitlines()]
            for p in (mask, path):
                rows[-1]["hashes"][p.relative_to(root).as_posix()] = f6._hash(p)
            log.write_text("".join(json.dumps(r)+"\n" for r in rows))
            report = self.score(result, "absent_"+sensor.parent.parent.name)
            self.assertEqual(report["N"], 1)
            self.assertEqual(report["modes"]["F8"]["M"], 0)
            if sensor == self.later:
                self.assertEqual(report["modes"]["F8"]["wrong_outputs"], 1)
            else:
                self.assertEqual(report["modes"]["F8"]["absent_returns"], 1)

    def test_f8_cannot_use_candidate_which_was_available_only_to_verification(self):
        from tests.outdoor.test_second import A, VISION, station
        first = station(A, source=VISION)
        plan = self.replay()
        self.assertEqual(plan["captured"], 1)
        row = f6._load(self.work/"manifest.json")["rows"][0]
        row["first"]["f4"].update(f8.asdict(first.value), range_m=first.value.range_m(first.camera))
        row["routes"]["F8"] = False
        row["eligibility"] = f8.policy.trigger(first)
        self.assertTrue(row["eligibility"]["reasons"])
        branch = f8._branch("F8", row, first, object(), None)
        self.assertFalse(branch["requested"] or branch["used"])
        self.assertEqual(branch["cost"]["calls"], {"initial": 6})
        row["routes"]["F8"] = True
        with self.assertRaises(ValueError):
            f8._branch("F8", row, first, object(), None)

    def test_frozen_receipts_asks_and_station_images(self):
        run = self.execute()
        pin = run["manifest_sha"]
        for file in (self.ask, self.later/"tile0.json", self.inputs.stereo2/(self.key+"-l")/"side.json"):
            before = file.read_bytes()
            write_json(file, dict(f6._load(file), extra=True))
            with self.assertRaises(ValueError):
                self.replay(execute=True, manifest_sha=pin)
            file.write_bytes(before)
        with self.assertRaises(ValueError):
            self.replay(purchase_sha="b"*64)
        with self.assertRaises(ValueError):
            self.replay(second_sha="0"*64)
        with closing(self.h.wallet.connect()) as db, db:
            db.execute("UPDATE spend SET units=units+1 WHERE job LIKE 'F8-%'")
        with self.assertRaises(ValueError):
            self.replay()
        self.assertFalse(self.h.calls)

    def test_summary_and_decisions_cannot_be_mutated(self):
        result = self.execute()
        forged = f6._load(self.work/"summary.json")
        forged["branches"]["union"]["total_cost"]["units"] = 0
        write_json(self.work/"summary.json", forged)
        with self.assertRaises(ValueError):
            self.score(result)
        write_json(self.work/"summary.json", result)
        path = self.work/"decisions"/(self.key+".json")
        decision = f6._load(path)
        decision["branches"]["F8"]["final"]["range_m"] = .7
        write_json(path, decision)
        with self.assertRaises(ValueError):
            self.score(result)
        with self.assertRaises(ValueError):
            self.replay(verify=True, manifest_sha=result["manifest_sha"])
