"""F6 retrospective execution, synthetic fixtures only. No actual transport."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
import json
import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud
from navigation_core.outdoor._ranging_geometry import hit
from navigation_core.storage import write_json
from tools.outdoor import f6, f6_score, grounding, relook as ops
from tests.outdoor import test_relook_operator as synthetic


def _meta(folder, when, location, yaw, local):
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]
    meta = dict(query="Test item 0", camera=0, time_ns=when, first_ns=when-100_000_000, last_ns=when,
                first_body_enu=location, last_body_enu=location, first_flu_to_enu=rotation,
                last_flu_to_enu=rotation, scans_ns=[when-50_000_000], point_counts=[len(local)])
    write_json(folder/"sensor.json", meta)
    np.savez(folder/"lidar.npz", s0=local)
    return meta


def _estimate(folder, pred, receipt, mode, camera, returned):
    values = f6._load(folder/receipt)
    identity = ops._sha((folder/"sensor.json").read_bytes()+(folder/receipt).read_bytes())
    point = (camera.origin+[3., 0., 0.]).tolist() if returned else None
    obs = dict(mode=mode, id=folder.name, receipt=receipt, camera=0, detector=values["status"],
               stamp_ns=camera.stamp_ns, eye=camera.origin.tolist(), box=values["box"],
               digest=values["digest"], ledger_id=values["ledger_id"], model_s=values["elapsed_s"],
               model_cny=values["cost_cny"], ms=.25, load_ms=.01, surface_enu=point,
               center_enu=None, range_m=3. if returned else None, source="lidar",
               confidence=.9 if returned else 0., support=8 if returned else 0., reason="" if returned else "empty",
               side_inputs=[dict(side=-1, stamp_ns=3_000_000_001), dict(side=1, stamp_ns=3_000_000_002)])
    pred.mkdir(exist_ok=True)
    write_json(pred/"settings.json", dict(modes=[mode], receipt=receipt))
    path = pred/(folder.name+".json")
    write_json(path, dict(identity=identity, estimates=[obs]))
    return obs, f6._hash(path)


def _reference(folder, box, distance, position):
    key, root = folder.name, folder.parent.parent
    cam, _ = f6.read_observation(folder)
    item = dict(id=key, group="synthetic", actor="fixture", condition=0, anchor=[0, 0, 0],
                object=0, query="Test item 0", intended_range=4., planned_negative=False, channel=0)
    write_json(root/"plan.json", [item])
    evidence = root/"evaluation"/key
    evidence.mkdir(parents=True, exist_ok=True)
    a, b, x, y = [round(n*.512) for n in box]
    mask = np.zeros((512, 512), np.uint8)
    mask[b:y, a:x] = 255
    (evidence/"mask.png").write_bytes(cv2.imencode(".png", mask)[1].tobytes())
    record = dict(reference_verified=True, actual_actor=position, anchor=item["anchor"],
                  frame_stamps=[cam.stamp_ns], camera_enu=cam.origin.tolist(), axes_enu=cam.optical_to_enu.tolist(),
                  tight_px=[a, b, x, y], surface_m=distance, measurable_surface=True,
                  ref_slant_m=distance, ref_uv=[(a+x)//2, (b+y)//2], mask_repeat_pixels=int(np.count_nonzero(mask)))
    write_json(evidence/"reference.json", record)
    hashes = {f.relative_to(root).as_posix(): f6._hash(f) for d in (folder, evidence) for f in d.iterdir()}
    log = [dict(id=key, stored=False, elapsed_s=.2), dict(id=key, stored=True, elapsed_s=.8, hashes=hashes)]
    (root/"capture.jsonl").write_text("".join(json.dumps(e)+"\n" for e in log))


def _observed(initial_camera, box, current, votes, *, evidence):
    scan = current.scans[-1]
    evidence.update(scan_ns=scan.stamp_ns, selected_row=0, views=votes)
    return hit(scan.points_enu[0], .8, votes)


class Integration(unittest.TestCase):
    def setUp(self):
        self.h = synthetic.Operator()
        self.h.setUp()
        self.addCleanup(self.h.doCleanups)
        self.first = self.h.packet(stable=True)
        self.key = self.first.name
        tmp = self.first.parent.parent
        self.work = tmp/"F6"
        self.second = tmp/"later"/"sensor"/self.key
        self.second.mkdir(parents=True)
        self.env = f6.Inputs(self.h.root, self.second.parent, tmp/"r3", tmp/"asks", tmp/"q2", tmp/"q6")
        self.env.asks.mkdir()
        meta = _meta(self.first, 1_000_000_000, [0., 0., 0.], 0., np.empty((0, 3)))
        self.cam, scans = f6.read_observation(self.first)
        pin = self.h.task()["manifest_sha"]
        self.q6_sha = self.h.task(execute=True, manifest_sha=pin)["stream_sha"]
        self.assertEqual(self.h.calls, [])
        r3, digest = _estimate(self.first, self.env.r3, "detector.json", "R3", self.cam, False)
        _estimate(self.first, self.env.q2, "consensus.json", "F4", self.cam, False)
        _estimate(self.first, self.env.q6, "q6.json", "F4", self.cam, True)
        action = f6.propose(meta["first_body_enu"], np.eye(3), self.cam, scans, r3)
        self.assertTrue(action["review"])
        write_json(self.env.asks/(self.key+".json"), dict(id=self.key, input=digest, base="R3", decision=action, ms=.05))
        _meta(self.second, 2_000_000_000, action["body_enu"], action["yaw_enu"], np.array([[5., 0., 0.]]))
        mini = np.random.default_rng(110).integers(0, 255, (28, 28, 3), np.uint8)
        pixels = cv2.resize(mini, (512, 512))
        (self.second/"image.png").write_bytes(cv2.imencode(".png", pixels)[1].tobytes())
        jpg = cv2.imencode(".jpg", pixels)[1]
        (self.second/"rgb.jpg").write_bytes(jpg.tobytes())
        self.box = [425, 425, 575, 575]
        raw = self.h.bill(cv2.imdecode(jpg, cv2.IMREAD_COLOR), meta["query"], "old-second", self.box)
        write_json(self.second/"detector.json", raw)

    def run_pipeline(self, **flags):
        with redirect_stdout(io.StringIO()):
            return f6.run(self.env, self.work, consensus_sha=self.h.roster(), q6_sha=self.q6_sha, **flags)

    def score(self, job, where):
        primary, secondary = self.first.parent.parent, self.second.parent.parent
        with patch.dict(f6_score.judge.FROZEN, {"synthetic": f6._hash(primary/"plan.json")}), \
                redirect_stdout(io.StringIO()):
            return f6_score.evaluate(primary, secondary, self.work, self.work/where,
                                     manifest_sha=job["manifest_sha"], stream_sha=job["stream_sha"])

    def test_paired_selection_no_leak_and_independent_strict_scoring(self):
        dry = self.run_pipeline(limit=8)
        self.assertEqual(dry["totals"], {"Q2": 1, "Q6": 0, "union": 1})
        self.assertEqual(self.h.calls, [])
        pin = dry["manifest_sha"]
        with patch.object(f6.recovery, "recover", side_effect=_observed) as estimator:
            pilot = self.run_pipeline(execute=True, limit=8, manifest_sha=pin)
            self.assertEqual(estimator.call_count, 1)
            self.assertEqual(estimator.call_args[0][3], 1)
            job = self.run_pipeline(execute=True, manifest_sha=pin)
            self.assertEqual(job["stream_sha"], pilot["stream_sha"])
            self.assertEqual(self.run_pipeline(verify=True, manifest_sha=pin), job)
        self.assertEqual(len(self.h.calls), 5)
        self.assertTrue(all(size == 1024 for _, size in self.h.calls))
        self.assertEqual(job["outcomes"], {"Q2": {"recovered": 1}, "Q6": {"baseline_available": 1}})
        packet = f6._load(self.work/"decisions"/(self.key+".json"))
        ignored = packet["branches"]["Q6"]
        self.assertIsNone(ignored["packet_sha"])
        self.assertEqual(ignored["final"]["box"], ignored["baseline"]["box"])
        self.assertEqual(ignored["final"]["model_s"], ignored["baseline"]["model_s"])
        _reference(self.first, [105, 115, 195, 205], 3., [1., 2., 3.])
        _reference(self.second, self.box, 5., [1., 2., 3.])
        report = self.score(job, "score")
        self.assertEqual(report["paired"]["Q2"]["valid"], dict(gained=1, lost=0, net=1))
        self.assertEqual(report["paired"]["Q2"]["pair_reference_signed_m"], 2.)
        self.assertEqual(report["paired"]["Q2"]["timelines"], {"before_or_during_stereo": 1})
        self.assertEqual(report["paired"]["Q2"]["acquisition_s"], 1.)
        self.assertEqual(report["paired"]["Q6"]["acquisition_s"], 0.)
        for field, fake in (("billed_units", 0), ("pending_units", 999999), ("union_packets", 0),
                            ("attempts", {}), ("outcomes", {})):
            with self.subTest(field=field):
                write_json(self.work/"summary.json", dict(job, **{field: fake}))
                with self.assertRaisesRegex(ValueError, "summary differs"):
                    self.score(job, "tampered")
        write_json(self.work/"summary.json", job)
        _reference(self.second, self.box, 5., [1., 2., 3.2])
        moved = self.score(job, "moved")
        self.assertEqual(moved["modes"]["F6Q2"]["M"], 0)
        self.assertEqual(moved["compatible"]["F6Q2"]["M"], 1)
        _reference(self.second, self.box, 25., [1., 2., 3.])
        far = self.score(job, "far")
        self.assertEqual(far["modes"]["F6Q2"]["M"], 0)
        self.assertEqual(far["compatible"]["F6Q2"]["M"], 1)
        packet["branches"]["Q6"]["used"] = True
        write_json(self.work/"decisions"/(self.key+".json"), packet)
        with self.assertRaises(ValueError):
            self.score(job, "changed")

    def test_both_triggers_one_purchase_rejection_preserves_both(self):
        _estimate(self.first, self.env.q6, "q6.json", "F4", self.cam, False)
        dry = self.run_pipeline()
        self.assertEqual(dry["totals"], {"Q2": 1, "Q6": 1, "union": 1})
        job = self.run_pipeline(execute=True, manifest_sha=dry["manifest_sha"])
        self.assertEqual(len(self.h.calls), 5)
        self.assertEqual(job["outcomes"], {"Q2": {"rejected": 1}, "Q6": {"rejected": 1}})
        for record in f6._load(self.work/"decisions"/(self.key+".json"))["branches"].values():
            self.assertIsNone(record["final"]["range_m"])
            self.assertEqual(record["final"]["reason"], record["baseline"]["reason"])
            self.assertEqual(record["final"]["box"], record["baseline"]["box"])

    def test_no_prescheduled_request_never_borrows_other_measurements(self):
        row, values, cam = f6._case(self.env, self.key, self.h.wallet)
        row["ask"]["trigger"] = False
        self.assertRaises(ValueError, f6._branch, "Q2", row, values["Q2"], cam, {}, None)
        row["routes"]["Q2"]["trigger"] = False
        with patch.object(f6.recovery, "recover", side_effect=AssertionError("unauthorized measurement")):
            branch = f6._branch("Q2", row, values["Q2"], cam, {"receipt": "not eligible"}, None)
        self.assertEqual(branch["decision"], "not_requested")
        self.assertEqual(branch["final"]["model_cny"], values["Q2"]["model_cny"])
        self.assertIsNone(branch["packet_sha"])
        self.assertIsNone(branch["final"]["surface_enu"])

    def test_group_stop_and_resume(self):
        with patch.object(f6, "CAP", grounding.RESERVE):
            pin = self.run_pipeline()["manifest_sha"]
            out = self.run_pipeline(execute=True, manifest_sha=pin)
            self.assertEqual(out["outcomes"]["Q2"], {"budget_incomplete": 1})
            self.assertEqual(self.run_pipeline(verify=True, manifest_sha=pin), out)
            self.assertEqual(len(self.h.calls), 1)

    def test_wrong_asks_changed_prediction_and_misregistered_pose_abort(self):
        pin = self.run_pipeline()["manifest_sha"]
        for target in (self.env.r3/(self.key+".json"), self.env.q2/(self.key+".json"),
                       self.env.q6/(self.key+".json"), self.env.asks/(self.key+".json")):
            before = target.read_bytes()
            target.write_bytes(before+b" ")
            with self.assertRaises(ValueError):
                self.run_pipeline(execute=True, manifest_sha=pin)
            target.write_bytes(before)
        meta = f6._load(self.second/"sensor.json")
        meta["first_body_enu"][1] += 1.
        meta["last_body_enu"][1] += 1.
        write_json(self.second/"sensor.json", meta)
        with self.assertRaises(ValueError):
            self.run_pipeline(execute=True, manifest_sha=pin)
        self.assertEqual(self.h.calls, [])


class PhysicalGeometry(unittest.TestCase):
    def test_real_recovery_endpoint_and_false_index(self):
        first = CameraModel(1_000_000_000, 512, 512, [[256., 0, 255.5], [0, 256., 255.5], [0, 0, 1.]],
                            [0., 0., 0.], np.eye(3), "view")
        second = replace(first, origin=[.5, 0., 0.], stamp_ns=2_000_000_000)
        xyz = [[.5+x, y, 5.] for x in np.arange(-.4, .41, .08) for y in np.arange(-.4, .41, .08)]
        xyz += [[.5+x, y, 8.] for x in (-2., 2.) for y in np.arange(-1., 1., .1)]
        cloud = Cloud(1_950_000_000, xyz, second.origin)
        packet = (dict(camera=0), second, (cloud,), {})
        baseline = dict(box=[450, 400, 650, 600], surface_enu=None, range_m=None)
        receipt = dict(box=[400, 400, 600, 600], digest="new", ledger_id=[1, 2], status="ok")
        result, evidence, ms = f6._recover(first, baseline, packet, receipt, [1, 2])
        self.assertEqual(result["surface_enu"], cloud.points_enu[evidence["selected_row"]].tolist())
        self.assertGreaterEqual(ms, 0.)

        def forged(camera, box, current, votes, *, evidence):
            evidence.update(scan_ns=cloud.stamp_ns, selected_row=1, views=votes)
            return hit(cloud.points_enu[0], .9, votes)

        with patch.object(f6.recovery, "recover", side_effect=forged), self.assertRaises(ValueError):
            f6._recover(first, baseline, packet, receipt, [1, 2])
        with self.assertRaises(ValueError):
            f6._recover(first, result, packet, receipt, [1, 2])
