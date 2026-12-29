"""Keep missing tasks out of reported results and validate release boundaries."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
import base64
import json
import xml.etree.ElementTree as ET

import numpy as np

from tools.experiments.ego_phase4 import archive, cases, cohort, compare, figures, frontiers, viewer
from tools.experiments.ego_report.archive import packet


class PublicationTests(TestCase):
    def test_archive_design(self):
        self.assertEqual(len(archive.EXPECTED), 72)
        self.assertEqual(len(archive.ALL_IDS), 204)
        self.assertTrue(archive.EXPECTED <= archive.ALL_IDS)
        self.assertEqual(len(archive.PLOTS), 52)
        self.assertEqual(len(compare.CONTRASTS)*sum(map(len, compare.SPLITS.values())), 510)
        self.assertEqual(len(archive.PUBLIC), 68)
        self.assertFalse(any(x.endswith((".jpg", ".xz", ".db")) for x in archive.PUBLIC))
        self.assertNotIn("private", "/".join(archive.BASIC))
        with self.assertRaises(ValueError):
            archive.nameset([], {}, 0)

    def test_label_separation(self):
        self.assertNotIn("reply", viewer.STEPS)
        self.assertNotIn("first_raw", viewer.STEPS)
        self.assertNotIn("folder", viewer.ROWS)
        self.assertNotIn("request_id", viewer.ROWS)
        self.assertNotIn("details", viewer.ROWS)
        with self.assertRaises(ValueError):
            viewer.pack(dict(rows=[]), [], [], False)

    def test_escaping(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            label = "</script><script>throw Error(101)</script> & A"
            doc = dict(rows=[], photos=[], test=label)
            viewer.render(folder/"index.html", doc)
            raw = (folder/"index.html").read_bytes()
            self.assertNotIn(label.encode(), raw)
            self.assertEqual(packet(raw)["test"], label)
            figures.svg(folder/"plot.svg", [figures.text(0, 10, label)], 100, 50, label)
            root = ET.parse(folder/"plot.svg").getroot()
            self.assertEqual(root[0].text, label)

    def test_no_image_request_from_strict_15(self):
        rows = []
        steps = []
        for i in range(51):
            for k in cohort.ARMS:
                job = "%s-%02d" % (k, i)
                rows.append(dict(job_id=job, arm=k, episode=i, name="toy", sr=0, collision=0,
                                 changed_episode=0, unknown_plans=1, planner_end=0, missed=0,
                                 distance_end=0, dts=31, path_m=3))
                steps.append(dict(arm=k, episode=i, job_id=job, step="step-000", view=2,
                                  verified=True, capture_s=1, d0_m=31, action="check"))
        toy = dict(rows=rows, steps=steps, changes=[])
        examples = cases.choose(toy)
        frames = cases.frame_requests(toy, examples)
        self.assertTrue(all(i["episode"] in cohort.TASKS for i in examples+frames))
        self.assertEqual(len(examples)*2, len(frames))
        self.assertTrue(all(f["request"].endswith("/000/2") for f in frames))

    def test_grid_decode_and_transparent_observation(self):
        def encode(value):
            return base64.b64encode(np.packbits(value).tobytes()).decode("ascii")
        example = dict(size=201, res=.5, observed=40401, bits=encode(np.ones(40401, dtype=np.uint8)),
                       local_wall=encode(np.zeros(625, dtype=np.uint8)), total_wall=0,
                       local_known=encode(np.ones(625, dtype=np.uint8)), total_known=40401)
        info, code = frontiers.examine(example)
        self.assertEqual(info["open_neighbors"], 4)
        self.assertEqual(info["blocked_origin"], 0)
        self.assertEqual(len(code), 625)
        with self.assertRaises(ValueError):
            frontiers.examine(dict(example, total_known=0))
        with self.assertRaises(ValueError):
            frontiers.examine(dict(example, local_known=""))
