"""Check the new study without a model, GPU, annotation or network."""
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from tools.experiments.continuous import full
from tools.experiments.ego_phase3 import cohort as earlier
from tools.experiments.ego_phase4 import cohort


class Phase4(unittest.TestCase):
    def test_complement(self):
        js = cohort.jobs()
        self.assertEqual(js, cohort.jobs())
        self.assertEqual(len(js), 72)
        self.assertEqual(len({j["id"] for j in js}), 72)
        self.assertFalse({j["id"] for j in earlier.jobs()} & {j["id"] for j in js})
        self.assertEqual(set(cohort.TASKS), set(range(51)) - set(earlier.TASKS))
        self.assertEqual(Counter(j["policy"] for j in js[::2]), {"F3": 18, "L1": 18})
        for a, b in zip(js[::2], js[1::2]):
            self.assertEqual(a["episode"], b["episode"])
            self.assertEqual({a["policy"], b["policy"]}, {"F3", "L1"})
        self.assertEqual(len(full.jobs()), 255)
        self.assertEqual(len(earlier.jobs()), 60)

    def test_command(self):
        args = NS(data="a", upstream="u", ue_bin="ue", sitl_build="s", lidar=False)
        for j in cohort.jobs():
            cmd = full.command(args, j, 0, None, Path("dest"))
            self.assertEqual("--lidar" in cmd, j["policy"] == "L1")
            self.assertEqual(full.proposal(j, None), {"L1": "P1-v3", "F3": "P3-v3"}[j["policy"]])
            self.assertEqual(cmd[cmd.index("--motion")+1], "ego")
            self.assertEqual(cmd[cmd.index("--controller")+1], "px4_sitl")
            for change in (dict(variant="B1"), dict(lidar=not j["lidar"]),
                           dict(prompt="A4"), dict(episode="1"), dict(id="invalid")):
                with self.assertRaises(ValueError):
                    full.command(args, dict(j, **change), 1, None, Path("dest"))

    @patch.object(full, "read_tasks", return_value=[dict(episode_id=i) for i in range(51)])
    def test_freeze(self, _):
        with TemporaryDirectory() as out:
            args = dict(phase4=True, execute=False, limit=72, lidar=False, out=Path(out),
                        data=Path(out), wallet=Path(out)/"wallet.db")
            cfg = full.manifest(NS(**args))
            self.assertEqual(cfg["phases"], [72])
            self.assertEqual(cfg["jobs"], cohort.jobs())
            self.assertNotIn("lidar", cfg["planning_sensors"]["F3"])
            self.assertIn("lidar", cfg["planning_sensors"]["L1"])
            self.assertEqual(cfg["prior_charges"]["units"], 47421609)
            for change in (dict(phase3=True), dict(limit=60), dict(limit=71), dict(lidar=True)):
                with self.assertRaises(ValueError):
                    full.manifest(NS(**dict(args, **change)))
            (Path(out)/"winner.json").touch()
            with self.assertRaises(ValueError):
                full.manifest(NS(**args))
            with self.assertRaises(ValueError):
                cohort.check_scores(Path(out)/"winner.json")
