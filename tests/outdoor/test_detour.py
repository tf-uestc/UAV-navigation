"""Use the delivered C++ directly. Optional local specimens are explicitly D-only."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[2]
FOLDER = ROOT / "external/ego-planner"
PATCH = FOLDER / "outdoor-detour.patch"
PRIOR = ("outdoor-grid", "outdoor-rolling", "outdoor-witness", "outdoor-prefix",
         "outdoor-odom-cause", "outdoor-clock-wait")
FSM = "src/planner/plan_manage/src/ego_replan_fsm.cpp"
HEADER = "src/planner/plan_manage/include/plan_manage/outdoor_detour.h"


def sections():
    parts = PATCH.read_text(encoding="utf8").split("diff --git ")[1:]
    return {part.splitlines()[0].split(" b/")[1]: part.split("\n", 1)[1] for part in parts}


class Patch(unittest.TestCase):
    def test_new_header_and_only_additions_before_ego_and_in_diagnostics(self):
        files = sections()
        self.assertEqual(set(files), {HEADER, FSM})
        rows = files[FSM].splitlines()
        self.assertFalse(any(row.startswith("-") and not row.startswith("---") for row in rows))
        additions = "\n".join(row[1:] for row in rows if row.startswith("+"))
        self.assertIn("if (smooth_ && managed_ && require_known_space_ && polynomial && !flag_randomPolyTraj", additions)
        self.assertIn("map->isKnownFree(cell)", additions)
        self.assertIn("map->getInflateOccupancy(x) == 1", additions)
        self.assertIn("PolynomialTraj::one_segment_traj_gen", additions)
        self.assertIn("guide.timed_out || expired() || !managedMapReady()", additions)
        self.assertIn('managedStop("FAILED", "stale_rolling_solve", false)', additions)
        self.assertIn("if (guide.lead >= 0.)", additions)
        for word in ("publish(", "isUnknown(", "managedSpaceViolation", "global_data_",
                     "start_body_half_size_", "end_pt_ =", "planning_horizen_ =", "pp_.max_vel_ ="):
            self.assertNotIn(word, additions)

    @unittest.skipUnless(os.environ.get("UAV_DETOUR_EGO_BASE"), "optional eight-patch EGO source")
    def test_clean_stack_and_unchanged_native_paths(self):
        with tempfile.TemporaryDirectory() as scratch:
            tree = Path(scratch) / "ego"
            shutil.copytree(os.environ["UAV_DETOUR_EGO_BASE"], tree, ignore=shutil.ignore_patterns(".git"))
            env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(Path(scratch).resolve()))

            def apply(path):
                for flags in (["--check"], []):
                    subprocess.run(["git", "apply", *flags, str(path)], cwd=tree, env=env, check=True)

            for name in PRIOR:
                apply(FOLDER / (name + ".patch"))
            original = (tree / FSM).read_text(encoding="utf8")
            self.assertIn("E2 measured horizon", original)
            apply(PATCH)
            self.assertTrue((tree / HEADER).is_file())
            patched = (tree / FSM).read_text(encoding="utf8")
            # The only excised code either runs in the guarded deterministic E2
            # branch, or inspects its local report, whose default lead is -1.
            self.assertIn("outdoor_detour::propose", patched)
            text = patched.replace("#include <plan_manage/outdoor_detour.h>\n", "")
            i, j = text.index("    outdoor_detour::Report guide;"), text.index("    bool plan_success =\n")
            text = text[:i] + text[j:]
            i = text.index("      if (guide.lead >= 0.)")
            j = text.index("      const double elapsed = (ros::WallTime::now() - begin)", i)
            self.assertEqual(text[:i] + text[j:], original)


def replay_inputs(folder, scratch):
    """One file per bound published curve. Never simulate a missing fifth binding."""
    from tools.outdoor import flight_score, witness

    rows = [json.loads(row) for row in (folder / "events.jsonl").read_bytes().splitlines()]
    config = flight_score.one(rows, "map_config")["settings"]
    assert config["fsm/outdoor_rolling"] == "E2"
    local_goal = flight_score.one(rows, "rolling_request")["local_goal"]
    curves = {row["trajectory"]: row for row in flight_score.events_of(rows, "raw_spline")
              if not row["emergency"]}
    origin = flight_score._pva(curves[1], curves[1]["start_ns"])[0]
    launch = ElementTree.parse(ROOT / "adapters/airsim/planner.launch")
    emergency = float(launch.find(".//param[@name='/ego_planner_node/fsm/emergency_time_']").get("value"))
    files = []
    log, = (folder / "witness").glob("*.ogw")
    for binding in witness.Witness(log):
        if not isinstance(binding, witness.Binding):
            continue
        idx = binding.metadata["trajectory"]
        assert idx == len(files)+1
        raw = curves[idx]
        _, knots = flight_score._spline(raw)
        p, v, a = flight_score._pva(raw, raw["start_ns"])
        end = raw["start_ns"]+int((knots[-4]-knots[3])*1e9)
        q, w, _ = flight_score._pva(raw, end)
        meta = binding.grid.metadata
        values = (*meta["origin"], *meta["lo"], *meta["shape"], *origin, *local_goal,
                  *p, *v, *a, *q, *w, config["fsm/planning_horizon"], config["manager/max_vel"],
                  config["manager/max_acc"], meta["resolution"], emergency)
        path = scratch / (folder.name+"-"+str(idx)+".dat")
        path.write_bytes((" ".join(map(str, values))+"\n").encode("ascii")+binding.grid.voxels.tobytes())
        files.append(path)
    assert len(files) == len(curves)
    return files


@unittest.skipUnless(shutil.which("g++"), "C++14 compiler not found")
class Kernel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        work = tempfile.TemporaryDirectory()
        cls.addClassCleanup(work.cleanup)
        cls.tmp = Path(work.name)
        head = sections()[HEADER].split("@@\n", 1)[1]
        lines = [row[1:] for row in head.splitlines() if row.startswith("+")]
        (cls.tmp / "outdoor_detour.h").write_text("\n".join(lines)+"\n", encoding="ascii")
        shutil.copyfile(Path(__file__).with_name("detour_cases.cpp"), cls.tmp / "cases.cpp")
        cls.exe = cls.tmp / "cases.exe"
        subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-pedantic", "-Werror",
                        "-O2", "cases.cpp", "-o", cls.exe.name], cwd=cls.tmp, check=True)

    def test_mirror_shadow_deadline_and_boundary_cases(self):
        subprocess.run([str(self.exe)], cwd=self.tmp, check=True, timeout=15)

    @unittest.skipUnless(os.environ.get("UAV_DETOUR_D"), "optional ddetour01 and dforest01")
    def test_original_d_bound_grid_and_boundary_replay(self):
        base = Path(os.environ["UAV_DETOUR_D"])
        for name, expected in (("ddetour01", 4), ("dforest01", 17)):
            files = replay_inputs(base / name, self.tmp)
            self.assertEqual(len(files), expected)
            result = subprocess.check_output([str(self.exe), *map(str, files)], cwd=self.tmp,
                                             timeout=30, text=True).splitlines()
            self.assertEqual(len(result), expected)
            if name == "ddetour01":
                self.assertGreater(float(result[2].split()[4])*float(result[3].split()[4]), 0.)
            for index, row in enumerate(result, 1):
                if name == "ddetour01" and index >= 3:
                    self.assertEqual(row.split()[0], "inflated_ahead", row)
                    self.assertGreaterEqual(float(row.split()[5]), .2, row)
                    if index == 3:
                        self.assertGreater(float(row.split()[1]), 2., row)
                else:
                    self.assertEqual(row.split()[0], "clear", row)


if __name__ == "__main__":
    unittest.main()
