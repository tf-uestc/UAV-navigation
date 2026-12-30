"""Replay the delivered E2 extension offline. External samples are D-only."""
import json
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import tempfile
import unittest

from tests.outdoor.test_detour import FOLDER, PRIOR, PATCH, HEADER, FSM, replay_inputs, sections

EXTENT = FOLDER / "outdoor-detour-extent.patch"
BASE = os.environ.get("UAV_DETOUR_EGO_BASE")
DEVELOPMENT = os.environ.get("UAV_DETOUR_D")


def apply(tree, path, *selection):
    env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(tree.parent.resolve()))
    for check in (["--check"], []):
        subprocess.run(["git", "apply", *check, *selection, str(path)], cwd=tree, env=env, check=True)


def sources(tmp):
    tree = tmp / "ego"
    if BASE:
        shutil.copytree(BASE, tree, ignore=shutil.ignore_patterns(".git"))
        for path in [*(FOLDER / (name + ".patch") for name in PRIOR), PATCH]:
            apply(tree, path)
        before = (tree / FSM).read_text(encoding="utf8")
    else:
        (tree / HEADER).parent.mkdir(parents=True)
        lines = sections()[HEADER].split("@@\n", 1)[1].splitlines()
        (tree / HEADER).write_text("".join(s[1:]+"\n" for s in lines if s.startswith("+")), encoding="ascii")
        before = None
    shutil.copyfile(tree / HEADER, tmp / "inner_only.h")
    apply(tree, EXTENT, *([] if BASE else ["--include=" + HEADER]))
    shutil.copyfile(tree / HEADER, tmp / "outdoor_detour.h")
    if BASE:
        after = (tree / FSM).read_text(encoding="utf8")
        body = after.split("  bool EGOReplanFSM::getLocalTarget()", 1)[1]
        projection = body[body.index("    double t;"):body.index("    if ((end_pt_ - local_target_pt_).norm() <")]
        (tmp / "native_projection.inc").write_text(projection, encoding="utf8")
        return before, after
    return None, None


def compile_cases(tmp):
    source = Path(__file__).with_name("detour_cases.cpp").read_text(encoding="utf8")
    (tmp / "detour_fixtures.h").write_text(source.split("int main(", 1)[0], encoding="utf8")
    shutil.copyfile(Path(__file__).with_name("detour_extent_cases.cpp"), tmp / "extent.cpp")
    flags = ["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2"]
    subprocess.run([*flags, *(["-DNATIVE_PROJECTION"] if BASE else []),
                    "extent.cpp", "-o", "extent.exe"], cwd=tmp, check=True)
    if DEVELOPMENT:
        # Compile the original replay routine and header independently.
        old = source[:source.index("void cases()")] + source[source.index("void replay("):]
        old = old.replace('"outdoor_detour.h"', '"inner_only.h"').replace("if (argc == 1) cases();", "if (argc == 1) return 1;")
        (tmp / "inner.cpp").write_text(old, encoding="utf8")
        subprocess.run([*flags, "inner.cpp", "-o", "inner.exe"], cwd=tmp, check=True)


def unbound_neighbour(folder, fourth, tmp):
    """Never make a missing publication into an OGW binding."""
    from tools.outdoor import flight_score, witness
    rows = [json.loads(row) for row in (folder / "events.jsonl").read_bytes().splitlines()]
    curves = {r["trajectory"]: r for r in flight_score.events_of(rows, "raw_spline") if not r["emergency"]}
    plans = {r["trajectory"]: r for r in flight_score.events_of(rows, "rolling_plan")}
    assert set(curves) == {1, 2, 3, 4} and set(plans) == {1, 2, 3, 4, 5}
    assert flight_score.one(rows, "rolling_brake")["reason"] == "occupied_trajectory"
    splice = plans[5]["splice_ns"]
    nearest, following, bound = None, None, {}
    log, = (folder / "witness").glob("*.ogw")
    for record in witness.Witness(log):
        if isinstance(record, witness.Binding):
            assert record.grid.metadata["scan_ns"] == record.metadata["scan_ns"]
            bound[record.metadata["trajectory"]] = record.grid.metadata["seq"]
        elif record.metadata["fusion_ros_ns"] <= splice:
            nearest = record
        elif following is None:
            following = record
    assert bound == {1: 33, 2: 65, 3: 84, 4: 102}
    meta = nearest.metadata
    assert meta["seq"] == 125 and following.metadata["seq"] == 126
    assert 0 < splice - meta["fusion_ros_ns"] < 100_000_000
    assert 0 < following.metadata["fusion_ros_ns"] - splice < 100_000_000
    # The splice PVA comes from the predecessor. Only a rounded goal and
    # tangent are printed for the unpublished candidate.
    p, v, a = flight_score._pva(curves[4], splice)
    lines = (folder / "planner.log").read_text(encoding="utf8", errors="replace").splitlines()
    goals = [row[5:] for row in lines if row.startswith("goal:")]
    assert len(goals) == 5
    q, w = ([float(f) for f in part.split()] for part in goals[-1].split(","))
    assert len(q) == len(w) == 3
    with fourth.open("rb") as stream:
        prior = stream.readline().split()
    assert len(prior) == 35 and float(prior[-2]) == meta["resolution"]
    values = (*meta["origin"], *meta["lo"], *meta["shape"], *map(float, prior[9:15]),
              *p, *v, *a, *q, *w, *map(float, prior[-5:]))
    path = tmp / "unbound-nearest-125.dat"
    path.write_bytes((" ".join(map(str, values))+"\n").encode("ascii")+nearest.voxels.tobytes())
    return path


class Scope(unittest.TestCase):
    def test_guard_revokes_before_observing_or_logging(self):
        rows = EXTENT.read_text(encoding="utf8").split("diff --git ")[2].splitlines()
        code = "\n".join(s[1:] for s in rows if s.startswith((" ", "+")))
        violation = code.split("if (const char *reason = managedSpaceViolation(0., true, odom_pos_))", 1)[1]
        self.assertRegex(violation, r'^\s*\{\s*managedStop\("FAILED", reason, false\);')
        self.assertLess(violation.index("managedStop("), violation.index("witnessCheckpoint()"))
        self.assertLess(violation.index("managedStop("), violation.index("log_guard(reason"))
        before, after = violation.split('log_guard("clear", witness.scan_ns);')
        self.assertRegex(before, r'if \(stale_guard\(\)\)\s*\{\s*managedStop\(')
        self.assertLess(before.index('managedStop("FAILED", "stale_rolling_solve"'),
                        before.index('log_guard("stale_rolling_solve"'))
        self.assertRegex(after, r'^\s*if \(stale_guard\(\)\)\s*\{\s*managedStop\(')
        self.assertIn("guard_scan_state=", code)
        self.assertIn('(!guide_scan_ns || !scan_ns) ? "unavailable"', code)
        self.assertIn('guide_scan_ns == scan_ns ? "same" : "changed"', code)

    def test_only_two_native_files_and_no_new_authority(self):
        pieces = EXTENT.read_text(encoding="utf8").split("diff --git ")[1:]
        self.assertEqual([s.splitlines()[0].split(" b/")[1] for s in pieces], [HEADER, FSM])
        added = "\n".join(r[1:] for r in pieces[1].splitlines() if r.startswith("+"))
        for key in ("inner_first_reject=", "outer_first_reject=", "outer_probes=",
                    "guard_scan_ns=", "guarded_total_ms=", "session=", "outer_window_ms="):
            self.assertIn(key, added)
        for key in ("publish(", "global_data_", "end_pt_", "max_vel_", "getLocalTarget(",
                    "local_target_pt_", "reboundReplan(", "isUnknown(", "witnessSpline("):
            self.assertNotIn(key, added)


@unittest.skipUnless(shutil.which("g++"), "C++14 compiler unavailable")
class Kernel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch = tempfile.TemporaryDirectory()
        cls.addClassCleanup(scratch.cleanup)
        cls.tmp = Path(scratch.name)
        cls.before, cls.after = sources(cls.tmp)
        compile_cases(cls.tmp)

    @unittest.skipUnless(BASE, "optional eight-patch EGO source")
    def test_full_stack_native_projection_guards_and_publication(self):
        before, after = self.before, self.after
        for marker in ("      auto info = &planner_manager_->local_data_;",
                       "  bool EGOReplanFSM::getLocalTarget()"):
            self.assertEqual(before[before.index(marker, before.index("    outdoor_detour::Report guide;")):],
                             after[after.index(marker, after.index("    outdoor_detour::Report guide;")):])
        i = before.index("    outdoor_detour::Report guide;")
        self.assertEqual(before[:i], after[:i])
        for key in ("smooth_ && managed_ && require_known_space_ && polynomial && !flag_randomPolyTraj",
                    "guide.timed_out || expired() || !managedMapReady()", "seconds <= 0.045",
                    "planner_manager_->reboundReplan(", "managedSpaceViolation(0., true, odom_pos_)",
                    "planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) != 0"):
            self.assertGreater(before.count(key), 0)
            self.assertEqual(before.count(key), after.count(key))
        self.assertEqual(before.count("elapsed > 0.25") + 1, after.count("elapsed > 0.25"))

    def test_inner_equivalence_outer_limits_projection_timeouts_and_transforms(self):
        subprocess.run([str(self.tmp / "extent.exe")], cwd=self.tmp, check=True, timeout=45)

    def replay(self, files):
        def call(exe):
            rows = subprocess.check_output([str(self.tmp / exe), *(f.name for f in files)],
                                           cwd=self.tmp, text=True, timeout=45).splitlines()
            self.assertEqual(len(rows), len(files))
            return [row.split() for row in rows]
        return call("inner.exe"), call("extent.exe")

    @unittest.skipUnless(DEVELOPMENT, "optional D-only OGW specimens")
    def test_bound_84_102_and_separate_unbound_125(self):
        folder = Path(DEVELOPMENT) / "d-panel-002-e2.trace"
        bound = replay_inputs(folder, self.tmp)
        self.assertEqual(len(bound), 4)
        neighbour = unbound_neighbour(folder, bound[-1], self.tmp)
        old, new = self.replay([*bound, neighbour])
        for i in (0, 1, 3, 4):
            self.assertEqual(old[i][:-1], new[i][:-1])
        self.assertEqual(old[2][0], "no_measured_ribbon")
        self.assertEqual(old[2][2:4], ["26", "0"])
        self.assertEqual(new[2][0], "expanded_ribbon")
        self.assertEqual(new[2][2:6], ["32", "1", "-1.6", "0.2"])
        self.assertAlmostEqual(float(new[2][1]), 3.64, places=4)
        self.assertEqual(new[3][0], "inflated_ahead")
        self.assertEqual(new[3][3:6], ["2", "0.9", "0.2"])
        self.assertEqual(new[4][0], "no_measured_ribbon")
        self.assertEqual(new[4][2:4], ["13", "0"])
        self.assertAlmostEqual(float(new[4][1]), 1.8, places=4)
        for stage, repeats in zip(("original", "extended"), self.replay([bound[2]] * 50)):
            self.assertTrue(all(r[:-1] == repeats[0][:-1] for r in repeats))
            durations = sorted(float(r[-1]) for r in repeats)
            print("seq84", stage, "n=50 standalone kernel ms median/p95/max",
                  statistics.median(durations), durations[47], durations[-1])

    @unittest.skipUnless(DEVELOPMENT, "optional two completed D-only records")
    def test_earlier_d_successes_unchanged(self):
        for name in ("ddetour02", "ddetour03"):
            bound = replay_inputs(Path(DEVELOPMENT) / name, self.tmp)
            self.assertEqual(len(bound), 9)
            old, new = self.replay(bound)
            for i, (a, b) in enumerate(zip(old, new), 1):
                self.assertEqual(a[:-1], b[:-1], (name, i))
                if 3 <= i <= 8:
                    self.assertEqual(b[0], "inflated_ahead")
                    self.assertLess(float(b[4]), 0.)


if __name__ == "__main__":
    unittest.main()
