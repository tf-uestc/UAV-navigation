"""Offline check for native reference updates and prior D-only geometry."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from tests.outdoor.test_detour_hold import FOLDER, BASE, HEADER, FSM, BEND, HOLD, sources, apply, replay_inputs


SHIFT = FOLDER/"outdoor-detour-shift.patch"


def prepare(tmp):
    sources(tmp)
    tree = tmp/"ego"
    for item in (BEND,HOLD,SHIFT):
        apply(tree,item,*([] if BASE else ["--include="+HEADER]))
    if BASE:
        fsm = (tree/FSM).read_text(encoding="utf8")
        body = fsm[fsm.index("bool EGOReplanFSM::callReboundReplan("):]
        chain = ["!getLocalTarget()", "outdoor_detour::propose(", "last_progress_time_ = entry_progress",
                 "planGlobalTrajWaypoints(", "planner_manager_->reboundReplan(",
                 "managedSpaceViolation(0., true, odom_pos_)", "if (guide.parallel && guide.selected)",
                 "log_guard(\"clear\"", "/* publish traj */", "bspline_pub_.publish(bspline);",
                 "grid_map_->witnessSpline(witness", "commitReference("]
        points = [body.index(x) for x in chain]
        if points != sorted(points):
            raise ValueError("splice validation or publication changed")
    shutil.copyfile(tree/HEADER,tmp/"outdoor_detour.h")
    whole = Path(__file__).with_name("detour_cases.cpp").read_text(encoding="utf8")
    (tmp/"detour_fixtures.h").write_text(whole.split("int main(",1)[0],encoding="utf8")
    shutil.copyfile(Path(__file__).with_name("detour_shift_cases.cpp"),tmp/"test.cpp")
    flags = ["g++","-std=c++14","-Wall","-Wextra","-pedantic","-Werror","-O2"]
    subprocess.run([*flags,"test.cpp","-o","test.exe"],cwd=tmp,check=True)
    return whole, flags


@unittest.skipUnless(shutil.which("g++"), "requires C++14 compiler")
class Shift(unittest.TestCase):
    @unittest.skipUnless(BASE and os.environ.get("UAV_GLOBAL_PREFIX"),"requires installed ROS/EGO")
    def test_native_reference(self):
        with tempfile.TemporaryDirectory() as name:
            tmp = Path(name)
            prepare(tmp)
            source = (tmp/"ego"/FSM).with_name("planner_manager.cpp").read_text(encoding="utf8")
            start = source.index("bool EGOPlannerManager::planGlobalTrajWaypoints(")
            stop = source.index("bool EGOPlannerManager::planGlobalTraj(",start)
            (tmp/"method.inc").write_text(source[start:stop],encoding="utf8")
            shutil.copyfile(Path(__file__).with_name("detour_native_reference.cpp"),tmp/"reference.cpp")
            prefix=Path(os.environ["UAV_GLOBAL_PREFIX"]).resolve()
            subprocess.run(["g++","-O1","-std=c++14","-I"+str(prefix/"include"),
                            "-I/opt/ros/noetic/include","-I/usr/include/eigen3","reference.cpp",
                            "-L"+str(prefix/"lib"),"-L/opt/ros/noetic/lib","-ltraj_utils",
                            "-lbspline_opt","-lroscpp","-lrostime","-lrosconsole","-o","reference"],
                           cwd=tmp,check=True)
            subprocess.run([str(tmp/"reference")],cwd=tmp,timeout=60,check=True)

    def test_candidate_and_rollback(self):
        with tempfile.TemporaryDirectory() as name:
            tmp = Path(name)
            whole,flags = prepare(tmp)
            subprocess.run([str(tmp/"test.exe")],cwd=tmp,check=True,timeout=90)
            base = os.environ.get("UAV_SHIFT_D")
            if not base:
                return
            # The prior logs do not record every native progress anchor.
            # Approximate the old anchor by orthogonal projection on the task
            # axis. The probe never grants execution authority.
            replay = whole.replace("auto report = r.solve(read);", """
  V a = (l.goal-l.origin)/(l.goal-l.origin).norm();
  const V anchor = l.origin+a*(l.position-l.origin).dot(a);
  auto report = detour::propose(l,r.q,r.w,read,seed,[](){return false;},&anchor);
  std::cout << (report.shift_reject?report.shift_reject:"none") << " ";
""")
            (tmp/"replay.cpp").write_text(replay,encoding="utf8")
            subprocess.run([*flags,"replay.cpp","-o","replay.exe"],cwd=tmp,check=True)
            for group in ("D2b50","D2b53","D2b56","D2b64","D2b69"):
                station=Path(base)/group/"runs"/"d-panel-002-e2"
                items=replay_inputs(station,tmp)
                lines=subprocess.check_output([str(tmp/"replay.exe"),*map(str,items)],
                                              cwd=tmp,text=True,timeout=60).splitlines()
                self.assertEqual(len(lines),len(items))
                print(group,"bound only", [line.split()[:7]+[line.split()[-1]] for line in lines])
                if group=="D2b69":
                    self.assertEqual(lines[4].split()[1],"shifted_ribbon")
                    self.assertLess(float(lines[4].split()[5]),0.)
                for line in lines:
                    if "shifted_ribbon" in line:
                        self.assertGreaterEqual(float(line.split()[6]),.2-1.e-8)
                        self.assertLessEqual(abs(float(line.split()[5])),3.+1.e-8)
