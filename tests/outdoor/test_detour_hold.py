"""Build the delivered continuation. Optional diagnostics accept only fixed D panels."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from tests.outdoor.test_detour_extent import sources, apply, FOLDER, HEADER, FSM, BASE, replay_inputs
from tests.outdoor.test_detour_bend import BEND

HOLD = FOLDER/"outdoor-detour-hold.patch"


def prepare(tmp):
    sources(tmp)
    tree = tmp/"ego"
    for item in (BEND,HOLD):
        apply(tree,item,*([] if BASE else ["--include="+HEADER]))
    if BASE:
        fsm = (tree/FSM).read_text(encoding="utf8")
        after = fsm[fsm.index("if (const char *reason = managedSpaceViolation(0., true, odom_pos_))"):]
        if not (after.index("guide.parallel && guide.selected") < after.index("parallel_guard") <
                after.index('log_guard("clear"') < after.index("/* publish traj */")):
            raise ValueError("guard placement or publication changed")
        if after.index('managedStop("FAILED", "parallel_guard"') > after.index('detail();'):
            raise ValueError("blocking log before revocation")
    shutil.copyfile(tree/HEADER,tmp/"outdoor_detour.h")
    whole=Path(__file__).with_name("detour_cases.cpp").read_text(encoding="utf8")
    (tmp/"detour_fixtures.h").write_text(whole.split("int main(",1)[0],encoding="utf8")
    shutil.copyfile(Path(__file__).with_name("detour_hold_cases.cpp"),tmp/"hold.cpp")
    flags = ["g++","-std=c++14","-Wall","-Wextra","-pedantic","-Werror","-O2"]
    subprocess.run([*flags,"hold.cpp","-o","hold.exe"],cwd=tmp,check=True)
    return flags


@unittest.skipUnless(shutil.which("g++"), "requires C++14 compiler")
class Parallel(unittest.TestCase):
    def test_same_side_and_original_rollback(self):
        with tempfile.TemporaryDirectory() as name:
            tmp = Path(name)
            flags = prepare(tmp)
            subprocess.run([str(tmp/"hold.exe")],cwd=tmp,check=True,timeout=90)
            base = os.environ.get("UAV_PARALLEL_D")
            if not base:
                return
            shutil.copyfile(Path(__file__).with_name("detour_cases.cpp"),tmp/"main.cpp")
            subprocess.run([*flags,"main.cpp","-o","replay.exe"],cwd=tmp,check=True)
            for group in ("D2b50","D2b53","D2b56","D2b64"):
                station=Path(base)/group/"runs"/"d-panel-002-e2"
                items=replay_inputs(station,tmp)
                lines=subprocess.check_output([str(tmp/"replay.exe"),*map(str,items)],
                                              cwd=tmp,text=True,timeout=60).splitlines()
                self.assertEqual(len(lines),len(items))
                print(group, "bound only", [line.split()[:6]+[line.split()[-1]] for line in lines])
                if group == "D2b64":
                    # These are earlier fixed D observations. A new flight
                    # will have different sensor readings and states.
                    self.assertEqual(len(lines),6)
                    self.assertEqual([s.split()[0] for s in lines],
                                     ["clear","clear","expanded_ribbon"]+["parallel_ribbon"]*3)
                    for line in lines[3:]:
                        self.assertLess(float(line.split()[4]),0.)
                for line in lines:
                    if line.startswith("parallel_ribbon"):
                        self.assertGreaterEqual(float(line.split()[5]), .2-1.e-8)
