"""Test the precise E2 build order, deterministic guide and its unchanged rollback."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from tests.outdoor.test_detour_extent import sources, apply, FOLDER, HEADER, FSM, BASE, replay_inputs

BEND=FOLDER/"outdoor-detour-bend.patch"


def compile_bend(tmp):
    sources(tmp)
    tree=tmp/"ego"
    apply(tree,BEND,*([] if BASE else ["--include="+HEADER]))
    if BASE:
        src=(tree/FSM).read_text(encoding="utf8")
        for text in ("elapsed > 0.25","seconds <= 0.045","angled_probes=",
                     "managedSpaceViolation(0., true, odom_pos_)"):
            if text not in src:
                raise ValueError("wrong guard "+text)
    shutil.copyfile(tree/HEADER,tmp/"outdoor_detour.h")
    whole=Path(__file__).with_name("detour_cases.cpp").read_text(encoding="utf8")
    (tmp/"detour_fixtures.h").write_text(whole.split("int main(",1)[0],encoding="utf8")
    shutil.copyfile(Path(__file__).with_name("detour_bend_cases.cpp"),tmp/"bend.cpp")
    flags=["g++","-std=c++14","-Wall","-Wextra","-pedantic","-Werror","-O2"]
    subprocess.run([*flags,"bend.cpp","-o","bend.exe"],cwd=tmp,check=True)
    return flags


@unittest.skipUnless(shutil.which("g++"), "C++14 compiler not found")
class Bend(unittest.TestCase):
    def test_empty_first_pass_and_curve(self):
        with tempfile.TemporaryDirectory() as name:
            tmp=Path(name)
            flags=compile_bend(tmp)
            subprocess.run([str(tmp/"bend.exe")],check=True,cwd=tmp,timeout=30)
            sample=os.environ.get("UAV_BEND_D")
            if not sample:
                return
            run=Path(sample)
            self.assertEqual(run.name,"d-panel-002-e2")
            files=replay_inputs(run,tmp)
            self.assertEqual(len(files),6)
            shutil.copyfile(Path(__file__).with_name("detour_cases.cpp"),tmp/"main.cpp")
            subprocess.run([*flags,"main.cpp","-o","replay.exe"],cwd=tmp,check=True)
            result=subprocess.check_output([str(tmp/"replay.exe"),*map(str,files)],
                                             cwd=tmp,text=True,timeout=30).splitlines()
            print("D2b56 same-boundary diagnostics",result)
            self.assertEqual(len(result),6)
            self.assertEqual(result[3].split()[0],"curved_ribbon")
