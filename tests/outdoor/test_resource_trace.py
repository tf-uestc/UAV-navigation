from pathlib import Path
import tempfile
import unittest
from tools.outdoor.resource_trace import control, entries, limits, members, sample, subtree, topology


class CpuEvidence(unittest.TestCase):
    def test_lists(self):
        self.assertEqual(members("0-2,6,8-9"),{0,1,2,6,8,9})
        for s in ["", "0,", "7-5", "1-2-3", "-1","0-1000000"]:
            with self.assertRaises(ValueError):
                members(s)

    def test_only_descendants_and_limited_evidence(self):
        with tempfile.TemporaryDirectory() as folder:
            f=Path(folder)
            for pid,parent in ((123,1),(125,124),(124,123),(99,1)):
                d=f/str(pid)
                d.mkdir()
                (d/"stat").write_text(str(pid)+" (test (worker) #) S "+str(parent)+" "+"0 "*17+"897 3 1")
                (d/"status").write_text("Name:\tworld\nPPid:\t%d\nCpus_allowed_list:\t1,3\nThreads:\t5\n"%parent)
                (d/"cmdline").write_text("not part of telemetry")
            state=entries(f)
            self.assertEqual(subtree(state,123),[123,124,125])
            self.assertEqual(limits(f/"123"),"1,3")
            self.assertEqual(sample(f,state,124),dict(pid=124,ppid=123,name="world",born=897,threads=5,cpus="1,3"))
            (f/"cpu.max").write_text("50000 100000")
            self.assertEqual(control(f),{"cpu.max":"50000 100000"})

    def test_smt_is_not_independent(self):
        with tempfile.TemporaryDirectory() as folder:
            f=Path(folder)
            for i in (1,3):
                d=f/"devices/system/cpu"/("cpu%d"%i)/"topology"
                d.mkdir(parents=True)
                (d/"physical_package_id").write_text("1")
                (d/"core_id").write_text("3")
            with self.assertRaises(ValueError):
                topology({1,3},f)
            self.assertEqual(topology({1},f),{"1":[1,3]})
