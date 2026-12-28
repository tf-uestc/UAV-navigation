"""Small fixtures. No live account, external services or simulator access."""
import hashlib
import dis
import io
import inspect
import json
import os
from pathlib import Path
import sqlite3
import tarfile
import tempfile
import unittest

import numpy as np

from tools.experiments.ego_report.coverage import compute, pack
from tools.experiments.ego_report.stats import exact, bootstrap, holm, paired, wilson
from tools.experiments.ego_report.evidence import safe, push, description, unpack, sources, sha
from tools.experiments.ego_report.metrics import failure, recovery, boundaries
from tools.experiments.ego_report.framecheck import measure
from tools.experiments.ego_support.ready import admission, extended
from tools.experiments.ego_support import dispatch
from tools.experiments.continuous import full


class Integrity(unittest.TestCase):
    def test_dispatch_waits_for_previous_decrease(self):
        self.assertFalse(dispatch.saturated(100.,3,2))
        self.assertTrue(dispatch.saturated(99.,2,2))
        self.assertFalse(dispatch.saturated(98.9,3,3))
        self.assertTrue(dispatch.saturated(99.,3,3))

    def test_dispatch_protocol_equivalence(self):
        variant=inspect.getsource(dispatch.run)
        restored=variant.replace("saturated(stats[\"cpu_pct\"],len(running),cap)",'stats["cpu_pct"]>=99')
        restored=restored.replace(",\n           dispatcher_sha256=SHA,adapter_sha256=ready.SHA","")
        self.assertEqual(restored,inspect.getsource(full.run))
        for op in dis.get_instructions(full.run):
            if op.opname=="LOAD_GLOBAL" and op.argval in vars(full):
                self.assertIs(vars(full)[op.argval],vars(dispatch)[op.argval])

    def test_rotation_diagnostic(self):
        tr=[dict(ned=[0.,i,-2.],local_enu=[i,0.,2.]) for i in range(11)]
        reg=[dict(event="registered",transform=[[0,-1,0],[1,0,0],[0,0,1]],translation=[0,0,0])]
        a,track=measure(reg,tr,[[10,0,2]])
        self.assertEqual(a["registration_deg"],90.)
        self.assertEqual(a["fit_rotation_deg"],-90.)
        self.assertEqual(a["raw_delta_rms_xy_m"],0.)
        self.assertEqual(a["fit_residual_deg"],0.)
        self.assertTrue(a["end_error_m"]>14)
        self.assertEqual(track[-1].tolist(),[0.,10.,2.])
        short,_=measure(reg,tr[:3],[[10,0,2]])
        self.assertIsNone(short["fit_rotation_deg"])

    def test_trigger_is_not_a_forced_pick(self):
        x=recovery("B9","visit","direct",dict(events=["model_abstention","local_escape","repaired"]))
        self.assertEqual(x,(True,True,True,True,False,False))
        self.assertEqual(recovery("B9","look","terminal_recovery",{})[1:],(True,False,False,True,False))
        self.assertEqual(recovery("B9","visit","prefix",{})[1:],(True,False,False,False,True))
        self.assertFalse(recovery("B9","look","low_score",{})[1])
        self.assertFalse(recovery("B9","visit","original",{})[1])
        self.assertFalse(recovery("B1","visit","approach",{})[1])
        self.assertEqual(failure("stop",0,[],True),("limit","over_budget_stop"))

    def test_measure_at_images(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)
            (p/"step-000").mkdir()
            (p/"step-000"/"views.json").write_text('{"frames":[{"stamp": 701}]}')
            ev=[dict(event="survey",s=20,folder="step-000"),dict(event="finished",s=30)]
            tr=[dict(sim_ns=j,s=i*10) for i,j in enumerate((1,700,1500))]
            self.assertEqual(boundaries(p,ev,[0],tr),[(1,1e-9),(2,None)])

    def test_paths(self):
        for name in ("../unsafe","/absolute","z:/a","a/../../x","a//x","x\\y","a.","-:"):
            with self.assertRaises(ValueError):
                safe(name)
        self.assertEqual(safe("raw/A4-01/try-03/checksums.json"),"raw/A4-01/try-03/checksums.json")

    def test_copy_immutable(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            file=root/"t.tar.xz"
            with tarfile.open(file,"w:xz",preset=1) as f:
                push(f,"one/two.json",b"{}")
                with self.assertRaises(ValueError):
                    push(f,"do-not-copy",b"Bearer "+b"x"*30)
            saved=description(file)
            unpack(file,root/"out",saved)
            self.assertEqual(unpack(file,root/"out",saved),1)
            (root/"out/one/two.json").write_bytes(b"[]")
            with self.assertRaises(ValueError):
                unpack(file,root/"out",saved)
            with self.assertRaises(ValueError):
                unpack(file,root/"out",dict(saved,size=1))

    def test_sealed_source_digest(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            folder="raw/P3-02/try-01"
            base="CabinLake/ego-px4_sitl/B0/P3-v3/mission/2/"
            d=root/folder
            d.joinpath(base).mkdir(parents=True)
            files={}
            for f in ("trajectory.jsonl","events.jsonl","result.json","ports.json","manifest.json"):
                d.joinpath(base,f).write_bytes(b"{}")
                files[base+f]=sha(b"{}")
            ck=json.dumps(files).encode()
            (d/"checksums.json").write_bytes(ck)
            (d/"job.json").write_bytes(b"{}")
            key=("P3-02",folder,dict(id="P3-02",evidence=sha(ck)))
            self.assertEqual(len(list(sources(root,key))),7)
            d.joinpath(base,"result.json").write_bytes(b"[]")
            with self.assertRaises(ValueError):
                list(sources(root,key))

    def test_overlap_masks(self):
        with tempfile.TemporaryDirectory() as td:
            f=Path(td)/"g.npz"
            masks={}
            z=np.ones((5,5),np.uint8)
            for i in range(3):
                np.savez_compressed(f,seen=z,resolution=.5,origin=[.5*min(1,i),0.])
                masks["step-%03d"%i]=pack(f)
            rows=compute(masks)
            self.assertEqual([r["added_m2"] for r in rows.values()],[6.25,1.25,0.])
            self.assertEqual(rows["step-002"]["total_m2"],7.5)
            masks["step-001"]["bits"]=""
            with self.assertRaises(ValueError):
                compute(masks)

    def test_exact_and_intervals(self):
        self.assertEqual(exact(0,0),1.)
        self.assertEqual(exact(0,5),.0625)
        self.assertEqual(exact(3,5),exact(5,3))
        self.assertAlmostEqual(exact(3,5),.7265625)
        self.assertEqual(bootstrap([1.,1.,1.],count=40),[1.,1.])
        self.assertEqual(bootstrap([1.,1.],["one","one"]),[None,None])
        lo,hi=wilson(11,51)
        self.assertAlmostEqual(lo,.12494,4)
        self.assertAlmostEqual(hi,.34626,4)
        tests=[dict(phase="prompts",p_exact=p) for p in (.1,.11,.3)]
        holm(tests)
        self.assertTrue(all(abs(x["p_holm"]-.3)<1e-8 for x in tests))

    def test_pairing(self):
        rows=[dict(arm=x,episode=i,sr=n,name="a",reason="stop",path_m=10,wall_s=2.)
              for x,items in (("A4",[1,1,1,0,0]),("P1",[0,1,1,1])) for i,n in enumerate(items)]
        result,data=paired(rows,"A4","P1","prompts",False)
        self.assertEqual((result["n"],result["wins"],result["losses"],result["both_success"]),(4,1,1,2))
        self.assertEqual([d["episode"] for d in data],[0,1,2,3])
        self.assertAlmostEqual(result["retention"],2./3.)
        self.assertEqual(result["delta_sr"],0)

    def test_stop_reason(self):
        self.assertEqual(failure("stop",0,[])[0],"wrong_stop")
        self.assertEqual(failure("stop",1,[])[0],"success")
        details=[dict(event="replan",consecutive=3,reason="unknown_trajectory")]
        self.assertEqual(failure("planner_exhausted",0,details),("planner","unknown_trajectory"))

    def test_only_preflight_extension(self):
        cmd=["python","-u","run.py","--scene","CabinLake"]
        self.assertEqual(extended(cmd,0),cmd)
        self.assertEqual(extended(cmd,36)[-2:],cmd[-2:])
        with self.assertRaises(ValueError):
            extended(cmd,1)
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            db=sqlite3.connect(str(root/"state.db"))
            db.executescript("""
                create table attempts (id text,reason text,state text);
                create table jobs (id text,episode text);
                insert into attempts values ('P1-23','simulated preflight denied','INFRA_ERROR');
                insert into attempts values ('P1-01','planner_exhausted','COMPLETED');
                insert into jobs values ('P1-23','23'),('P1-01','1');
            """)
            db.close()
            self.assertEqual(admission(root,{"episode":"23"}),36)
            self.assertEqual(admission(root,{"episode":"1"}),0)


if __name__=="__main__":
    unittest.main()
