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
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from tools.experiments.ego_report.coverage import compute, pack
from tools.experiments.ego_report.stats import exact, bootstrap, holm, paired, wilson
from tools.experiments.ego_report.evidence import safe, push, description, unpack, sources, sha
from tools.experiments.ego_report.metrics import failure, recovery, boundaries, rejected_fields
from tools.experiments.ego_report.framecheck import measure, collision_window
from tools.experiments.ego_report.breakdown import decompose, overlap, planning_actions, first_observations
from tools.experiments.ego_report.audit import screen_prompt, verify_setup, interrupted_bills
from benchmarks.uav_on.wallet import MODEL
from tools.experiments.ego_report.insights import prior_actions
from tools.experiments.ego_report.screening import summarize as screen_actions, center_gate
from benchmarks.uav_on.dataset import instruction
from tools.experiments.ego_support.ready import admission, extended
from tools.experiments.ego_support import dispatch
from tools.experiments.ego_support import ready, surface
from tools.experiments.continuous import full


class Integrity(unittest.TestCase):
    def test_archived_grid_center_can_block_all_escape_directions(self):
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/"navigation-grid.npz"
            z=np.ones((5,5),np.uint8)
            np.savez_compressed(f,seen=z,known=1-z,wall=1-z,clear=z*2.1,
                                origin=[1.,2.],resolution=.5)
            point=compute({"step-001":pack(f)})["step-001"]["grid_center"]
        step=dict(grid_center=point,x=1.,y=2.,screened=[dict(feasible=False)])
        gate=center_gate(step)
        self.assertTrue(gate["center_blocked"])
        self.assertAlmostEqual(gate["clearance_limit_m"],3.5)
        with self.assertRaises(ValueError):
            center_gate(dict(step,screened=[dict(feasible=True)]))
        with self.assertRaises(ValueError):
            center_gate(dict(step,x=1.2))
        with self.assertRaises(ValueError):
            center_gate(dict(step,grid_center=dict(point,known=True)))

    def test_local_collision_geometry_not_clock_synchronization(self):
        obs=[dict(collision=i==30,s=.1*i,local_enu=[2.+i/10,3.03,4.04]) for i in range(31)]
        e=[dict(event="map_reset",s=1.,local_origin=[2.,3.,4.]),
           dict(event="spline",s=2.,samples=[[0,0,0,0],[1,3,0,0]]),dict(event="finished",s=6.)]
        summary=collision_window(e,obs)
        self.assertTrue(summary["usable"])
        self.assertAlmostEqual(summary["max_m"],.05)
        self.assertAlmostEqual(summary["median_m"],.05)
        self.assertFalse(collision_window(e[:-1]+[dict(event="local_goal",s=5.),e[-1]],obs)["usable"])
        self.assertFalse(collision_window(e[:-1]+[dict(event="finished",s=4.)],obs)["usable"])
        self.assertFalse(collision_window(e,obs[:-1]))

    def test_field_diagnostic_only_counts_one_auxiliary_omission(self):
        obj=dict(site="A",target=dict(view=0,box=[50,80,90,120]),reason="round")
        rec=dict(experiment="P1-v3",reply=json.dumps(obj),invalid="schema")
        bad=[rec,dict(rec,reply=json.dumps(dict(obj,site="Z"))),dict(rec,experiment="P3-v3"),
                  dict(rec,reply=json.dumps(dict(obj,landmarks=None))),
                  dict(rec,reply=json.dumps(dict(obj,target=dict(view=4,box=[]))))]
        saved=json.dumps(bad)
        values=rejected_fields(bad,{"A","B"})
        self.assertEqual([x["empty_landmarks_passes"] for x in values],[True,False,False,False,False])
        self.assertTrue(values[0]["named_candidate"] and values[0]["has_target"])
        self.assertEqual(json.dumps(bad),saved)
        self.assertFalse(rejected_fields([dict(rec,experiment="legacy")],{"A","B"}))

    def test_fallback_checks_are_not_dispatches(self):
        q=dict(arm="B9",episode=11,job_id="B9-11",step="step-000",decision_index=0,
               look=1,issued=1,action="look",reason="empty",policy_checked=0)
        option=dict(site="R1-00",dx=0.,dy=2.4,recovery=True,reason="inflation",feasible=False)
        no=dict(q,look=0,step="step-001",decision_index=1,policy_checked=1,screened=[option],
                action="halt",reason="no_site",calls_left=10,site=None,policy_move=0,triggered=0,reject=0)
        result=screen_actions([q,no])["screening"][0]
        self.assertEqual(result["blocked"],{"inflation":1})
        self.assertEqual(result["constraints"],{"consecutive":1})
        self.assertEqual(result["intervention"],0)
        with self.assertRaises(ValueError):
            screen_actions([no])
        with self.assertRaises(ValueError):
            screen_actions([q,dict(no,screened=[dict(option,dx=1.)])])
        good=dict(no,action="visit",reason="known",site="R1-00",policy_move=1,triggered=1,
                  screened=[dict(option,feasible=True,reason="known")])
        result=screen_actions([q,good])["screening"][0]
        self.assertEqual([result[k] for k in ("n","passed","extra_passed","intervention","move")],[1]*5)

    def test_unscored_invoice_not_omitted_or_duplicated(self):
        item=dict(id="P1-06",folder="raw/P1-06/try-01",state="INFRA_ERROR")
        task=dict(true_name="lamp",size="small",description="pole",pose=[3.,4.,-2.])
        data=dict(job=item["id"],attempt="attempt-3",request_id="1",digest="a"*64,prompt=20,
                  completion=3,cached=5,units=206,status="billed")
        raw=dict(model=MODEL,http=200,prompt=instruction(task),request_id="1",input_sha256=data["digest"],
                 usage=dict(prompt_tokens=20,completion_tokens=3,total_tokens=23,
                            prompt_tokens_details=dict(cached_tokens=5)))
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            parent=root/item["folder"]/"CabinLake/ego/B0/P1-v3/mission/6/attempt-3/step-001"
            parent.mkdir(parents=True)
            (parent/"cloud-1.json").write_text(json.dumps(raw),encoding="utf8")
            check=lambda ledger: interrupted_bills(root,[item],ledger,{"6":task})
            self.assertEqual(check([data]),1)
            for ledger in ([],[data,data],[dict(data,digest="b"*64)],[data,dict(data,attempt="unlogged")]):
                with self.assertRaises(ValueError):
                    check(ledger)

    def test_pair_first_survey_all_three_arms(self):
        def one(i,k,x):
            return dict(arm=k,episode=i,step="step-000",opportunity=1,options=[dict(id="A",x=x,y=0.)],
                first_valid=int(k!="A4"),first_null=0,retry=0,reject=0,model_move=0,score_move=0,
                geometric_move=0,approach=1,look=0,moved=1)
        steps=[one(i,k,x) for i in (1,2) for k,x in zip(("A4","P1","P3"),(0.,.25,-.25*i))]
        starts=first_observations(steps+[dict(steps[0],step="step-001"),dict(steps[0],arm="B9")])
        self.assertEqual([r["n"] for r in starts],[2,2,2,1,1,1])
        self.assertEqual(starts[-1]["gained"],[1])
        self.assertEqual(starts[-1]["picked_moved"],0)
        with self.assertRaises(ValueError):
            first_observations(steps+[steps[0]])

    def test_count_last_action_not_all_replans(self):
        row=dict(arm="B1",job_id="B1-04",plans=7,osr=1,dts=21.,
                 failure="planner",detail="unknown_trajectory")
        first=dict(job_id="B1-04",plans=4,splines=3,action="visit",triggered=1,approach=0,moved=1)
        second=dict(first,plans=3,splines=0,triggered=0,approach=1,moved=0)
        subsets={v["kind"]:v for v in planning_actions([row],[first,second]) if v["arm"]=="all"}
        self.assertEqual(subsets["recovery"]["ended"],0)
        self.assertEqual(subsets["approach"]["unknown"],1)
        self.assertEqual(subsets["approach"]["earlier_motion"],0)
        self.assertEqual(subsets["approach"]["ever_entered"],1)
        self.assertEqual(subsets["approach"]["ended_inside"],0)
        with self.assertRaises(ValueError):
            planning_actions([row],[first])

    def test_starting_surface_and_contact_evidence(self):
        events=[dict(event=k,s=i) for i,k in enumerate(
            ("stationary","setup_clearance","startup_surface","ground","armed","initial_hover",
             "registered","ascent_contact","spawn_check"))]
        events[0].update(mavros=True,armed=False)
        events[1].update(climb_m=10.)
        events[2].update(surface_sha256="a"*64,**surface.launch(6))
        events[7].update(collided=True,stamp=1_000_000_000,sim=4_000_000_000,height_ned=-.12)
        ok=verify_setup(events,6,-10.)
        self.assertEqual(ok["setup_contact_age_s"],3.)
        self.assertEqual(ok["setup_hover"],1)
        for idx,change in [(2,dict(east=.60)),(7,dict(stamp=2_000_000_001)),
                           (7,dict(height_ned=.31)),(5,dict(s=7)),(0,dict(armed=True))]:
            edited=list(events)
            edited[idx]=dict(events[idx],**change)
            with self.assertRaises(ValueError):
                verify_setup(edited,6,-10.)
        with self.assertRaises(ValueError):
            verify_setup(events,0,-10.)
        with self.assertRaises(ValueError):
            verify_setup(events[:5]+events[6:],6,-10.)

    def test_unscored_rock_heading_alignment(self):
        # Preflight world heading +90 deg, local zero. East is local -Y.
        p,h,delta=surface.local_trim([.3,0.,7.,np.pi/2-.24],[0.,0.,7.,np.pi/2],[4.,2.,3.,0.])
        np.testing.assert_allclose(p,[4.,1.7,3.])
        self.assertAlmostEqual(h,-.24)
        self.assertAlmostEqual(delta,-.24)
        self.assertTrue(surface.launch(41)["level"])
        original=lambda: None
        self.assertIs(surface.profile(original,surface.launch(41)),original)
        for ref in ([.9,0,0,0],[0,0,0,np.pi/3],[0,0,0,np.nan]):
            with self.assertRaises(RuntimeError):
                surface.local_trim(ref,[0.]*4,[0.]*4)

    def test_intervention_attribution(self):
        b=dict(triggered=0,source="direct",issued=1,action="visit",reason="original",
               site="A",n_choices=3,telemetry=[12.,5.,1.])
        changed=dict(b,site="C")
        recovered=dict(changed,triggered=1,source="policy",telemetry=[9.,1.,1.])
        self.assertEqual(prior_actions([b],[b])["equal_sequence"],1)
        self.assertEqual(prior_actions([b],[changed])["prior_actions"],"unexposed")
        self.assertEqual(prior_actions([b],[recovered])["prior_actions"],"first")
        self.assertEqual(prior_actions([b],[b,recovered])["prior_actions"],"base_shorter")
        self.assertEqual(prior_actions([b,b],[b,recovered])["prior_actions"],"matched")
        early=prior_actions([b,b],[changed,recovered])
        self.assertEqual(early["prior_actions"],"diverged")
        self.assertEqual(early["first_divergent_index"],0)
        self.assertEqual(early["position_gap_at_trigger_m"],5.)

    def test_observed_capacity_bands(self):
        row=dict(arm="P1",sr=0,wall_s=17.,plans=4,solver_failures=dict(planner_timeout=1),
                 depth_frames=92,dropped=8,failure="planner",max_control_gap_s=.15)
        mixed=[dict(row,three_share=f) for f in (0,.12,.48,.5,1)]
        all_rows=[x for x in overlap(mixed) if x["arm"]=="all"]
        self.assertEqual([x["n"] for x in all_rows],[1,2,2])
        self.assertEqual(all_rows[1]["planner_end"],2)
        self.assertEqual(all_rows[1]["drop_rate"],.08)
        self.assertEqual(all_rows[1]["timeout_rate"],.25)
        with self.assertRaises(ValueError):
            overlap([dict(row,three_share=1.1)])

    def test_prompt_boundary(self):
        task={"true_name":"table","size":"large","description":"blue cloth",
              "episode_id":"5","pose":[[1.25,2.75,-4.5],[2.0,6.0,-7.0]],
              "info":{"geodesic_distance":80}}
        text=instruction(task)
        screen_prompt(task,text+"\nCandidate 1: [0.4, 2.75, 7.6]")
        for leak in ("[1.25, 2.75,-4.5]", "(6.0,2.0,7.0)", '"pose":{}', "geodesic_distance=80"):
            with self.assertRaises(ValueError):
                screen_prompt(task,text+"\n"+leak)
        with self.assertRaises(ValueError):
            screen_prompt(task,"wrong task")

    def test_entry_times_stop_given_entry(self):
        a,b=(11,4,3),(11,6,6)
        x=decompose(a,b)
        self.assertAlmostEqual(x["delta_sr"],3/11)
        self.assertAlmostEqual(x["delta_sr"],x["entry_component"]+x["conversion_component"])
        self.assertAlmostEqual(x["entry_component"],-decompose(b,a)["entry_component"])
        self.assertIsNone(decompose((11,0,0),b)["conversion_component"])
        with self.assertRaises(ValueError):
            decompose((11,1,2),b)

    def test_unscored_clearance_only(self):
        def factory(*a):
            return dict(Vehicles=dict(Drone_1=dict(VehicleType="PX4Multirotor",Z=0,X=1.,Y=2.)))
        pose=SimpleNamespace(ned=[1,2,-10.])
        self.assertIsNone(surface.launch(12))
        start=surface.profile(factory,surface.launch(11))
        cfg=start(None,"CabinLake",pose,"px4_sitl",True)
        self.assertEqual(pose.ned,[1,2,-10.])
        self.assertEqual(cfg["Vehicles"]["Drone_1"]["Z"],-4.5)
        self.assertAlmostEqual(cfg["Vehicles"]["Drone_1"]["X"],.94)
        roof=surface.profile(factory,surface.launch(22))
        params=roof(None,"CabinLake",SimpleNamespace(ned=[1,2,-13.8]),"px4_sitl",True)
        self.assertEqual(params["Vehicles"]["Drone_1"]["X"],3.25)
        self.assertEqual(params["Vehicles"]["Drone_1"]["Z"],-10.45)
        patch=surface.profile(factory,surface.launch(48))
        u=patch(None,"CabinLake",SimpleNamespace(ned=[1,2,-13.8]),"px4_sitl",True)
        self.assertAlmostEqual(u["Vehicles"]["Drone_1"]["Y"],4.4)
        self.assertAlmostEqual(u["Vehicles"]["Drone_1"]["X"],.2)
        self.assertAlmostEqual(u["Vehicles"]["Drone_1"]["Z"],-.25)
        rock=surface.profile(factory,surface.launch(6))
        w=rock(None,"CabinLake",pose,"px4_sitl",True)["Vehicles"]["Drone_1"]
        self.assertAlmostEqual(w["Y"],2.70)
        self.assertAlmostEqual(w["Z"],-1.7)
        tampered=surface.profile(factory,dict(surface.launch(22),north=2.27))
        with self.assertRaises(ValueError):
            tampered(None,"CabinLake",SimpleNamespace(ned=[1,2,-13.8]),"px4_sitl",True)
        with self.assertRaises(ValueError):
            start(None,"CabinLake",pose,"simpleflight",True)
        with self.assertRaises(ValueError):
            start(None,"AnotherScene",pose,"px4_sitl",True)

    def test_unstable_hold_cannot_rescore(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            cause="navigation_core.continuous.NoPlan: unstable_hold"
            self.assertTrue(ready.pre_recording_failure(cause,root))
            self.assertFalse(ready.pre_recording_failure("schema_failure",root))
            (root/"events.jsonl").write_text('{"event":"spawn_check"}\n')
            self.assertFalse(ready.pre_recording_failure(cause,root))
            (root/"result.json").write_text('{}')
            self.assertFalse(ready.pre_recording_failure("RPC",root))

    def test_dispatch_waits_for_previous_decrease(self):
        self.assertFalse(dispatch.saturated(100.,3,2))
        self.assertTrue(dispatch.saturated(99.,2,2))
        self.assertFalse(dispatch.saturated(98.9,3,3))
        self.assertTrue(dispatch.saturated(99.,3,3))

    def test_dispatch_protocol_equivalence(self):
        variant=inspect.getsource(dispatch.run)
        restored=variant.replace("saturated(stats[\"cpu_pct\"],len(running),cap)",'stats["cpu_pct"]>=99')
        restored=restored.replace(",\n           dispatcher_sha256=SHA,adapter_sha256=ready.SHA","")
        restored=restored.replace("    gate=PortGate()\n","")
        restored=restored.replace("gate.candidates(cap,running,now,events)","range(cap)")
        restored=restored.replace('                    if not running and gate.stalled(cap,now):\n'
                                  '                        draining="local simulator sockets still busy"\n',"")
        self.assertEqual(restored,inspect.getsource(full.run))
        for op in dis.get_instructions(full.run):
            if op.opname=="LOAD_GLOBAL" and op.argval in vars(full):
                self.assertIs(vars(full)[op.argval],vars(dispatch)[op.argval])

    def test_ports_cool_before_claim(self):
        gate=dispatch.PortGate()
        with patch.object(dispatch,"busy",side_effect=["sim_tcp",None,"sim_tcp",None]) as probe, \
                patch.object(dispatch,"append") as log:
            self.assertEqual(list(gate.candidates(3,{1:True},3,None)),[2])
            self.assertFalse(gate.stalled(1,183))
            self.assertEqual(list(gate.candidates(1,{},185,None)),[])
            self.assertTrue(gate.stalled(1,185))
            self.assertFalse(gate.stalled(2,185))
            self.assertEqual(list(gate.candidates(1,{},186,None)),[0])
            self.assertFalse(gate.stalled(1,400))
            self.assertEqual(probe.call_count,4)
            self.assertEqual(log.call_count,2)

    def test_rotation_diagnostic(self):
        tr=[dict(ned=[0.,i,-2.],local_enu=[i,0.,2.]) for i in range(11)]
        reg=[dict(event="registered",transform=[[0,-1,0],[1,0,0],[0,0,1]],translation=[0,0,0])]
        a,track=measure(reg,tr,[[10,0,2]])
        self.assertEqual(a["registration_deg"],90.)
        self.assertEqual(a["fit_rotation_deg"],-90.)
        self.assertAlmostEqual(a["rms_displacement_m"],35**.5)
        self.assertAlmostEqual(a["rms_xy_m"],2**.5*a["rms_displacement_m"])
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
