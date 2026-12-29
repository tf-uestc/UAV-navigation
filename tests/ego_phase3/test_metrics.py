import copy
import tempfile
from pathlib import Path
import unittest

import numpy as np

from tools.experiments.ego_phase3 import cohort, measures
from tools.experiments.ego_phase3.verify import check_sensors
from tools.experiments.ego_phase3.first_view import initial, compare, first_observations, compare_inputs
from tools.experiments.ego_phase3.cases import frame_requests
from tools.experiments.ego_report.coverage import pack,compute
from tools.experiments.ego_phase3.frontier_audit import examine


class TestReadout(unittest.TestCase):
    def test_first_observation_keeps_missing_decisions_out(self):
        step=dict(telemetry=[1,3,4],x=11,y=13,job_id="F1-25",episode=25,arm="F1",
                  source="direct",action="visit",site="A",model_site="A",scores=None,
                  issued=1,step="step-000",net_progress_m=-3.,
                  options=[dict(id="A",x=8,y=13,gain=5,path_m=4.),dict(id="B",x=14,y=13,gain=2,path_m=3.)])
        ref=initial(step,[[14,3,4]])
        self.assertEqual((ref["candidate_gap"],ref["chosen_m"],ref["best_m"]),(1,-3.,3.))
        alternate=initial(dict(step,site="B",source="score"),[[14,3,4]])
        self.assertIs(compare(ref,alternate),False)
        self.assertIs(compare(ref,ref),True)
        alternate["choices"][0]["dx"]+=.76
        self.assertIsNone(compare(ref,alternate))
        empty=initial(dict(step,source="look",action="look",site=None),[[14,3,4]])
        self.assertFalse(empty["compared"])
        self.assertIsNone(empty["chosen_m"])
        self.assertIsNone(compare(ref,empty))
        target=initial(dict(step,source="approach",site=None),[[14,3,4]])
        self.assertEqual(target["action"],"approach")
        self.assertFalse(target["compared"])

    def test_matching_text_does_not_mean_identical_request(self):
        a=dict(proposal=None,verifier=("same","receipt-a",["one","two","three","four"]))
        b=dict(proposal=("p","hash",[]),verifier=("same","receipt-b",["one","two","three","4"]))
        q=compare_inputs(a,b)
        self.assertEqual(q["proposal_available"],0)
        self.assertIsNone(q["proposal_identical_input"])
        self.assertEqual(q["identical_views"],3)
        self.assertEqual(q["verifier_identical_text"],1)
        self.assertEqual(q["verifier_identical_input"],0)
        self.assertEqual(compare_inputs(b,b)["proposal_identical_input"],1)

    def test_identical_proposal_and_different_verification(self):
        step=dict(telemetry=[1,3,4],x=1,y=3,job_id="F1-46",episode=46,arm="F1",
                  source="direct",action="visit",site="A",model_site="A",first_site="A",scores=None,
                  issued=1,step="step-000",net_progress_m=-3.,verified=0,view=None,proposal_target=0,
                  options=[dict(id="A",x=-2,y=3,gain=5,path_m=4.)],capture_s=1.,d0_m=13.)
        review=dict(step,job_id="L1-46",arm="L1",source="approach",site=None,verified=1,view=0)
        result=first_observations([step,review],{"46":{"target":[[14,3,4]]}})
        comparison,=result["actions"]
        self.assertEqual(comparison["verified_changed"],1)
        self.assertEqual(comparison["model_a"],comparison["model_b"])
        self.assertEqual(comparison["relation"],"different_action")
        self.assertIsNone(comparison["site_b"])
        late=dict(step,step="step-001",verified=1,view=2)
        frames=frame_requests({"steps":[step,review,late]},[dict(episode=46,a="F1",b="L1")])
        self.assertEqual([x["request"] for x in frames],["F1-46/000/0","L1-46/000/0"])
        self.assertEqual([x["verified"] for x in frames],[False,True])

    def test_same_leg_recovery_not_next_waypoint(self):
        trace=[dict(s=0.,sim_ns=1000,ned=[1,2,3]),dict(s=1.,sim_ns=800001000,ned=[2,3,4])]
        row=dict(job_id="L1-25",arm="L1",episode=25,failure="limit",detail="wall_limit",plans=3,
                 accepted=2,unknown_plans=1)
        events=[dict(event="tracking"),dict(event="plan",s=4.,goal=1,ok=False,ms=1,reason="unknown_trajectory"),
                dict(event="replan",action="observe_new_bearings"),dict(event="tracking"),
                dict(event="plan",s=5.,goal=2,ok=True,ms=2),dict(event="tracking"),
                dict(event="plan",s=5.25,goal=3,ok=True,ms=2),dict(event="finished",s=5.5)]
        measures.motion_diagnostics(row,events,trace)
        self.assertEqual(row["rtf"],.8)
        self.assertEqual(row["unknown_observe"],1)
        self.assertEqual(row["unknown_retry_pass"],0)
        del events[3]
        measures.motion_diagnostics(row,events,trace)
        self.assertEqual(row["unknown_retry_pass"],1)

    def test_entry_classification_reads_actions_without_enforcing_true_distance(self):
        row=dict(sr=0,osr=1)
        sample=dict(step="step-000",verified=1,issued=1,d0_m=14.,predicted=[1.,2.,3.],
                    predicted_range_m=13.,approach=1,check=0,stop=0)
        near=dict(sample,step="step-001",predicted=[4.25,2.,3.],d0_m=12.1,predicted_range_m=12.3)
        for seq,name in (([],"no_decision"),([dict(sample,issued=0)],"no_decision"),
                         ([dict(sample,verified=0)],"no_confirmation"),
                         ([sample,near],"approach_only"),
                         ([dict(sample,approach=0,check=1)],"recheck"),
                         ([dict(sample,approach=0,stop=1,d0_m=21.)],"stop_issued")):
            measures.entry_review(row,seq)
            self.assertEqual(row["entry_stage"],name)
        measures.entry_review(row,[sample,near])
        self.assertEqual(row["stable_approaches_inside"],1)
        self.assertEqual(near["previous_target_shift_m"],3.25)
        measures.entry_review(row,[sample,dict(near,step="step-002")])
        self.assertEqual(row["stable_approaches_inside"],0)

    def test_upper_grid_isolation_is_not_missing_observation(self):
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/"navigation-grid.npz"
            seen=np.ones((201,201),np.uint8)
            wall=np.zeros_like(seen)
            wall[100,100]=1
            known=np.zeros_like(seen)
            def write():
                np.savez_compressed(f,known=known,seen=seen,wall=wall,origin=[1,1],resolution=.5)
                return pack(f,near=True)
            record=write()
            a,codes=examine(record)
            self.assertEqual((len(codes),a["blocked_origin"],a["all_neighbor_flags"]),(625,1,1))
            self.assertNotIn("local_wall",pack(f))
            self.assertEqual(compute({"s":record}),compute({"s":pack(f)}))
            known[100,101]=1
            with self.assertRaises(ValueError):
                examine(write())
            wall.fill(0)
            known.fill(1)
            self.assertEqual(examine(write())[0]["open_neighbors"],4)

    def test_named_but_rejected_candidates(self):
        issue=dict(named_candidate=True,empty_landmarks_passes=True,has_target=True)
        data=[dict(reject=1,invalid_fields=[issue,issue]),
              dict(reject=0,invalid_fields=[dict(issue,empty_landmarks_passes=False)])]
        r=measures.format_review(data)
        self.assertEqual((r["invalid_replies"],r["invalid_with_candidate"],r["only_landmarks"]),(3,3,2))
        self.assertEqual(r["double_missing_landmarks"],1)

    def test_interrupted_starts_count_once_per_task(self):
        r=dict(job_id="F1-00",sr=1,attempt=3,total_s=20.,three_share=.5)
        rows=[r,dict(r,job_id="F1-01",total_s=80.,three_share=0.,attempt=1)]
        a=dict(id="F1-00",category="vulkan_device_lost",scoring=False,elapsed=30)
        faults=[a,dict(a,category="link",scoring=True)]
        res=measures.reliability(rows,faults)
        self.assertEqual((res["unscored"],res["unscored_after_start"],res["unscored_vk"]),(2,1,1))
        self.assertEqual((res["restarted_tasks"],res["wins_after_restart"],res["unscored_seconds"]),(1,1,60))
        self.assertAlmostEqual(res["three_slot_fraction"],.1)
        with self.assertRaises(ValueError):
            measures.reliability(rows,faults[:1])

    def test_multiplicity_by_question(self):
        tests=[dict(phase=k,p_exact=p,n=15) for k,p in
               (("lidar",.1),("lidar",.04),("prompts",.045),("prompts",.047),("history",.01))]
        measures.correct(tests)
        self.assertEqual([x.get("p_holm") for x in tests],[.1,.08,.09,.09,None])
        tests[0]["n"]=14
        with self.assertRaises(ValueError):
            measures.correct(tests)

    def test_factorial_resamples_whole_episodes(self):
        rows=[dict(arm=k,episode=i,sr=int(k=="L3")) for k in measures.HEADS for i in cohort.TASKS]
        a,b,c=measures.factorial(rows)
        self.assertEqual([a["delta"],b["delta"],c["delta"]],[.5,.5,1])
        self.assertEqual(a["ci"],[.5,.5])
        self.assertEqual(c["tasks"],15)
        self.assertEqual(c["leave_one_out"],[1.]*15)
        with self.assertRaises(ValueError):
            measures.contrasts(rows)
        with self.assertRaises(ValueError):
            measures.contrasts(rows+rows[0:1])

    def test_fusion_authorization_and_braking(self):
        events=[dict(event="registered",transform=[[1.,0,0],[0,1.,0],[0,0,1.]]),
                dict(event="heading_gate",residual_deg=.1),dict(event="depth_summary",accepted=58),
                dict(event="plan",ok=True,request_m=.25,brake_m=.175),
                dict(event="settled_leg",gap_m=.23,used_hysteresis=True)]
        j=cohort.jobs()[0]
        r={"lidar":False}
        cfg=dict(planning_sensors=cohort.profiles()[j["policy"]])
        self.assertEqual(check_sensors(j,cfg,r,events)["settled_wide"],1)
        for pos,bad in ((4,dict(gap_m=.26)),(4,dict(used_hysteresis=False)),(1,dict(residual_deg=-4.)),
                        (3,dict(request_m=.19)),(3,dict(brake_m=.18))):
            sample=copy.deepcopy(events)
            sample[pos].update(bad)
            with self.assertRaises(ValueError):
                check_sensors(j,cfg,r,sample)
        with self.assertRaises(ValueError):
            check_sensors(j,cfg,r,events+[dict(event="lidar_ready")])
        with self.assertRaises(ValueError):
            check_sensors(j,cfg,dict(lidar=True),events)
        j=next(x for x in cohort.jobs()if x["lidar"])
        with self.assertRaises(ValueError):
            check_sensors(j,dict(planning_sensors=cohort.profiles()[j["policy"]]),
                          dict(lidar=True,lidar_summary={}),events)
