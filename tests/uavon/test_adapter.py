"""No ROS, network, game engine or VLM keys needed."""
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/phase2'))

from navigation_core import SearchPolicy, unproject
from room_policy import project
from uavon.data import instruction, read_tasks
from uavon.metrics import evaluate
from uavon.compare import compare
from uavon.runner import batch, Calls, run_one, selection
from uavon.sim import Pose, Flight, Survey, EndEpisode, settings, SimClient

START = dict(start_position=[0,0,-10],start_quaternionr=[0,0,0,1])
TASK = dict(episode_id='12', true_name='bag', size='small', description='bright red',
            pose=[[29,0,-10]],start_pose=START,object_name='hidden-id',
            info=dict(geodesic_distance=30,euclidean_distance=29))
K = [128.,0.,127.5,0.,128.,127.5,0.,0.,1.]


class Fake:
    """Only provide sensor images and action effects; no privileged task methods."""
    def __init__(self,port=None):
        self.clock = 0
        self.views = []
        self.depth = 10.
        self.actions = []
        self.collision = False

    def reset(self,pose):
        self.pose = pose

    def execute(self,action,pose):
        self.actions.append(action)
        self.pose = pose
        return self.collision

    def images(self,cameras):
        self.clock += 1
        self.views.append(cameras)
        img = np.full((512,512,3),[0,0,200],np.uint8)
        return [(img,np.full((256,256),self.depth,np.float32),self.clock) for i in cameras]


class Answers:
    def __init__(self):
        self.prompts = []
        self.corrupt = False
        self.missing = False

    def __call__(self,url,**kw):
        messages=kw['json']['messages']
        text=messages[0]['content'][0]['text']
        self.prompts.append(text)
        box = None if self.missing else dict(view=0,box=[400,400,600,600])
        if 'Reachable candidates' in text:
            value=dict(site='A',landmarks=[],target=box,reason='visible')
        else:
            value=dict(target=box,color='red',status='confirmed',evidence='bright red',
                       next_prompt='check the red stitching',predicted_landmark='gate',
                       prediction_review='visible')
        reply = json.dumps(value)
        if self.corrupt and 'Reachable candidates' not in text and len(messages)==1:
            reply='nonsense'
        return SimpleNamespace(raise_for_status=lambda:None,ok=True,status_code=200,
                               json=lambda:dict(choices=[dict(message=dict(content=reply))]))


class TestAdapter(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        env=patch.dict(os.environ,{'VLM_MODEL':'offline-fixture','VLM_API_KEY':'offline-placeholder'})
        env.start()
        self.addCleanup(env.stop)
        self.fake=Fake()
        self.answers=Answers()

    def test_cameras_and_offsets(self):
        pose=Pose.start(START)
        for i, expected in enumerate([[0,11,10],[-11,0,10],[11,0,10],[0,0,0]]):
            actual=unproject(pose.frame(i,i,0),K,127.5,127.5,10.)
            np.testing.assert_allclose(actual,expected,atol=1e-7)
        down=pose.frame(3,0,0)
        np.testing.assert_allclose(unproject(down,K,255.5,127.5,math.sqrt(200)),[10,0,0],atol=1e-7)
        np.testing.assert_allclose(unproject(dict(down,depth_type='planar'),K,255.5,127.5,10),[10,0,0],atol=1e-7)
        tilted=Pose((1,2,3),.6,.3,-.1).frame(1,0,0)
        self.assertAlmostEqual(np.linalg.det(tilted['optical_to_world']),1)

    def test_action_basis(self):
        pose=Pose.start(START)
        for action,ned in [('forward',[5,0,-10]),('right',[0,5,-10]),('left',[0,-5,-10]),
                           ('ascend',[0,0,-12]),('descend',[0,0,-8])]:
            np.testing.assert_allclose(pose.after(action).ned,ned,atol=1e-9)
        self.assertAlmostEqual(pose.after('rotl').yaw,-math.pi/12)
        self.assertAlmostEqual(pose.after('rotr').yaw,math.pi/12)

    def test_observations(self):
        for mode,n,steps in [('official4',4,0),('rot8',8,21)]:
            flight=Flight(self.fake,START)
            cam=Survey(flight,mode,'bag')
            cam.out=self.root
            cam.survey()
            v=json.loads((self.root/'views.json').read_bytes())
            self.assertEqual(len(v['frames']),n)
            self.assertEqual(len(flight.trace)-1,steps)
            for i,frame in enumerate(v['frames']):
                if mode=='rot8':
                    self.assertAlmostEqual(math.cos(frame['pose'][3]-math.pi/2-i*math.pi/4),1.)
            if mode=='official4':
                self.assertEqual(self.fake.views,[(0,1,2,3)])
                point=project(self.root,v,dict(view=3,box=[400,400,600,600]),np.ones((512,512),bool))
                self.assertAlmostEqual(point['z'],.196,places=2)
        self.assertEqual(self.fake.views[1:],[(0,)]*8)

    def test_depth_limits(self):
        for distance in [35., 100., 0., float('nan')]:
            self.fake.depth=distance
            cam=Survey(Flight(self.fake,START),'official4','bag')
            cam.out=self.root
            cam.survey()
            point=project(self.root,json.loads((self.root/'views.json').read_bytes()),
                          dict(view=0,box=[400,400,600,600]))
            self.assertEqual(point is not None,distance==35.)

    def test_rotations_consume_budget_and_collision(self):
        f=Flight(self.fake,START)
        for _ in range(148):
            f.act('rotl')
        c=Survey(f,'rot8','bag')
        c.out=self.root
        with self.assertRaisesRegex(EndEpisode,'step_limit'):
            c.survey()
        self.assertEqual(len(f.trace),151)
        self.fake.collision=True
        with self.assertRaisesRegex(EndEpisode,'collision'):
            Flight(self.fake,START).act('rotl')

    def test_all_arms_and_repair(self):
        self.answers.corrupt=True
        for arm in 'ABCDEFG':
            with self.subTest(arm=arm):
                fake=Fake()
                cam=Survey(Flight(fake,START),'official4',instruction(TASK))
                policy=SearchPolicy(arm,cam,instruction(TASK),post=self.answers)
                cam.out=self.root/arm/'step-000'
                cam.out.mkdir(parents=True)
                cam.survey()
                target,_=policy.decide(cam.out)
                self.assertIsNotNone(target)
                self.assertEqual(len(fake.views),1 if arm=='A' else 2)
                self.assertTrue((cam.out/'verify-2.json').exists())
                self.assertNotIn('hidden-id',''.join(self.answers.prompts))
                self.assertNotIn('eight current',''.join(self.answers.prompts))
                if arm=='D':
                    self.assertIn("Previous model's check for this observation: check the red stitching",
                                  self.answers.prompts[-1])
                if arm in 'EFG':
                    context=json.loads((cam.out.with_name('step-000-review')/'context.json').read_bytes())
                    self.assertTrue(context[dict(E='expected',F='crops',G='graph')[arm]])

    def test_baseline_stops_after_new_evidence(self):
        for mode in ('official4','rot8'):
            root=self.root/mode
            root.mkdir()
            trace,reason=run_one(Fake(),START,'bag','A',mode,root,Calls(32,self.answers))
            self.assertEqual(reason,'stop')
            self.assertEqual(trace[-1]['action'],'stop')
            self.assertTrue((root/'step-001'/'identity.json').exists())

    def test_explores_without_match(self):
        self.answers.missing=True
        self.fake.depth=100.
        f=Flight(self.fake,START)
        c=Survey(f,'official4','bag')
        c.out=self.root
        c.survey()
        target,site=SearchPolicy('A',c,'bag',post=self.answers).decide(self.root)
        self.assertIsNone(target)
        self.assertTrue(site['route'])

    def test_resume_no_truth_no_duplicate_charges(self):
        args=SimpleNamespace(out=self.root,port=41451,scene='CabinLake',policy='A',
                             mode='official4',seed=42,call_limit=32)
        with self.assertRaises(ConnectionError):
            batch(args,[TASK],lambda port: (_ for _ in ()).throw(ConnectionError()),self.answers)
        result=batch(args,[TASK],Fake,self.answers)
        # The synthetic view indicates a near object but the independently scored goal is far.
        self.assertEqual(result['all']['sr'],0)
        self.assertEqual(result['pending'],0)
        n=len(self.answers.prompts)
        self.assertEqual(batch(args,[TASK],None,None),result)
        self.assertEqual(len(self.answers.prompts),n)
        self.assertNotIn('hidden-id',str(self.answers.prompts))
        args.seed=17
        with self.assertRaises(ValueError):
            batch(args,[TASK],Fake,self.answers)

    def test_metrics(self):
        def score(xs,reason):
            trace=[dict(ned=[x,0,-10],yaw=0,action='forward' if i else None,collision=False)
                   for i,x in enumerate(xs)]
            if reason=='stop':
                trace[-1]['action']='stop'
            if reason=='collision':
                trace[-1]['collision']=True
            return evaluate(TASK,trace,reason)[0]
        self.assertEqual(score([0,9,9],'stop')['sr'],1)
        self.assertEqual(score([0,10,0,0],'stop')['osr'],1)
        self.assertEqual(score([0,10,0],'collision')['osr'],0)
        self.assertEqual(score([0,10,0,0],'stop')['sr'],0)
        self.assertAlmostEqual(score([0,40,40],'stop')['spl'],.75)
        self.assertEqual(score([0],'call_limit')['sr'],0)
        self.assertEqual(score([0]+[9]*150,'step_limit')['osr'],1)
        with self.assertRaises(ValueError):
            score([0,10],'step_limit')

    def test_deterministic_selection(self):
        self.assertEqual(selection(list(range(51)),42,3),[25,23,19])
        with self.assertRaises(ValueError):
            selection([TASK],42,2)

    def test_compare_pairs_and_guards(self):
        args=SimpleNamespace(out=self.root,port=41451,scene='CabinLake',policy='A',
                             mode='official4',seed=42,call_limit=32)
        folder=self.root/'CabinLake/A'
        for mode in ('official4','rot8'):
            args.mode=mode
            batch(args,[TASK],Fake,self.answers)
        summary=compare(folder/'official4',folder/'rot8',self.root/'pairs')
        self.assertEqual(summary['paired'],1)
        self.assertGreater(summary['right_scores']['turns'],summary['left_scores']['turns'])
        path=folder/'rot8/manifest.json'
        path.write_text(json.dumps(dict(json.loads(path.read_bytes()),model='changed')))
        with self.assertRaisesRegex(ValueError,'unpaired settings'):
            compare(folder/'official4',folder/'rot8',self.root/'pairs')

    def test_rpc_images(self):
        import cv2
        rgb=cv2.imencode('.png',np.zeros((512,512,3),np.uint8))[1].tobytes()
        response=[SimpleNamespace(image_data_uint8=rgb,time_stamp=2),
                  SimpleNamespace(image_data_float=np.ones(256*256),height=256,width=256)]
        sim=object.__new__(SimClient)
        sim.api=SimpleNamespace(ImageType=SimpleNamespace(Scene=0,DepthPerspective=2),
                                ImageRequest=lambda *a:a)
        sim.rpc=SimpleNamespace(simGetImages=lambda req:response)
        image,d,t=sim.images([0])[0]
        self.assertEqual((image.shape,d.shape,t),((512,512,3),(256,256),2))

    @unittest.skipUnless(len(list((ROOT/'outside/UAV-ON-data/valset').glob('*.json')))==14,'optional annotations')
    def test_public_tasks(self):
        from uavon.data import SCENES
        tasks=[row for s in SCENES for row in read_tasks(ROOT/'outside/UAV-ON-data',s)]
        self.assertEqual(len(tasks),1000)
        for row in tasks:
            self.assertTrue(instruction(row))
            Pose.start(row['start_pose'])

    @unittest.skipUnless((ROOT/'outside/UAV_ON').exists(),'optional upstream checkout')
    def test_settings(self):
        self.assertEqual(settings(ROOT/'outside/UAV_ON','Venice',41451,self.root/'s.json'),'Vinice_test1.sh')

    def test_budget_abort_counts_as_failure(self):
        trace, reason=run_one(Fake(),START,'bag','A','official4',self.root,Calls(1,self.answers))
        self.assertEqual(reason,'call_limit')
        self.assertEqual(evaluate(TASK,trace,reason)[0]['sr'],0)

    def test_no_leakage_with_relabelled_truth(self):
        results=[]
        for idx,pose in enumerate(([[29,0,-10]], [[3,0,-10]])):
            root=self.root/str(idx)
            root.mkdir()
            answers=Answers()
            task=dict(TASK,pose=pose)
            trace,reason=run_one(Fake(),START,instruction(task),'A','official4',root,Calls(32,answers))
            results.append((trace,answers.prompts,evaluate(task,trace,reason)[0]['sr']))
        self.assertEqual(results[0][:2],results[1][:2])
        self.assertEqual([r[2] for r in results],[0,1])

    def test_translated_target_both_modes_all_arms(self):
        # A fixed synthetic surface at 16 m north. Replies use the north-facing view.
        class Scene(Fake):
            def images(self,cameras):
                self.depth=15.-self.pose.ned[0]
                return super().images(cameras)

        def recognize(url,**kw):
            content=kw['json']['messages'][0]['content']
            view=next(int(c['text'].split(':')[0].split()[-1]) for c in content
                      if c['type']=='text' and 'map yaw 90.0 deg' in c['text'])
            original=self.answers(url,**kw)
            body=original.json()
            message=body['choices'][0]['message']
            obj=json.loads(message['content'])
            obj['target']['view']=view
            message['content']=json.dumps(obj)
            original.json=lambda:body
            return original

        for arm in 'ABCDEFG':
            for mode in ('official4','rot8'):
                with self.subTest(arm=arm,mode=mode):
                    root=self.root/(arm+mode)
                    root.mkdir()
                    trace, reason=run_one(Scene(),START,'bag',arm,mode,root,Calls(32,recognize))
                    self.assertEqual(reason,'stop')
                    self.assertEqual(sum(t['action']=='forward' for t in trace),1)
                    self.assertAlmostEqual(trace[-1]['ned'][0],5.)
                    if mode=='rot8':
                        self.assertGreaterEqual(len(trace),44)


if __name__=='__main__':
    unittest.main()
