import copy
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from adapters.airsim import stack
from adapters.airsim.geometry import History, Reject, rotation
from adapters.airsim.instances import ports
from adapters.airsim.lidar import Reader, Scan, ScanClock, hits_flu, verify_settings
from adapters.airsim.lidar_profile import HEIGHT, MAX_POINTS, NAME, settings
from adapters.airsim.lidar_bridge import FusionReceipts, sensor_pose
from adapters.airsim.sim import Pose
from benchmarks.uav_on.continuous import check_fusion, launch, planning_sensors
from run import make_plan, parser
from tools.experiments.airsim_lidar.fixture import room
from tools.experiments.continuous import full, queue
from tools.experiments.ego_support import ready, surface


class ProfileTests(unittest.TestCase):
    def test_off_by_default(self):
        args = ["--platform", "airsim", "--motion", "ego", "--scene", "CabinLake", "--dry-run"]
        for flag in ([], ["--lidar"]):
            conf = parser().parse_args(args + flag)
            info = make_plan(conf)
            self.assertEqual("lidar" in info["planning_sensors"], bool(flag))
            self.assertEqual(conf.controller, "px4_sitl")
            self.assertEqual(info["budget"]["calls"], 0)

    def test_reject_other_platforms(self):
        for platform, motion in (("gazebo","ego"), ("real","ego"), ("airsim","waypoint"), ("airsim","discrete")):
            args = parser().parse_args(["--platform",platform,"--scene","CabinLake","--motion",motion,"--lidar"])
            with self.assertRaisesRegex(ValueError, "--lidar"):
                make_plan(args)
        with self.assertRaises(ValueError):
            stack.profile(None,None,None,"simpleflight",lidar=True)

    def test_profile_isolation(self):
        pose = Pose((0., -1., -15.), .75)
        args = Path("template"), "CabinLake", pose, "px4_sitl", True
        def template(_, scene, port, dest):
            cam = dict(X=1,Y=0,Z=0,Yaw=0,Pitch=0,Roll=0,
                       CaptureSettings=[dict(ImageType=2,Width=256,Height=256,FOV_Degrees=90)])
            v = dict(VehicleType="SimpleFlight",Sensors={},Cameras={str(i):cam for i in range(4)})
            dest.write_text(json.dumps(dict(Vehicles={"Drone_1":v},ApiServerPort=port,
                                            LocalHostIp="127.0.0.1",SimMode="Multirotor")))
        for slot in range(3):
            with patch.object(stack,"SLOT",slot), patch.object(stack,"settings",template):
                off = stack.profile(*args)
                on = stack.profile(*args, lidar=True)
                for index in (6,11,22,41,48):
                    special = surface.profile(stack.profile,surface.launch(index))
                    expected = special(*args)
                    active = special(*args,lidar=True)
                    self.assertEqual(active["Vehicles"]["Drone_1"]["Sensors"].pop(NAME),settings())
                    self.assertEqual(active,expected)
                self.assertEqual(off, stack.profile(*args, lidar=False))
                self.assertEqual(on["ApiServerPort"],ports(slot)["rpc"])
                sensor = on["Vehicles"]["Drone_1"]["Sensors"].pop(NAME)
                self.assertEqual(on,off)
                self.assertEqual(sensor,settings())
                self.assertEqual(sensor["DataFrame"],"SensorLocalFrame")
                self.assertFalse(sensor["ExternalController"])
                self.assertGreater(sensor["HorizontalFOVEnd"],359.)
                self.assertLess(sensor["HorizontalFOVEnd"],360.)

    def test_launch_flag(self):
        with tempfile.TemporaryDirectory() as tmp:
            for enabled in (True, False):
                s = stack.Stack(NS(controller="px4_sitl",motion="ego",lidar=enabled),None,Path(tmp))
                s.start = Mock()
                s.planner()
                self.assertEqual("use_lidar:=true" in s.start.call_args.args[1],enabled)

    def test_reject_wrong_runtime_calibration(self):
        obj = {"Vehicles":{"Drone_1":{"Sensors":{NAME:settings()}}}}
        client = NS(getSettingsString=lambda:json.dumps(obj))
        verify_settings(client)
        for key,value in (("Z",.08),("Enabled",1),("DataFrame","VehicleInertialFrame"),
                          ("SensorType",5),("ExternalController",True),("Yaw",90),("Range",30)):
            obj["Vehicles"]["Drone_1"]["Sensors"][NAME] = dict(settings(),**{key:value})
            with self.assertRaises(RuntimeError):
                verify_settings(client)
        obj["Vehicles"].clear()
        with self.assertRaises(RuntimeError):
            verify_settings(client)

    @patch.object(queue, "read_tasks", return_value=[{"episode_id":str(i)} for i in range(51)])
    @patch.object(full, "read_tasks", return_value=[{"episode_id":str(i)} for i in range(51)])
    def test_both_queues(self, full_tasks, serial_tasks):
        a = NS(data=Path("outside/UAV-ON-data"),upstream=Path("u"),ue_bin=Path("sim"),
               sitl_build=Path("px4"),ue_user="sim",out=Path("out"),model="mock",wallet="test")
        for enabled in (False,True):
            a.lidar = enabled
            for slot in range(3):
                for job in (full.jobs()[0],full.jobs()[152],full.jobs()[-1]):
                    cmd = full.command(a,job,slot,"P1",a.out)
                    self.assertEqual("--lidar" in cmd,enabled)
                    self.assertEqual("--lidar" in ready.extended(cmd,10),enabled)
                    self.assertEqual(cmd[cmd.index("--port")+1],str(ports(slot)["rpc"]))
            for row in queue.matrix(a.data,"CabinLake","single"):
                if row["motion"] != "discrete":
                    self.assertEqual("--lidar" in queue.continuous_cmd(a,row),enabled and row["motion"]=="ego")
        with patch.object(full,"revision",return_value="r"):
            on = full.manifest(a)
            a.lidar = False
            off = full.manifest(a)
        self.assertNotEqual(on["planning_sensors"],off["planning_sensors"])
        self.assertEqual(len(off["jobs"]),len(on["jobs"]))
        self.assertEqual(off["planning_sensors"],planning_sensors(a))

    def test_resume_requires_matching_sensors(self):
        task = dict(episode_id=1, true_name="test", size="small", description="fixture",
                    start_pose=dict(start_position=[0.,0.,-5.],start_quaternionr=[0.,0.,0.,1.]))
        with tempfile.TemporaryDirectory() as dest, patch("benchmarks.uav_on.session.trial") as trial, \
                patch("benchmarks.uav_on.continuous.task_for", return_value=task), \
                patch("benchmarks.uav_on.continuous.revision", return_value="test"):
            args = parser().parse_args(["--platform","airsim","--motion","ego","--stage","stationary",
                                        "--scene","CabinLake","--out",dest,"--ue-bin","fixture",
                                        "--sitl-build","fixture","--resume"])
            make_plan(args)
            trial.return_value = dict(scored=False,armed=False)
            self.assertEqual(launch(args),0)
            self.assertEqual(launch(args),0)
            args.lidar = True
            with self.assertRaisesRegex(ValueError,"matching --resume"):
                launch(args)
            trial.assert_called_once()

    def test_sealed_result_rejects_sensor_swap(self):
        with tempfile.TemporaryDirectory() as dest:
            job = full.jobs()[0]
            path = full.result_at(Path(dest),job,None)
            path.parent.mkdir(parents=True)
            path.write_text(json.dumps(dict(lidar=False)))
            (path.parent/"manifest.json").write_text(json.dumps(
                dict(planning_sensors=planning_sensors(NS(lidar=False)))))
            with self.assertRaisesRegex(ValueError,"sensor profile"):
                full.verified(Path(dest),job,None,"test",planning_sensors(NS(lidar=True)))

    def test_mixed_queue_never_enables_lidar_on_discrete_control(self):
        class ReachedSimulationBoundary(Exception):
            pass

        def inspect_stack(args, pose, attempt):
            control = stack.Stack(args, pose, attempt)
            self.assertFalse(control.lidar or control.ego or control.px4)
            raise ReachedSimulationBoundary()

        with tempfile.TemporaryDirectory() as dest, patch.object(queue,"Monitor"), \
                patch.object(queue,"read_tasks",return_value=[dict(episode_id=0)]), \
                patch.object(queue,"Stack",side_effect=inspect_stack), patch.dict(queue.os.environ):
            args = NS(out=Path(dest), data=Path("unused"), model="fixture",lidar=True)
            row = dict(scene="CabinLake",episode="0",stage="mission",arm="A4-fixed")
            with self.assertRaises(ReachedSimulationBoundary):
                queue.fixed(args,row)


class LidarDataTests(unittest.TestCase):
    def test_frd_to_flu(self):
        xyz = hits_flu([1., 2., -.3, 3., -4., 1.]*4)
        np.testing.assert_allclose(xyz[:2], [[1.,-2.,.3],[3.,4.,-1.]])
        self.assertEqual(xyz.dtype, np.dtype("<f4"))
        self.assertTrue(xyz.flags.c_contiguous)
        self.assertEqual(hits_flu(room("clear")).shape, (3750,3))
        self.assertTrue(np.all(np.linalg.norm(hits_flu(room("room")),axis=1)<10.))

    def test_paired_profile_preserves_angular_and_vertical_support(self):
        conf=settings()
        self.assertEqual((conf["NumberOfChannels"],conf["RotationsPerSecond"],
                          conf["PointsPerSecond"]), (25,10,37500))
        scan=hits_flu(room("clear")).reshape(25,150,3)
        azimuth=np.rad2deg(np.unwrap(np.arctan2(scan[12,:,1],scan[12,:,0])))
        np.testing.assert_allclose(np.diff(azimuth),-2.4,atol=.001)
        elevation=np.rad2deg(np.arcsin(scan[:,0,2]/9.))
        np.testing.assert_allclose(elevation,np.arange(24,-25,-2),atol=.001)
        forward=hits_flu(room("front_wall"))
        self.assertGreater(np.count_nonzero(np.linalg.norm(forward,axis=1)<2.),10)

    def test_invalid_payloads(self):
        for data in ([],[1.]*2,[1.,0.,0.]*7,[1.,0.,0.]*8+[1.],
                     [0.,0.,0.]*8,[1.,0.,0.]*MAX_POINTS+[1.,0.,0.],
                     [float("nan"),1.,0.]*8,[1.,math.inf,0.]*8,[2.,100.,1.]*8,
                     [1.,0.,2.]*8,["1",0,0]*8,[[1.,0.,0.]]*24,None):
            with self.assertRaises(Reject):
                hits_flu(data)

    def test_local_origin_and_rotation(self):
        p = np.array([16.,-5.,.9])
        for yaw in (0.,math.pi/2,math.pi,-math.pi/2):
            r = rotation(yaw,.1,-.22)
            scan = Scan(3,7,p,r,None)
            origin, axes = sensor_pose(scan,p-[0.,0.,1.45])
            np.testing.assert_allclose(origin,[0.,0.,1.45]+r[:,2]*HEIGHT)
            np.testing.assert_allclose(axes,r)
        with self.assertRaises(Reject):
            sensor_pose(Scan(2,3,p,np.diag([1,1,-1]),None),p)

    def test_delayed_scan_uses_previous_anchors(self):
        c = ScanClock()
        for sim,t in ((100,1000),(200,1200),(300,1250)):
            c.anchor(sim,t-2,t+2)
        self.assertEqual(c.map(150,1280),1100)
        self.assertIsNone(c.map(150,1290))
        self.assertEqual(c.map(220,1290),1210)
        for t in (219,301,0):
            with self.assertRaises(Reject):
                c.map(t,1300)
        with self.assertRaises(RuntimeError):
            c.anchor(250,1400,1404)

    def test_stale_clock_gaps_or_bad_round_trip(self):
        c = ScanClock()
        with self.assertRaises(Reject):
            c.anchor(1,1,41_000_000)
        c.anchor(1,1,1)
        c.anchor(2,300_000_000,300_000_000)
        with self.assertRaises(Reject):
            c.map(2,300_000_001)
        c.anchor(3,350_000_000,350_000_000)
        with self.assertRaises(Reject):
            c.map(3,600_000_000)

    def test_only_stamp_hits_and_estimated_odometry(self):
        class Input:
            time_stamp = 150
            point_cloud = [2.,1.,0.]*8
            @property
            def pose(self):
                raise AssertionError("world pose used")
            @property
            def segmentation(self):
                raise AssertionError("semantic truth used")
        rpc = Mock()
        rpc.getLidarData.return_value = Input()
        rpc.getMultirotorState.return_value = NS(timestamp=200)
        h = History()
        h.push(1000,[0.,0.,0.],[0.,0.,0.,1.])
        h.push(1200,[2.,4.,6.],[0.,0.,1.,0.])
        r = Reader(rpc,NS(history=h))
        r.clock.anchor(100,1000,1000)
        with patch("adapters.airsim.lidar.time.time_ns",side_effect=[1198,1202]):
            scan = r.read()
        self.assertEqual(scan.stamp,1100)
        np.testing.assert_allclose(scan.body,[1.,2.,3.])
        np.testing.assert_allclose(scan.attitude,rotation(math.pi/2),atol=1e-9)
        rpc.getLidarData.assert_called_once_with(lidar_name=NAME,vehicle_name="Drone_1")


class ReceiptTests(unittest.TestCase):
    def test_sealed_counters_cannot_change_after_journal_close(self):
        r = FusionReceipts()
        r.reset(self,10)
        for stamp in (11,12,13):
            r.record(self,stamp,17)
            r.accept(stamp,100)
        self.assertTrue(r.ready(100))
        r.record(self,14,17)
        r.seal()
        final = r.summary()
        r.accept(14,150)
        self.assertEqual(r.summary(),final)
        self.assertFalse(r.ready(150))
        self.assertFalse(r.record(self,15,17))
        with self.assertRaises(RuntimeError):
            r.reset(self,160)

    def test_ack_must_match_published_scan_and_current_map(self):
        a, b = np.zeros(3), np.ones(3)
        r = FusionReceipts()
        r.reset(a,10)
        for stamp in (11,12,13,14):
            self.assertTrue(r.record(a,stamp,15))
        self.assertFalse(r.record(a,14,15))
        for stamp in (99,11,11,13,12):
            r.accept(stamp,100)
        self.assertFalse(r.ready(100))
        r.accept(14,100)
        self.assertTrue(r.ready(100))
        self.assertFalse(r.ready(600_000_014))
        r.record(a,15,15)
        r.reset(b,16)
        r.accept(15,18)
        self.assertFalse(r.record(a,17,12))
        self.assertFalse(r.record(b,15,12))
        self.assertFalse(r.ready(19))
        self.assertEqual(r.summary()["points_fused"],45)

    def test_expired_feedback(self):
        r = FusionReceipts()
        r.reset(self,100)
        for stamp in range(101,150):
            r.record(self,stamp,10)
            r.accept(stamp,stamp+600_000_000)
        self.assertFalse(r.ready(151))
        self.assertLessEqual(len(r.pending),32)

    def test_reject_missing_or_mixed_sensor_evidence(self):
        events = [dict(event="lidar_preflight",armed=False,points=[90,91,93]),
                  dict(event="map_reset"),
                  dict(event="lidar_ready",current_map_fused=4,fused=4),
                  dict(event="lidar_summary",fused=9,points_fused=800,published=10,maps=1,current_map_fused=9)]
        check_fusion(events,True)
        check_fusion([events[1]],False)
        with self.assertRaises(ValueError):
            check_fusion(events,False)
        with self.assertRaises(ValueError):
            check_fusion(events[:-1],True)
        for field,value in (("current_map_fused",1),("maps",2),("published",0),("points_fused",0)):
            bad=copy.deepcopy(events)
            bad[-1][field]=value
            with self.assertRaises(ValueError):
                check_fusion(bad,True)
