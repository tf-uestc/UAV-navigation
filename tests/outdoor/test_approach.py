"""Offline boundary tests. No middleware, simulator connection or driver."""
from dataclasses import FrozenInstanceError, replace
from inspect import signature
from types import SimpleNamespace as Msg
from typing import TYPE_CHECKING, get_type_hints
import unittest
from unittest.mock import patch

import numpy as np

from adapters.airsim import rolling
from adapters.airsim.geometry import Registration
from adapters.airsim.motion import Motion
from adapters.ros.outdoor import SensorReader
from navigation_core.outdoor import approach, foreground, mapping
from navigation_core.outdoor.contracts import (CameraModel, Cloud, Estimate, GroupedMapSink, MapSink,
                                                RangeProvider, RouteExecutor, TargetView)
from tools.outdoor import video
from tests.outdoor.replay_approach import compare
from tests.outdoor.test_ros_sensors import (START, MID, END, camera_pair, custom, livox,
                                             mount, odom, reader, rig)


class Single:
    def __init__(self):
        self.calls = []

    def integrate(self, scan: Cloud) -> None:
        self.calls.append(scan)


class Grouped:
    def __init__(self):
        self.calls = []

    def integrate_scan(self, groups) -> None:
        self.calls.append(groups)


if TYPE_CHECKING:
    def check_implementations(motion: Motion) -> None:
        executor: RouteExecutor = motion
        provider: RangeProvider = foreground
        single: MapSink = Single()
        grouped: GroupedMapSink = Grouped()


class Contracts(unittest.TestCase):
    def test_estimate_snapshots_lists_and_mutable_numpy_views(self):
        first = [1,2,3]
        backing = np.arange(9,dtype=np.float32)
        center = backing[1::3]
        measurement = Estimate(first,center,"lidar",.8,12)
        first[0] = -1
        backing[:] = np.nan
        self.assertEqual(measurement.surface_enu,(1.,2.,3.))
        self.assertEqual(measurement.center_enu,(1.,4.,7.))
        self.assertTrue(all(type(x) is float for x in measurement.center_enu))
        self.assertIsInstance(hash(measurement),int)
        with self.assertRaises(TypeError):
            measurement.surface_enu[0] = 12.
        with self.assertRaises(FrozenInstanceError):
            measurement.center_enu = None
        for bad in ([1.,np.nan,1.],np.ones((3,1)),[1,2],"123",42):
            with self.assertRaises(ValueError):
                replace(measurement,surface_enu=bad)

    def test_protocol_matches_motion_call_shape_and_rejects_boolean_generation(self):
        def shape(fn):
            return [(p.name,p.kind,p.default) for p in signature(fn).parameters.values()]
        self.assertEqual(shape(RouteExecutor.follow_route),shape(Motion.follow_route))
        hints = get_type_hints(RouteExecutor.follow_route)
        self.assertIs(hints["generation"],int)
        self.assertIs(hints["return"],int)
        self.assertIn("route",hints)
        self.assertNotIn("route_enu",hints)
        self.assertFalse(hasattr(SensorReader,"follow_route"))
        owner = Msg(airborne=True,stack=Msg(running=True,ego=True,px4=True),planner=True,servo=True,
                    monitor=True,telemetry=True,registration=True)
        for bad in (False,True,-1,0,2.5):
            with self.assertRaisesRegex(ValueError,"positive route generation"):
                rolling.follow_route(owner, [[1,2,3]], bad)
        marker = object()
        with patch.object(rolling,"follow_route",return_value=9) as handoff:
            result = Motion.follow_route(owner,route=[[1,2,3]],generation=8,inject=marker)
            handoff.assert_called_once_with(owner,[[1,2,3]],8,inject=marker)
            self.assertEqual(result,9)

    def test_actual_generation_changes_only_after_a_redirect(self):
        attempts, records = [], []
        def steps(points, moving):
            attempts.append((points,moving))
            if len(attempts) == 1:
                raise rolling.Redirect([[2,4,3]])
        context = Msg(mode="E2",p=Msg(ensure=lambda check:dict(gateway_session_id="g",planner_session_id="p"),
                                     seq=7),flight=Msg(check=lambda:None),measured=True,state=lambda:None,
                      generation=8,rolling=steps,log=lambda name,**data:records.append((name,data)),fault=None)
        with patch.object(rolling,"clock",return_value=1):
            result = rolling.Route.run(context,[[1,2,3]])
        self.assertEqual(type(result),int)
        self.assertEqual(result,9)
        self.assertEqual(attempts,[([[1,2,3]],False),([[2,4,3]],True)])
        self.assertEqual([(event,row["generation"]) for event,row in records],
                         [("rolling_retarget",9),("rolling_complete",9)])


class SharedAdvice(unittest.TestCase):
    def test_original_symbol_and_geometry_boundaries(self):
        self.assertIs(video.observation,approach.observation)
        self.assertIs(video.estimate,foreground.estimate)
        cam = CameraModel(END,512,512,video.K512,[1,0,0],[[0,0,1],[-1,0,0],[0,-1,0]],"front")
        measurement = Estimate([6.,0.,0.],None,"lidar",.42,3)
        self.assertEqual(video.observation(cam,[0,0,0],measurement),[2.,0.,0.])
        self.assertEqual(video.observation(cam,[0,0,0],replace(measurement,surface_enu=[21.,0,0])),
                         [17.,0.,0.])
        for change in (dict(confidence=np.nextafter(.42,0.)),dict(support=2),
                       dict(surface_enu=[np.nextafter(6.,0.),0.,0.]),
                       dict(surface_enu=[np.nextafter(21.,22.),0.,0.]),dict(source="near_depth")):
            with self.assertRaises(ValueError):
                video.observation(cam,[0.,0.,0.],replace(measurement,**change))

    def test_airsim_and_point_cloud2_same_acquisition_and_viewpoint(self):
        # Use actual FLU camera and LiDAR lever arms. Background and target are
        # constructed solely from the pixel grid and local sensor positions.
        points = []
        for lo,hi,step,z in ((-96,97,8,26.),(-24,25,12,12.)):
            points += [(1.+z,-u*z/256.,-v*z/256.-.39)
                       for u in range(lo,hi,step) for v in range(lo,hi,step)]
        scan = Msg(stamp=MID,sim_stamp=MID,body=np.array([1.,2.,3.]),attitude=np.eye(3),
                   points=np.asarray(points,dtype=np.float32))
        reg = Registration([0,0,0],0.,[10,20,4],0.)
        advice, camera, meta, delta = compare(reg,(scan.body,scan.attitude),[scan],.39,END,
                                              (375,375,625,625))
        self.assertEqual(delta,0.)
        self.assertEqual(advice.reason,"")
        self.assertEqual(advice.measurement.surface_enu,(24.,22.,7.))
        self.assertEqual(advice.range_m,12.)
        self.assertEqual(advice.observation_enu,(20.,22.,7.))
        self.assertEqual(meta["body"],[11.,22.,7.])
        self.assertEqual(camera.origin.tolist(),[12.,22.,7.])
        with self.assertRaises(FrozenInstanceError):
            advice.observation_enu = (0,0,0)

    def test_body_at_exposure_includes_child_calibration_not_camera_origin(self):
        config = replace(rig(),body_from_child=mount(x=.5),
                         body_from_optical=mount(1.,0.,.25,rotation=rig().body_from_optical[:3,:3]))
        source = reader(config,[odom(START),odom(END,x=2.)])
        with patch.object(approach,"suggest",wraps=approach.suggest) as shared:
            out = source.suggest(*camera_pair(MID),[0,0,1000,1000],intrinsics="K")
        view,body = shared.call_args.args
        np.testing.assert_array_equal(body,[.5,0.,0.])
        np.testing.assert_array_equal(view.camera.origin,[1.5,0.,.25])
        self.assertEqual(out.reason,"no_scan")
        self.assertIsNone(out.range_m)
        self.assertIsNone(out.observation_enu)

    def test_geometry_refusal_preserves_range_and_never_proposes_motion(self):
        view = TargetView(reader(rig()).target_view(*camera_pair(),box=[0,0,1000,1000],
                                                    intrinsics="K").camera,(0,0,1000,1000),())
        with patch.object(approach,"estimate",return_value=Estimate([0.,5.,0.],None,"lidar",.9,5)):
            out = approach.suggest(view,[0,0,0])
        self.assertEqual(out.range_m,5.)
        self.assertIsNone(out.observation_enu)
        self.assertIn("standoff",out.reason)

    def test_no_side_effects_on_bad_camera_or_foreign_scan(self):
        source = reader(rig())
        other = reader(source.rig,clock="other")
        foreign = livox(other, custom([(1.,0.,0.,START)]))
        rgb,info = camera_pair()
        with patch.object(approach,"suggest",side_effect=AssertionError("before validation")):
            with self.assertRaisesRegex(ValueError,"mixed calibration"):
                source.suggest(rgb,info,[0,0,1000,1000],intrinsics="K",scans=[foreign])
            with self.assertRaisesRegex(ValueError,"unsynchronized CameraInfo"):
                source.suggest(rgb,camera_pair(MID)[1],[0,0,1000,1000],intrinsics="K")


class ScanBridge(unittest.TestCase):
    def setUp(self):
        self.reader = reader(rig(),[odom(START),odom(END,x=2.)])
        self.packet = livox(self.reader,custom([(3.,0.,0.,START),(4.,0.,0.,MID),
                                                (5.,0.,0.,MID),(6.,0.,0.,END)]))

    def test_requires_explicit_sink_and_exact_confirmation(self):
        sink = Grouped()
        self.assertEqual(self.reader.offer_scan(self.packet,confirmed=True),0)
        for value in (None,False,1,"true",np.bool_(True)):
            self.assertEqual(self.reader.offer_scan(self.packet,sink=sink,confirmed=value),0)
        self.assertEqual(sink.calls,[])
        self.assertEqual(mapping.offer_scan(None,sink=sink),0)

    def test_same_origin_only_and_one_transaction(self):
        grouped, single = Grouped(), Single()
        n = self.reader.offer_scan(self.packet,sink=grouped,confirmed=True)
        self.assertEqual(n,3)
        one, = grouped.calls
        self.assertEqual([c.stamp_ns for c in one],[START,MID,END])
        self.assertEqual([c.origin[0] for c in one],[0.,1.,2.])
        self.assertEqual([len(c.points_enu) for c in one],[1,2,1])
        np.testing.assert_array_equal(np.concatenate([g.points_enu for g in one]),self.packet.cloud.points_enu)
        with self.assertRaises(ValueError):
            self.reader.offer_scan(self.packet,sink=single,confirmed=True)
        self.assertEqual(single.calls,[])
        frame = livox(self.reader,custom([(3.,0.,0.,START)]))
        self.assertEqual(self.reader.offer_scan(frame,sink=single,confirmed=True),1)
        self.assertEqual(len(single.calls),1)
        self.assertEqual(mapping.offer_scan((frame.cloud,),sink=single,confirmed=True),1)
        self.assertIs(single.calls[-1],frame.cloud)

    def test_invalid_late_group_never_emits_partial_scan(self):
        sink = Grouped()
        origins = self.packet.origins_enu.copy()
        origins[2,0] += .1
        invalid = replace(self.packet,origins_enu=origins)
        with self.assertRaisesRegex(ValueError,"multiple origins"):
            self.reader.offer_scan(invalid,sink=sink,confirmed=True)
        for source in (reader(rig()),reader(self.reader.rig,clock="reset"),
                       reader(self.reader.rig,[odom(END+250_000_000)],now=END+250_000_000)):
            with self.assertRaises(ValueError):
                source.offer_scan(self.packet,sink=sink,confirmed=True)
        for groups in ([],[self.packet.cloud]*2,list(self.packet.map_groups())[::-1]):
            with self.assertRaises(ValueError):
                mapping.offer_scan(groups,sink=sink,confirmed=True)
        self.assertEqual(sink.calls,[])


if __name__ == "__main__":
    unittest.main()
