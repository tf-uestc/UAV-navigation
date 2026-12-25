import json
import math
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

import numpy as np
from navigation_core.localization.transforms import Alignment, mounting, inverse, quat_matrix
from navigation_core.localization.health import Guard
from run import parser, make_plan
from tools.localization.render_rig import generate


class Estimation(unittest.TestCase):
    def test_quaternion_convention(self):
        a=math.sqrt(.5)
        np.testing.assert_allclose(quat_matrix([0,0,a,a]) @ [1,0,0],[0,1,0],atol=1e-12)
        for q in ([0]*4,[0,0,np.nan,1],[1]*4):
            with self.assertRaises(ValueError):
                quat_matrix(q)

    def test_stationary_turn_removes_lever_arm(self):
        imu=mounting([.04,0,.08,0,.35,0])
        map_start=mounting([1,2,1.4,0,0,.8])
        sensor_start=mounting([.4,-.3,.2,0,0,0])
        align=Alignment(imu,map_start,sensor_start)
        for angle in np.linspace(0,2*math.pi,9):
            pose=map_start @ mounting([0,0,0,0,0,angle])
            local=inverse(align.map_from_local) @ pose @ imu
            vel=local[:3,:3] @ imu[:3,:3].T @ np.array([0,.04,0])
            body,v,w=align.convert(local,vel,imu[:3,:3].T @ [0,0,1])
            np.testing.assert_allclose(body,pose,atol=1e-9)
            np.testing.assert_allclose(w,[0,0,1],atol=1e-9)
            np.testing.assert_allclose(v,np.zeros(3),atol=1e-9)

    def test_world_to_body_speed(self):
        align=Alignment(np.eye(4),np.eye(4),np.eye(4))
        _,v,_=align.convert(mounting([1,2,3,0,0,math.pi/2]), [1,0,0], [0,0,0])
        np.testing.assert_allclose(v,[0,-1,0],atol=1e-9)

    def test_faults_are_latched(self):
        for stamp,now,x,yaw,v in [(1.1,1.8,0,0,0),(1.5,1.5,0,0,0),(.8,.8,0,0,0),
                                  (1.02,1.02,1,0,0),(1.02,1.02,0,1,0),
                                  (1.02,1.02,0,0,float("nan")),(1.02,1.02,0,0,10)]:
            g=Guard()
            self.assertTrue(g.accept(1,1,np.eye(4),[0]*3,[0]*3))
            self.assertFalse(g.accept(stamp,now,mounting([x,0,0,0,0,yaw]),[v]*3,[0]*3))
            self.assertIsNotNone(g.fault)
            self.assertFalse(g.accept(1.1,1.1,np.eye(4),[0]*3,[0]*3))

    def test_cli_preserves_legacy(self):
        def args(flags):
            a=parser().parse_args(flags.split())
            make_plan(a)
            return a
        self.assertEqual(args('--platform gazebo --scene warehouse').localization,'legacy')
        self.assertEqual(args('--platform gazebo --scene warehouse --localization fast_livo --camera d435i').imu,'internal')
        for line in ['--platform airsim --scene CabinLake --localization mavros',
                     '--platform gazebo --scene warehouse --imu internal']:
            with self.assertRaises(ValueError):
                args(line)

    def test_rig_matches_static_tf_and_lio(self):
        with tempfile.TemporaryDirectory() as t:
            path=Path(t)
            iris=path/'fixture.sdf'
            iris.write_text('<sdf><model><include><uri>model://depth_camera</uri><pose/></include></model></sdf>')
            a=generate(path,iris,path,'default','internal',False)
            np.testing.assert_allclose(a['extrin_calib']['extrinsic_T'],np.zeros(3),atol=1e-9)
            self.assertEqual(list(map(float,ET.parse(path/'iris.sdf').find('.//pose').text.split())),
                             a['body_camera'])
            with self.assertRaises(ValueError):
                generate(path,iris,path,'default','internal',True)
