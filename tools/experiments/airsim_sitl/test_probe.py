"""Local numerical and negative-control tests. No ROS or AirSim processes."""
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
import tempfile
import json
import numpy as np
from bridge import planar, ego_depth, optical_pose, RAY_NORM
from sitl_settings import convert, validate
from sensor import Front
from check_px4 import ticks


def base():
    front = dict(X=1,Y=0,Z=0,Roll=0,Pitch=0,Yaw=0,CaptureSettings=[
        dict(ImageType=2, Width=256, Height=256, FOV_Degrees=90)])
    vehicle = dict(VehicleType="SimpleFlight",Sensors={"Imu":{}},Cameras={
        "0":front, "1":{}, "2":{}, "3":{}})
    return dict(LocalHostIp="127.0.0.1",ApiServerPort=41451,SimMode="Multirotor",
                Vehicles={"Drone_1":vehicle})


class Tests(TestCase):
    def test_oblique(self):
        r = np.full((256,256), 10.)
        z = planar(r)
        self.assertAlmostEqual(z[0,0],10/(1+2*(127.5/128)**2)**.5,places=5)
        np.testing.assert_array_equal(ego_depth(planar(RAY_NORM*3)),3000)

    def test_shape(self):
        with self.assertRaises(ValueError):
            planar(np.ones((480,640)))

    def test_missing(self):
        d = np.ones((256,256))
        d[0,:6] = [0, -1, np.nan, np.inf, 100, 101]
        np.testing.assert_array_equal(ego_depth(planar(d))[0,:6],1)

    def test_enu(self):
        p, r = optical_pose([0,0,1], np.array([[0,-1,0],[1,0,0],[0,0,1]]))
        np.testing.assert_allclose(p,[0,1,1])
        np.testing.assert_allclose(r @ [0,0,1],[0,1,0])
        np.testing.assert_allclose(r @ [0,1,0],[0,0,-1])
        with self.assertRaises(ValueError):
            optical_pose(p,-np.eye(3))

    def test_independent_template(self):
        cfg = base()
        px = convert(cfg)
        self.assertEqual(cfg,base())
        self.assertEqual(px['Vehicles']['Drone_1']['Cameras'],cfg['Vehicles']['Drone_1']['Cameras'])
        with self.assertRaises(ValueError):
            validate(cfg)
        px["Vehicles"]["Drone_1"]["UseSerial"] = True
        with self.assertRaises(ValueError):
            validate(px)

    def test_perspective_read_only(self):
        frame = SimpleNamespace(time_stamp=2,height=256,width=256,image_data_float=RAY_NORM*4)
        rpc = SimpleNamespace(ping=lambda: True,listVehicles=lambda:["Drone_1"],
                              simGetImages=lambda *a, **k:[frame])
        api = SimpleNamespace(MultirotorClient=lambda **k:rpc,ImageType=SimpleNamespace(DepthPerspective=2),
                              ImageRequest=lambda *a:a)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"test.json"
            path.write_text(json.dumps(convert(base())))
            camera = Front(path,api)
            np.testing.assert_array_equal(camera.sample(),4000)
            self.assertIsNone(camera.sample())
            frame.time_stamp = 1
            with self.assertRaises(RuntimeError):
                camera.sample()

    def test_imu_fixture(self):
        with self.assertRaises(ValueError):
            next(ticks(bytes([253,45])))
