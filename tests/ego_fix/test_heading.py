import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from adapters.airsim.field import DEFAULT_GEO, dipole_declination, scene_declination
from adapters.airsim.geometry import Registration, Reject, optical, rotation
from adapters.airsim.instances import startup
from tools.experiments.ego_fix.heading import summarize


class CompassTests(unittest.TestCase):
    def test_dipole_follows_scene(self):
        # Published reference points from EarthUtils.hpp, independent of PX4.
        self.assertAlmostEqual(dipole_declination(47.637,-122.147),7.7500,places=3)
        self.assertAlmostEqual(dipole_declination(47.646,-122.134),7.7536,places=3)
        self.assertGreater(abs(dipole_declination(31.,121.)-dipole_declination(47.,-122.)),2.)
        for lat,lon in [(math.nan,0.),(91.,0.),(0.,-181.)]:
            with self.assertRaises(ValueError):
                dipole_declination(lat,lon)

    def test_simulation_scope(self):
        vehicle = dict(VehicleType="PX4Multirotor", UseSerial=False, UseTcp=True, ControlIp="127.0.0.1",
                       Sensors=dict(Magnetometer=dict(SensorType=4,Enabled=True)))
        cfg = dict(Vehicles=dict(Drone_1=vehicle),OriginGeopoint=DEFAULT_GEO.copy())
        self.assertAlmostEqual(scene_declination(cfg),7.751675,places=5)
        cfg["OriginGeopoint"]["Latitude"] = 31.
        self.assertNotAlmostEqual(scene_declination(cfg),7.751675,places=2)
        vehicle["UseSerial"] = True
        with self.assertRaises(ValueError):
            scene_declination(cfg)

    def test_attempt_local_parameters(self):
        with TemporaryDirectory() as path:
            root = Path(path)
            folder = root/"etc/init.d-posix"
            folder.mkdir(parents=True)
            (folder/"px4-rc.mavlink").write_text("mavlink start -x -u $udp_gcs_port_local -r 4000000 -f\n")
            (folder/"rcS").write_text(". px4-rc.params\n")
            original = folder/"px4-rc.params"
            original.write_text("# sim\n")
            for slot in range(3):
                p = startup(root/"etc", root/str(slot), slot, declination_deg=3.125)
                text = (p/"init.d-posix/px4-rc.params").read_text()
                self.assertIn("param set EKF2_DECL_TYPE 4\nparam set EKF2_MAG_DECL 3.12500000\n",text)
                self.assertEqual(original.read_text(),"# sim\n")
            p = startup(root/"etc", root/"plain", 0)
            self.assertEqual((p/"init.d-posix/px4-rc.params").read_text(),original.read_text())
            with self.assertRaises(ValueError):
                startup(root/"etc",root/"bad",0,declination_deg=math.nan)
            original.write_text("param set EKF2_MAG_DECL 5\n")
            with self.assertRaises(RuntimeError):
                startup(root/"etc",root/"ambiguous",0,declination_deg=2.)

    def test_enu_preserves_cardinals_and_checks_heading(self):
        here, world = np.array([3.,4.,5.]), np.array([91.,-2.,15.])
        for a in (0.,math.pi/2.,math.pi,-math.pi/2.):
            reg = Registration.sitl_enu(here,a+.01,world,a)
            att = rotation(a)
            step = att[:,0]*50.
            np.testing.assert_allclose(reg.world(here+step),world+step,atol=1e-10)
            np.testing.assert_allclose(reg.local(world+step),here+step,atol=1e-10)
            cam, axis = optical(reg.world(here),reg.R@att,0)
            np.testing.assert_allclose(cam,world+att[:,0],atol=1e-10)
            np.testing.assert_allclose(axis[:,2],att[:,0],atol=1e-10)
        Registration.sitl_enu(here,math.pi-.01,world,-math.pi+.01)
        for delta in [math.radians(7.4),math.radians(-3.01), math.nan]:
            with self.assertRaises(Reject):
                Registration.sitl_enu(here,delta,world,0.)

    def test_reference_windows_wrap(self):
        points = [(start+i/10.,math.remainder(angle+.2,360.))
                  for angle,start in zip([0.,90.,180.,270.,360.],[19.,27.,35.,43.,52.])
                  for i in range(30)]
        self.assertTrue(all(abs(r["signed_deg"]-.2)<1.e-6 for r in summarize(points)))
        with self.assertRaises(RuntimeError):
            summarize(points[:12])
