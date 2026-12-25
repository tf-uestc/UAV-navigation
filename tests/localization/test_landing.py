"""Check the LIO-only SDF overlay without loading Gazebo or modifying PX4."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import numpy as np

from tools.localization.render_rig import contact_model
from tools.localization.impact_ulog import impact
from tools.localization.landing_report import touchdown


class ContactTest(unittest.TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        path = Path(t.name)
        self.iris = path / "iris_depth_camera" / "iris_depth_camera.sdf"
        self.dest = path / "session"
        self.model = ET.fromstring("<sdf><model><include><uri>model://iris</uri></include></model></sdf>")
        self.src = path / "iris" / "iris.sdf"
        self.src.parent.mkdir()
        (self.src.parent / "model.config").write_text("<model><sdf>iris.sdf</sdf></model>")
        self.src.write_text("""<sdf><model name="iris"><link name="base_link">
        <collision name="base_link_inertia_collision"><geometry><box><size>0.47 0.47 0.11</size></box></geometry>
        <surface><contact><ode><min_depth>0.001</min_depth><max_vel>0</max_vel></ode></contact></surface></collision>
        <collision name="other"><surface><contact><ode/></contact></surface></collision>
        </link></model></sdf>""")
        self.config = dict(profile="compliant", kp=15000., kd=110., max_vel=.15)

    def generate(self):
        return contact_model(self.dest, self.iris, self.model, self.config)

    @patch.dict(os.environ, {"UAV_LIO_CONTACT":"compliant"})
    def test_overlay_keeps_shape_and_other_contacts(self):
        before = self.src.read_bytes()
        self.assertEqual(self.generate(), self.config)
        self.assertEqual(before, self.src.read_bytes())
        self.assertEqual(self.model.findtext(".//uri"), "model://iris_lio_contact")
        updated = ET.parse(self.dest / "models/iris_lio_contact/iris.sdf")
        self.assertEqual(updated.findtext(".//size"), "0.47 0.47 0.11")
        self.assertEqual(updated.findtext(".//min_depth"), "0.001")
        for key in ("kp", "kd", "max_vel"):
            fields = updated.findall(".//ode/"+key)
            self.assertEqual(len(fields), 1)
            self.assertEqual(float(fields[0].text), self.config[key])
        self.assertEqual(len(updated.find(".//collision[@name='other']/surface/contact/ode")), 0)

    @patch.dict(os.environ, {"UAV_LIO_CONTACT":"stock"})
    def test_replay_uses_original_include(self):
        self.assertEqual(self.generate(), {"profile":"stock"})
        self.assertEqual(self.model.findtext(".//uri"), "model://iris")
        self.assertFalse(self.dest.exists())


    @patch.dict(os.environ, {"UAV_LIO_CONTACT":"compliant"})
    def test_unexpected_model_and_invalid_values_fail_closed(self):
        self.config["kd"] = float("nan")
        with self.assertRaises(ValueError):
            self.generate()
        self.src.write_text("<sdf><model/></sdf>")
        with self.assertRaises(ValueError):
            self.generate()
        self.assertFalse(self.dest.exists())


class LandingAuditTest(unittest.TestCase):
    def test_first_touch_preserves_rebound(self):
        t=np.linspace(0,10,1001)
        z=np.interp(t,[0,3,4,6,10],[1.5,.055,.55,.055,.055])
        first,floor=touchdown(t,z,0)
        self.assertLessEqual(first,3.)
        self.assertAlmostEqual(floor,.055)
        with self.assertRaises(ValueError):
            touchdown(t,z+1.,0)

    def test_ulog_uses_down_positive_velocity_and_checks_coverage(self):
        t=np.linspace(50,51,201)
        stamps=t*1e6
        gt=dict(timestamp=stamps,z=np.minimum((t-50.5)*.7,0),vz=np.where(t<50.5,.7,0))
        ctrl=dict(timestamp=stamps,vz=np.where(t<50.5,.7,1.25))
        raw={"timestamp":stamps,"accelerometer_m_s2[2]":np.where(t==50.5,62.,-9.81)}
        data=dict(vehicle_local_position_groundtruth=gt,vehicle_local_position=ctrl,sensor_combined=raw)
        row=impact(data)
        self.assertAlmostEqual(row["contact_s"],50.5)
        self.assertAlmostEqual(row["vz_before_m_s"],.7)
        self.assertAlmostEqual(row["vz_after_m_s"],1.25)
        self.assertEqual(row["accel_max_m_s2"],62.)
        raw["timestamp"]=stamps+1e6
        with self.assertRaises(ValueError):
            impact(data)
