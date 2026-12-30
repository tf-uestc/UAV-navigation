import json
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np

from adapters.airsim.sim import NED_ENU
from tools.outdoor.stereo_fixture import rig_plan,verify_pose,SHIFT


class TestRig(unittest.TestCase):
    def test_both_directions_all_cameras(self):
        with tempfile.TemporaryDirectory() as d:
            for ch in range(4):
                p=Path(d)/str(ch)
                p.mkdir()
                yaw=-1.2+ch
                c,s=math.cos(yaw),math.sin(yaw)
                (p/"sensor.json").write_text(json.dumps(dict(camera=ch,time_ns=100,
                    first_body_enu=[3,4,5],first_flu_to_enu=[[c,-s,0],[s,c,0],[0,0,1]])))
                (p/"image.png").write_bytes(bytes([ch]))
            plan=rig_plan(Path(d))
            self.assertEqual(len(plan),8)
            for row in plan:
                self.assertAlmostEqual(row["yaw"],math.atan2(math.cos(-1.2+row["camera"]),math.sin(-1.2+row["camera"])))
                angle=math.pi/2-row["yaw"]
                c,s=math.cos(angle),math.sin(angle)
                q=(NED_ENU@row["ned"]).tolist()
                r=[[c,-s,0],[s,c,0],[0,0,1]]
                m=dict(row,time_ns=901,first_ns=880,last_ns=960,first_body_enu=q,
                       last_body_enu=q,first_flu_to_enu=r,last_flu_to_enu=r)
                cam=verify_pose(row,m)
                diff=cam.optical_to_enu.T@(cam.origin-row["center"])
                np.testing.assert_allclose(diff,[row["side"]*SHIFT,0.,0.],atol=1e-6)
                for override in (dict(side=-row["side"]),dict(first_ns=3),
                                 dict(time_ns=961),dict(exposure_sha="wrong"),
                                 dict(first_body_enu=[3,4,5]),dict(camera=6)):
                    with self.assertRaises(ValueError):
                        verify_pose(row,dict(m,**override))
