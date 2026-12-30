"""Check the measured-odometry dwell detector without ROS or hardware."""
import unittest
from types import SimpleNamespace
import numpy as np
from adapters.airsim.ego import Planner
from adapters.airsim.ros_bridge import Telemetry


class Dwell(unittest.TestCase):
    def setUp(self):
        self.odom=object.__new__(Telemetry)
        self.odom.motion_sample=None

    def push(self,ms,v):
        self.odom.record_motion(ms*1_000_000,np.array([0.,0.,v]))
        return self.odom.motion_sample[2]

    def test_no_evidence_across_time_gap(self):
        self.assertEqual(self.push(1,0),1_000_000)
        self.assertEqual(self.push(950,0),950_000_000)
        self.assertEqual(self.push(1010,.06),950_000_000)
        self.assertEqual(self.push(1020,.05),950_000_000)
        self.assertEqual(self.push(1020,.05),1_020_000_000)

    def test_excess_speed_and_nan_interrupt_dwell(self):
        for t in range(10,860,50):
            self.assertEqual(self.push(t,.064),10_000_000)
        self.assertIsNone(self.push(861,.065))
        self.assertEqual(self.push(870,-.04),870_000_000)
        self.assertIsNone(self.push(880,np.nan))
        self.assertEqual(self.push(890,0.),890_000_000)

    def test_planner_revocation_precedes_journal_io(self):
        p=object.__new__(Planner)
        p.outdoor=None
        p.laser_map=True
        p.heartbeat=(1,2,"previous")
        def broken(*args,**kwargs):
            self.assertIsNone(p.heartbeat)
            raise OSError("disk full")
        p.log=broken
        msg=SimpleNamespace(status="NOT_READY",reason="stale_map_or_odometry",goal_id=1,
              planner_session_id="p",mission_id="m",map_ready=False,
              header=SimpleNamespace(stamp=SimpleNamespace(to_nsec=lambda:20)))
        with self.assertRaises(OSError):
            p.timing(msg)
        self.assertIsNone(p.heartbeat)
