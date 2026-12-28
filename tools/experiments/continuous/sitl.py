"""Child of check_px4.py. Receive instance 0 telemetry and pair with synthetic depth. No goals."""
import os
from pathlib import Path
from types import SimpleNamespace
import time
import sys

from adapters.airsim.stack import HERE, Stack, PORTS, established, tcp_link, wait
from adapters.airsim.ros_bridge import Telemetry
from adapters.airsim.geometry import RAY_NORM, Reject
from adapters.airsim.ego import Planner
from navigation_core.continuous import Journal
from navigation_core.storage import write_json


def stationary(out):
    if not tcp_link() or established(PORTS["ros"]):
        raise RuntimeError("expected owned local simulator wire and unused master port")
    out.mkdir(parents=True)
    stack = Stack(SimpleNamespace(controller="px4_sitl", motion="ego"), None, out)
    for k in ("ROS_MASTER_URI", "ROS_IP", "ROS_HOSTNAME", "ROS_HOME", "ROS_LOG_DIR"):
        os.environ[k] = stack.env[k]
    try:
        stack.start("mavros", ["roslaunch", "-p", str(PORTS["ros"]), str(HERE/"telemetry.launch")])
        wait(lambda: established(PORTS["ros"]), 7, stack.check, "master not ready")
        import rospy
        rospy.init_node("sitl_recorded_input", disable_signals=True)
        telemetry = Telemetry()
        planner = Planner(stack, telemetry, Journal(out/"events.jsonl"))
        def fresh():
            try:
                telemetry.current()
                return True
            except Reject:
                return False
        wait(fresh, 12, stack.check, "no fresh odometry")
        stack.running = True
        frames, last = 0, 0
        def feed():
            nonlocal frames, last
            stack.check()
            if telemetry.link[1].armed:
                raise RuntimeError("disarmed SITL only")
            telemetry.current()
            stamp = telemetry.latest[1]-20000000
            if stamp > last and len(telemetry.history.data) >= 4:
                p, r = telemetry.history.at(stamp)
                planner.depth(stamp, p, r, 3.*RAY_NORM)
                frames, last = frames+1, stamp
        planner.ensure(feed)
        while frames < 40:
            feed()
            time.sleep(.04)
        assert planner.prepared() and not telemetry.link[1].armed
        result = dict(input="synthetic_rgbd_depth_only", software="none_iris", instance=0,
                      sim_tcp=4560, mavros_udp=[14550,18570], ros=PORTS["ros"],
                      mavros_odom=len(telemetry.history.data), depth_frames=frames,
                      dropped=telemetry.history.dropped, ready=True, armed=False, goals=0)
        write_json(out/"summary.json", result)
        print(result, flush=True)
        rospy.signal_shutdown("stationary test complete")
    finally:
        stack.__exit__()


if __name__ == "__main__":
    stationary(Path(sys.argv[1]))
