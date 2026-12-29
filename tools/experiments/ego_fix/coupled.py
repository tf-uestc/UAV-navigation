"""Plan-only integration using actual MAVROS estimates from an owned PX4 SITL instance."""
import math
import threading
import time

import numpy as np

from adapters.airsim.ego import Planner
from adapters.airsim.geometry import RAY_NORM
from adapters.airsim.stack import Stack
from navigation_core.continuous import Journal


class PlanReady(Exception):
    """Stop at the motion boundary. No velocity or attitude commands are transmitted."""


class CompassPlanner:
    def __init__(self, stack, monitor, out):
        if type(stack) is not Stack or not stack.px4 or "mavros" not in stack.procs:
            raise RuntimeError("expected an isolated MAVROS process")
        self.stack, self.monitor = stack, monitor
        self.log = Journal(out/"events.jsonl")
        self.planner = Planner(stack, monitor, self.log)
        self.last_stamp = self.t = 0
        self.records = []
        self.lidar_worker = None
        self.error = None
        self.end = threading.Event()
        self.thread = threading.Thread(target=self.probe,daemon=True)

    def check(self):
        if self.end.is_set() or "px4" not in self.stack.procs or not self.stack.running:
            raise RuntimeError("not an owned simulation")
        self.stack.check()
        p, r = self.monitor.current()
        if self.monitor.link[1].armed:
            raise RuntimeError("only disarmed simulation allowed")
        if self.lidar_worker:
            self.lidar_worker.check()
        stamp = self.monitor.latest[1]
        if stamp-self.last_stamp >= 60000000:
            self.planner.depth(stamp, p, r, 9.*RAY_NORM)
            self.last_stamp = stamp

    def wait_to(self, value):
        while self.t < value:
            if self.end.wait(.032):
                raise RuntimeError("premature end of input")
            if self.t > 10.:
                self.check()

    def probe(self):
        def no_output(_):
            raise PlanReady()
        try:
            self.wait_to(11.)
            if self.stack.lidar:
                from adapters.airsim.lidar import LidarWorker, preflight
                from adapters.airsim.stream import connect
                rpc = connect(timeout=3)
                try:
                    preflight(rpc, self.monitor, self.check, self.log)
                finally:
                    rpc.client.close()
                self.lidar_worker = LidarWorker(self.planner)
                self.lidar_worker.thread.start()
            self.planner.ensure(self.check)
            if self.lidar_worker:
                self.log("lidar_ready", **self.planner.lidar.summary())
            for ref, start, length in zip((0.,90.,180.,270.,0.), (19.,27.,35.,43.,52.),
                                          (.24,.42,.48,1.2,2.4)):
                self.wait_to(start+.5)
                self.check()
                p, r = self.monitor.current()
                # Only the estimated body-forward direction enters planning.
                direction = r[:2,0] / np.linalg.norm(r[:2,0])
                yaw = math.atan2(direction[1],direction[0])
                goal = p + np.r_[length*direction,0.]
                try:
                    self.planner.follow(goal, yaw, self.check, no_output)
                except PlanReady:
                    pass
                else:
                    raise AssertionError("no plan at the control boundary")
                plans = [q for q in self.log.rows if q["event"]=="spline" and q["goal"]==self.planner.seq]
                samples = plans[-1]["samples"]
                displacement = np.subtract(samples[-1][1:],samples[0][1:])
                bearing = math.degrees(math.atan2(displacement[0],displacement[1]))
                error = math.remainder(bearing-ref,360.)
                self.records.append(dict(ned_deg=ref, desired_m=length, curve_displacement_m=float(
                    np.linalg.norm(displacement)), signed_error_deg=error, t=self.t))
                if abs(error)>2. or abs(float(np.linalg.norm(displacement))-length)>.08:
                    raise AssertionError("unexpected planned direction or displacement")
            self.wait_to(55.5)
        except Exception as exc:
            self.error = exc
        finally:
            if self.lidar_worker:
                try:
                    self.lidar_worker.stop()
                except Exception as exc:
                    self.error = self.error or exc
            # The launcher is tied to this Linux thread via PDEATHSIG. Stop
            # its process group here while the parent and master still live.
            try:
                self.stack.stop("planner")
            except Exception as exc:
                self.error = self.error or exc

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.end.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=22.)

    def close(self):
        self.end.set()
        self.thread.join(timeout=22.)
        if self.error is not None:
            raise self.error
        if self.thread.is_alive() or len(self.records)!=5:
            raise RuntimeError("incomplete integrated bench")
