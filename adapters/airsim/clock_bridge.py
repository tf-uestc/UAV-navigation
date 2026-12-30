"""Publish only the owned AirSim simulation time, never engine pose or labels.

AirSim's lockstep clock may advance far more slowly than Linux wall time. Feed
its measured state timestamp to ROS, so both planning and spline sampling follow
the plant. All safety watchdogs retain their monotonic wall-time checks.
"""
import threading
import time

from .stream import connect, DRONE


class SimClock:
    def __init__(self,log):
        import rospy
        from rosgraph_msgs.msg import Clock
        if rospy.get_param("/use_sim_time",False) is not True:
            raise RuntimeError("simulator clock not selected")
        self.pub=rospy.Publisher("/clock",Clock,queue_size=1,latch=True)
        self.log=log
        self.done=threading.Event()
        self.connected=threading.Event()
        self.error=None
        self.last=time.monotonic()
        self.last_ns=self.count=self.repeated=0
        self.max_gap=0.
        self.thread=threading.Thread(target=self.loop,daemon=True)
        self.thread.start()
        if not self.connected.wait(7.) or self.error:
            self.done.set()
            raise RuntimeError("simulator time unavailable") from self.error
        until=time.monotonic()+4.
        while not rospy.Time.now().to_nsec():
            self.check()
            if time.monotonic()>until:
                self.done.set()
                raise RuntimeError("private ROS clock not ticking")
            time.sleep(.01)
        self.log("time_domain",source="AirSim.state.timestamp",sim_ns=self.last_ns,
                 ros_ns=rospy.Time.now().to_nsec(),mono_ns=time.monotonic_ns(),wall_ns=time.time_ns())

    def loop(self):
        import rospy
        from rosgraph_msgs.msg import Clock
        rpc=None
        try:
            rpc=connect(3)
            while not self.done.is_set():
                when=time.monotonic()
                t=int(rpc.getMultirotorState(vehicle_name=DRONE).timestamp)
                if t<=0 or t<self.last_ns:
                    raise RuntimeError("simulator clock reset")
                if t==self.last_ns:
                    self.repeated+=1
                else:
                    self.pub.publish(Clock(clock=rospy.Time(t//10**9,t%10**9)))
                    now=time.monotonic()
                    self.max_gap=max(self.max_gap,now-self.last)
                    self.last_ns,self.last=t,now
                    self.count+=1
                    self.connected.set()
                self.done.wait(max(.002,.012-(time.monotonic()-when)))
        except BaseException as exc:
            self.error=exc
            self.connected.set()
        finally:
            if rpc is not None:
                rpc.client.close()

    def check(self):
        if self.error:
            raise RuntimeError("simulator clock failed") from self.error
        if time.monotonic()-self.last>.25:
            raise RuntimeError("simulator time stalled")

    def close(self):
        self.done.set()
        self.thread.join(4.)
        if self.thread.is_alive():
            raise TimeoutError("simulator clock did not exit")
        self.log("clock_summary",sent=self.count,repeats=self.repeated,
                 max_gap_s=self.max_gap,sim_ns=self.last_ns)
        self.pub.unregister()
