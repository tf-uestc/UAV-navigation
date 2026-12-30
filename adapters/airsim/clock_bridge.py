"""Publish only the owned AirSim simulation time, never engine pose or labels.

AirSim's lockstep clock may advance far more slowly than Linux wall time. Feed
its measured state timestamp to ROS, so both planning and spline sampling follow
the plant. All safety watchdogs retain their monotonic wall-time checks.
"""
import threading
import time
from collections import deque

from .stream import connect, DRONE


class SyncEvidence:
    """Observe original MAVROS headers. Never synthesize or edit a timestamp."""
    def __init__(self):
        self.valid=self.total=self.matched=self.ticks=0
        self.last=None
        self.last_remote=self.last_odom=0
        self.lock=threading.RLock()
        self.offsets=deque(maxlen=10)
        self.details=deque(maxlen=240)
        self.recent=deque(maxlen=12)

    def status(self,msg):
        with self.lock:
            self._status(msg)

    def _status(self,msg):
        now=msg.header.stamp.to_nsec()
        ts=int(msg.remote_timestamp_ns)
        offset=int(msg.estimated_offset_ns)
        rtt=float(msg.round_trip_time_ms)
        self.total+=1
        if ts>self.last_remote and now>offset>0 and 0<=rtt<10. and abs(now-ts-offset)<80_000_000:
            self.valid+=1
            self.last_remote=ts
            self.offsets.append((offset,ts,time.monotonic_ns()))
            self.last=(now,time.monotonic_ns())
        if self.total%50==1:
            self.details.append(dict(ros_ns=now,remote_ns=ts,offset_ns=offset,rtt_ms=rtt,
                                     count=self.total,valid=self.valid))

    def observe(self,stamp):
        # LOCAL_POSITION_NED carries a millisecond boot stamp. A recent native
        # MAVROS offset must account for this precision in the published header.
        with self.lock:
            if stamp<=self.last_odom or self.valid<500:
                return
            self.last_odom=stamp
            now=time.monotonic_ns()
            hit=next(((offset,ts,when) for offset,ts,when in reversed(self.offsets)
                      if now-when<500_000_000 and stamp>offset>0
                      and (stamp-offset)%1_000_000==0),None)
            offset,ts,when=hit or self.offsets[-1]
            self.recent.append(dict(stamp_ns=stamp,offset_ns=offset,status_ns=ts,
                                    residual_ns=(stamp-offset)%1_000_000,
                                    received_ns=now,offset_age_ns=now-when,matched=bool(hit)))
            if hit:
                self.matched+=1
            else:
                self.ticks+=1

    def ready(self):
        with self.lock:
            now=time.monotonic_ns()
            return (self.valid>=505 and len(self.recent)==12 and self.last is not None
                    and now-self.last[1]<500_000_000
                    and now-self.recent[-1]["received_ns"]<250_000_000
                    and all(i["matched"] for i in self.recent))

    def record(self):
        with self.lock:
            return dict(samples=self.total,valid=self.valid,matched=self.matched,
                        ticks=self.ticks,history=list(self.details),odom_offsets=list(self.recent))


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
