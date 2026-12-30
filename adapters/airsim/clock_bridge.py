"""Publish only the owned AirSim simulation time, never engine pose or labels.

AirSim's lockstep clock may advance far more slowly than Linux wall time. Feed
its measured state timestamp to ROS, so both planning and spline sampling follow
the plant. All safety watchdogs retain their monotonic wall-time checks.
"""
import threading
import time
from collections import deque

from .stream import connect, DRONE


MS=1_000_000
WRAP=(1<<32)*MS


def unwrap(stamp,now):
    """The closest full cycle is unique within the independent age window."""
    if type(stamp) is not int or not 0<=stamp<WRAP or stamp%MS or now<WRAP:
        raise ValueError("expected a PASSTHROUGH uint32 millisecond header")
    value=stamp+((now-stamp+WRAP//2)//WRAP)*WRAP
    if not -45_000_000<=now-value<=250_000_000:
        raise ValueError("FCU and lockstep clock disagree")
    return value


class BootSamples:
    """Match unmodified local_position/odom to the flight controller wire sample.

    This time model is only valid for the owned PX4 AirSim SteppableClock.
    No measured positions, velocities or time differences are interpolated.
    """
    def __init__(self,sysid,log):
        self.sysid,self.log=sysid,log
        self.cv=threading.Condition()
        self.total=self.valid=self.matched=self.dropped=self.conflicts=0
        self.wire=deque(maxlen=64)
        self.recent=deque(maxlen=12)
        self.last=None
        self.last_drop=None
        self.last_wire=None
        self.error=None

    def raw(self,msg):
        import struct
        if msg.msgid!=32 or msg.sysid!=self.sysid or msg.compid!=1:
            return
        with self.cv:
            self.total+=1
            if (msg.framing_status!=1 or msg.magic not in (253,254)
                    or not 1<=msg.len<=28 or len(msg.payload64)!=(msg.len+7)//8):
                return
            data=b"".join(struct.pack("<Q",i) for i in msg.payload64)[:msg.len].ljust(28,b"\0")
            n,x,y,z,_,_,_=struct.unpack("<I6f",data)
            item=(n*MS,(y,x,-z),time.monotonic_ns(),msg.seq,data.hex())
            self.last_wire=(item[0],item[1],item[3])
            for old in reversed(self.wire):
                if old[0]==item[0] and old[4]!=item[4]:
                    self.conflicts+=1
                    self.error="conflicting LOCAL_POSITION_NED payloads at one boot millisecond"
                    self.cv.notify_all()
                    return
            self.wire.append(item)
            self.cv.notify_all()

    def qualify(self,header,ros,xyz):
        """Return only a raw-sample-backed conversion. Caller checks /clock again."""
        import math
        wait_until=time.monotonic_ns()+45_000_000
        with self.cv:
            try:
                stamp=unwrap(header,ros)
                while True:
                    if self.error:
                        raise ValueError(self.error)
                    now=time.monotonic_ns()
                    wire=next((x for x in reversed(self.wire)
                               if x[0]==header and 0<=now-x[2]<250_000_000),None)
                    if wire:
                        break
                    if now>=wait_until:
                        raise ValueError("missing LOCAL_POSITION_NED")
                    self.cv.wait((wait_until-now)*1.e-9)
                if not all(math.isfinite(a) and math.isfinite(b) and abs(a-b)<1.e-5
                           for a,b in zip(wire[1],xyz)):
                    self.error="wire position differs from MAVROS transform"
                    raise ValueError(self.error)
                self.matched+=1
                return dict(stamp_ns=stamp,header_ns=header,ros_ns=ros,seq=wire[3],
                            source_ns=wire[2],payload=wire[4],enu=list(xyz),sysid=self.sysid)
            except ValueError as exc:
                self.reject(str(exc),header,ros)
                return None

    def reject(self,reason,header,ros):
        with self.cv:
            self.recent.clear()
            self.dropped+=1
            self.last_drop=dict(reason=reason,header_ns=header,ros_ns=ros)
            if self.dropped<=3 or self.dropped%50==0:
                self.log("boot_reject",**self.last_drop)

    def accepted(self,record,now):
        with self.cv:
            stamp=record["stamp_ns"]
            if self.last is not None and stamp<=self.last:
                return
            if not 0<=now-stamp<=250_000_000:
                self.reject("expired at insertion",record["header_ns"],now)
                return
            if self.last is not None and stamp-self.last>160_000_000:
                self.recent.clear()
            self.last=stamp
            self.valid+=1
            entry=dict(record,accepted_ros_ns=now,received_ns=time.monotonic_ns())
            self.recent.append(entry)
            self.log("boot_sample",**entry)

    def ready(self):
        with self.cv:
            return (not self.error and len(self.recent)==12 and
                    time.monotonic_ns()-self.recent[-1]["received_ns"]<250_000_000)

    def record(self):
        with self.cv:
            return dict(method="passthrough_epoch_uint32_ms",raw_count=self.total,
                        valid=self.valid,matched=self.matched,dropped=self.dropped,
                        conflicts=self.conflicts,error=self.error,last_wire=self.last_wire,
                        last_drop=self.last_drop,ready=self.ready(),odom_offsets=list(self.recent))


class SimClock:
    def __init__(self,log):
        import rospy
        from rosgraph_msgs.msg import Clock
        if rospy.get_param("/use_sim_time",False) is not True:
            raise RuntimeError("simulator clock not selected")
        self.pub=rospy.Publisher("/clock",Clock,queue_size=1,latch=True,tcp_nodelay=True)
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
