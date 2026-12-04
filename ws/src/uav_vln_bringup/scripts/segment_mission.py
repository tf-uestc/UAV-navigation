#!/usr/bin/env python3
"""Coordinate segmented observations through the verified planner and flight executor."""
import json
import math
import threading
import time
import uuid

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from navigation_core.contracts import DetectionResult, RequestKey, vector3
from navigation_core.lifecycle import CallBudget, RequestRegistry
from navigation_core.targets import ArrivalTracker, TargetEstimator, local_detour, observation_goal
from navigation_core.yaw import angle_delta, quaternion_yaw


TERMINAL = {'IDLE', 'DONE', 'FAILED', 'LANDED'}
PLAN_FAILURES = {'FAILED', 'REJECTED', 'STOP', 'MAP_NOT_READY', 'SESSION_CHANGED', 'CANCEL_TIMEOUT'}
SCAN_OFFSETS_DEG = (45, -45, 90, -90)
RETRYABLE_DETECTION = {'invalid_bbox_response', 'invalid_api_response', 'api_timeout', 'api_connect_timeout', 'api_network_error',
                       'api_http_429', 'api_http_502', 'api_http_503', 'api_http_504'}


class SegmentMission:
    def __init__(self):
        rospy.init_node('segment_mission')
        self.lock = threading.RLock()
        self.session = uuid.uuid4().hex
        self.seen = set()
        self.mission = None
        self.phase, self.reason = 'IDLE', ''
        self.deadline = self.started = 0.
        self.flight = self.planner = self.odom = None
        self.flight_session = None
        self.acknowledged_status = None
        self.epoch = None
        self.seq = self.goal_id = self.stop_id = 0
        self.goal = self.final_goal = None
        self.target = None
        self.mode = None
        self.search = []
        self.search_index = 0
        self.scan_base = None
        self.scan_index = 0
        self.acquisition_point = None
        self.rejected_standoff = None
        self.short_standoff = False
        self.after_stop = None
        self.settled_at = self.last_ros = None
        self.intended_yaw = None
        self.target_heading = None
        self.heading_mode = "initial"
        self.segment_count = 0
        self.recovery_count = 0
        self.detection_retried = False
        self.map_retried = False
        self.occupancy = None
        self.detour = []
        self.detour_used = False
        self.registry = RequestRegistry()
        self.vlm_timeout = rospy.get_param('~detection_timeout',12.)
        self.settle_timeout = float(rospy.get_param('~settle_timeout',12.))
        self.turn_timeout = float(rospy.get_param('~turn_timeout',20.))
        if (not math.isfinite(self.settle_timeout) or not 1.<self.settle_timeout<=60.
                or not math.isfinite(self.turn_timeout) or self.turn_timeout<self.settle_timeout):
            raise ValueError('invalid bounded stop/turn timeouts')
        self.estimator = TargetEstimator(max_age=self.vlm_timeout,max_jump=1.5)
        self.mission_timeout = float(rospy.get_param('~mission_timeout',720.))
        if not math.isfinite(self.mission_timeout) or self.mission_timeout <= self.vlm_timeout:
            raise ValueError('mission_timeout must exceed detection_timeout')
        self.budget = CallBudget(max_calls=rospy.get_param('~max_detections',8),
                                 max_seconds=self.mission_timeout)
        self.arrival = ArrivalTracker(position_tolerance=.23,speed_tolerance=.15,dwell=.45)
        self.fence = rospy.get_param('/uav/segment_config/fence')
        self.height = rospy.get_param('~height',1.6)
        self.visual_takeoff_height = float(rospy.get_param('~visual_takeoff_height',self.height))
        if not .8 <= self.visual_takeoff_height <= 2.3:
            raise ValueError('visual takeoff height outside flight executor limits')
        self.require_sitl_heading = rospy.get_param('~require_sitl_heading',False)
        self.heading_sample = None
        if self.require_sitl_heading:
            rospy.Subscriber('/uav/sitl/heading_ready',String,self.on_heading_ready,queue_size=1)
        self.standoff = rospy.get_param('~standoff',2.4)
        self.visual_arrival_tolerance = float(rospy.get_param('~visual_arrival_tolerance',.12))
        self.standoff_tolerance = float(rospy.get_param('~standoff_tolerance',.12))
        if (not math.isfinite(self.visual_arrival_tolerance)
                or not .03 <= self.visual_arrival_tolerance <= .23
                or not math.isfinite(self.standoff_tolerance)
                or not self.visual_arrival_tolerance <= self.standoff_tolerance <= .23):
            raise ValueError('invalid visual arrival and standoff tolerances')
        self.stride = rospy.get_param('~segment_length',1.15)
        self.manual_stride = rospy.get_param('~manual_segment_length',self.stride)
        self.max_segments = rospy.get_param('~max_segments',12)
        self.status_pub = rospy.Publisher('/uav/segment/status',String,queue_size=10,latch=True)
        self.flight_pub = rospy.Publisher('/uav/flight/command',String,queue_size=5)
        self.plan_pub = rospy.Publisher('/uav/planning/request',String,queue_size=5)
        self.detect_pub = rospy.Publisher('/uav/instruction',String,queue_size=5)
        rospy.Subscriber('/uav/segment/command',String,self.on_command,queue_size=10)
        rospy.Subscriber('/uav/flight/status',String,self.on_flight,queue_size=10)
        rospy.Subscriber('/uav/planning/readiness',String,self.on_ready,queue_size=2)
        rospy.Subscriber('/uav/planning/result',String,self.on_plan,queue_size=10)
        rospy.Subscriber('/uav/detection_result',String,self.on_detection,queue_size=10)
        rospy.Subscriber('/mavros/local_position/odom',Odometry,self.on_odom,queue_size=2)
        rospy.Subscriber('/grid_map/occupancy_inflate',PointCloud2,self.on_occupancy,queue_size=1)
        self.publish()

    @staticmethod
    def object(msg):
        try:
            data = json.loads(msg.data)
        except (TypeError,ValueError):
            return {}
        return data if isinstance(data,dict) else {}

    def publish(self):
        pending = self.registry.pending
        self.status_pub.publish(String(data=json.dumps(dict(
            mission_session_id=self.session,mission_id=self.mission,phase=self.phase,
            reason=self.reason,goal_id=self.goal_id,goal=self.goal,final_goal=self.final_goal,
            detection_request_id=pending.key.request_id if pending else None,
            intended_yaw=self.intended_yaw,observation_heading_mode=self.heading_mode,
            segment_count=self.segment_count,
            scan_offset_deg=SCAN_OFFSETS_DEG[self.scan_index-1] if self.scan_index else 0,
            detection_retried=self.detection_retried,
            detour_active=bool(self.detour),
            capture_floor=self.settled_at,stop_id=self.stop_id),allow_nan=False)))

    def on_heading_ready(self, msg):
        data=self.object(msg)
        stamp=data.get('stamp')
        counter=data.get('counter')
        sim_now=rospy.Time.now().to_sec()
        if type(stamp) not in (float,int) or not math.isfinite(stamp) or not -.02<=sim_now-stamp<=.65:
            return
        ready=(data.get('ready') is True and data.get('heading_good') is True
               and type(counter) is int and 0<=counter<=255)
        with self.lock:
            previous=self.heading_sample
            if previous and sim_now>=previous[3]:
                if stamp<previous[0] or (stamp==previous[0] and (ready or not previous[1])):
                    return
            self.heading_sample=(stamp,ready,time.monotonic(),sim_now)

    def initial_heading_ready(self, now):
        if self.mode != 'visual' or not self.require_sitl_heading:
            return True
        if self.heading_sample is None:
            return False
        stamp,ready,received,_=self.heading_sample
        return ready and 0<=now-received<=1. and -.02<=rospy.Time.now().to_sec()-stamp<=.65

    def transition(self, phase, seconds=0., reason=''):
        self.phase,self.deadline,self.reason = phase,time.monotonic()+seconds,reason
        self.publish()

    def on_odom(self,msg):
        try:
            p,q,v,w = (msg.pose.pose.position,msg.pose.pose.orientation,
                       msg.twist.twist.linear,msg.twist.twist.angular)
            if msg.header.frame_id!='map' or msg.child_frame_id!='base_link':
                return
            sample = (vector3((p.x,p.y,p.z)), vector3((v.x,v.y,v.z)),
                      quaternion_yaw((q.x,q.y,q.z,q.w)), math.hypot(w.x,w.y,w.z),
                      msg.header.stamp.to_sec(),time.monotonic())
            if not math.isfinite(sample[3]):
                return
        except ValueError:
            return
        with self.lock:
            self.odom = sample

    def on_flight(self,msg):
        data = self.object(msg)
        if not isinstance(data.get('flight_session_id'),str) or type(data.get('seq')) is not int:
            return
        with self.lock:
            self.flight = (data,time.monotonic())
            self.seq = max(self.seq,data['seq'])

    def on_ready(self,msg):
        data = self.object(msg)
        if data.get('schema_version')==1:
            with self.lock:
                self.planner = (data,time.monotonic())

    def feedback(self):
        if self.odom is None or time.monotonic()-self.odom[-1]>.5:
            return None
        age = rospy.Time.now().to_sec()-self.odom[-2]
        return self.odom if -.1<=age<=.5 else None

    def flight_status(self):
        if self.flight and time.monotonic()-self.flight[1]<.7:
            return self.flight[0]
        return {}

    def planner_status(self):
        if self.planner and time.monotonic()-self.planner[1]<.7:
            data=self.planner[0]
            if data.get('ready') is True and all(isinstance(data.get(k),str) and data[k]
                    for k in ('gateway_session_id','planner_session_id')):
                return data
        return {}

    def command_flight(self,command,**fields):
        status = self.flight_status()
        if not status and command == 'HOVER' and self.flight:
            # A stop is safe to address to the last known executor session.
            # A replacement executor rejects that session identifier.
            status = self.flight[0]
        if not status or status.get('flight_session_id')!=self.flight_session:
            return None
        self.seq += 1
        self.flight_pub.publish(String(data=json.dumps(dict(flight_session_id=self.flight_session,
            seq=self.seq,command=command,**fields),allow_nan=False)))
        return self.seq

    def inside(self,position):
        return all(self.fence[axis+'_min']<=value<=self.fence[axis+'_max']
                   for axis,value in zip('xyz',position))

    def on_command(self,msg):
        d = self.object(msg)
        if d.get('mission_session_id')!=self.session:
            return
        with self.lock:
            cmd=d.get('command')
            flight=self.flight_status()
            if cmd=='LAND' and flight.get('owns_flight'):
                self.registry.cancel()
                if self.command_flight('LAND') is not None:
                    self.transition('LANDING',40.)
                return
            if cmd=='CANCEL' and self.phase not in TERMINAL and self.phase!='LANDING':
                if d.get('mission_id')!=self.mission:
                    return
                if self.phase=='TAKEOFF':
                    self.registry.cancel()
                    self.command_flight('LAND')
                    self.transition('LANDING',40.,'cancelled')
                else:
                    self.brake('FAILED','cancelled')
                return
            if cmd!='START' or self.phase in ('LANDING','WAIT_ABORT_STOP') or not flight.get('ready') or not self.feedback():
                return
            try:
                mission=d['mission_id']
                RequestKey(mission,1)
                if mission in self.seen:
                    return
                manual=vector3(d['waypoint']) if 'waypoint' in d else None
                target=d.get('target')
                if manual is None and (not isinstance(target,str) or not target.strip()):
                    return
                # Waypoints describe additional observations after a genuine no-target response.
                search=[vector3(p) for p in d.get('search_waypoints',[])]
                if len(search)>6:
                    return
            except (TypeError,ValueError,KeyError):
                return
            if self.phase=='TAKEOFF' or (flight.get('owns_flight') and flight.get('mode') not in ('HOLD','TRACK')):
                return
            if not flight.get('owns_flight') and d.get('takeoff') is not True:
                return
            self.seen.add(mission)
            self.flight_session=flight['flight_session_id']
            self.mission,self.target,self.mode=mission,target,'manual' if manual is not None else 'visual'
            self.rejected_standoff=None
            self.short_standoff=False
            self.goal,self.final_goal=None,manual
            self.goal_id,self.segment_count,self.stop_id=0,0,0
            self.recovery_count=0
            self.map_retried=False
            self.detour.clear()
            self.detour_used=False
            self.search,self.search_index=search,0
            self.registry.begin(mission)
            self.estimator.reset()
            self.budget.begin(time.monotonic())
            self.arrival=ArrivalTracker(position_tolerance=(
                .23 if self.mode=='manual' else self.visual_arrival_tolerance),
                speed_tolerance=.15,dwell=.45)
            self.started=time.monotonic()
            self.intended_yaw=self.feedback()[2]
            if (manual is not None and not self.inside(manual)) or any(not self.inside(p) for p in search):
                if flight.get('owns_flight'):
                    self.brake('FAILED','outside_fence')
                else:
                    self.transition('FAILED',reason='outside_fence')
            elif flight.get('owns_flight'):
                self.brake('PLAN' if self.mode=='manual' else 'DETECT')
            else:
                self.heading_sample=None
                takeoff_height=self.visual_takeoff_height if self.mode=='visual' else self.height
                self.command_flight('TAKEOFF',height=takeoff_height)
                self.transition('TAKEOFF',34.)

    def brake(self, after, reason=''):
        self.registry.cancel()
        self.after_stop=(after,reason)
        if after=='DETECT':
            self.reset_scan()
        self.settled_at=None
        self.stop_id=self.command_flight('HOVER')
        if self.stop_id is None:
            self.transition('FAILED',reason=reason or 'flight_session_unavailable')
        else:
            self.transition('BRAKE',8.,reason)

    def reset_scan(self):
        self.scan_base=None
        self.scan_index=0
        self.heading_mode="initial"
        self.acquisition_point=None
        self.detection_retried=False

    def confirmed_hold(self, flight):
        fb=self.feedback()
        return (fb and flight.get('mode')=='HOLD' and flight.get('context') is None
                and flight.get('stop_id')==self.stop_id and flight.get('stop_confirmed')
                and math.hypot(*fb[1])<=.15 and fb[3]<=.12)

    def advance_scan(self):
        if self.scan_index==len(SCAN_OFFSETS_DEG):
            if self.estimator.point is None and self.search_index<len(self.search):
                self.final_goal=self.search[self.search_index]
                self.search_index+=1
                self.plan_segment('search')
            else:
                self.transition('FAILED',reason='target_not_found')
            return
        if self.scan_base is None:
            self.scan_base=self.odom[2]
        offset=SCAN_OFFSETS_DEG[self.scan_index]
        target=angle_delta(self.scan_base+math.radians(offset),0.)
        fields=dict(yaw=target)
        if offset==-90:
            # Traverse the original forward heading on the last sweep.
            fields['via']=self.scan_base
        stop_id=self.command_flight('TURN',**fields)
        if stop_id is None:
            self.brake('FAILED','scan_turn_unavailable')
            return
        self.scan_index+=1
        self.detection_retried=False
        self.intended_yaw=target
        self.stop_id=stop_id
        self.settled_at=None
        self.heading_mode="scan"
        self.transition('SCAN_TURN',self.turn_timeout)

    def align_target(self,map_only=False):
        stop_id=self.command_flight('TURN',yaw=self.target_heading)
        if stop_id is None:
            self.brake('FAILED','target_alignment_unavailable')
            return
        self.intended_yaw=self.target_heading
        self.stop_id=stop_id
        self.settled_at=None
        self.heading_mode="map_alignment" if map_only else "target_alignment"
        self.detection_retried=False
        self.transition('ALIGN_MAP' if map_only else 'ALIGN_TARGET',self.turn_timeout)

    def request_detection(self,now):
        feedback=(self.reason if self.phase=='RETRY_DETECT' and self.reason in
                  ('invalid_bbox_response','invalid_api_response') else '')
        if not self.budget.reserve(now):
            self.transition('FAILED',reason='detection_budget_exhausted')
            return
        self.registry.begin(self.mission)
        self.recovery_count=0
        key=self.registry.issue(self.target,now,self.vlm_timeout)
        self.transition('WAIT_VLM',self.vlm_timeout)
        self.detect_pub.publish(String(data=json.dumps(dict(target={'text':self.target},
            _mission_mgr_trigger=True,mission_id=self.mission,request_id=key.request_id,
            capture_after=self.settled_at,response_feedback=feedback))))

    def on_detection(self,msg):
        try:
            result=DetectionResult.from_json(msg.data)
        except (TypeError,ValueError,KeyError):
            return
        with self.lock:
            if self.phase!='WAIT_VLM':
                return
            now=time.monotonic()
            stamp=rospy.Time.now().to_sec()
            captured_result=(result.status=='SUCCEEDED' or result.reason in ('target_not_found','target_color_unconfirmed')
                             or result.reason in RETRYABLE_DETECTION)
            if captured_result and result.capture_stamp<self.settled_at:
                return
            if not self.registry.resolve(result,now,ros_now=stamp,max_age=self.vlm_timeout):
                return
            if result.status!='SUCCEEDED':
                color_unconfirmed=result.reason=='target_color_unconfirmed'
                # A first positive still needs independent confirmation. When its
                # confirmation is a miss, one fresh frame breaks the tie in place.
                missed_confirmation=(result.reason=='target_not_found' and self.acquisition_point is not None)
                if color_unconfirmed:
                    self.acquisition_point=None
                if (missed_confirmation or color_unconfirmed or result.reason in RETRYABLE_DETECTION) and not self.detection_retried:
                    self.detection_retried=True
                    self.settled_at=stamp
                    self.transition('RETRY_DETECT',6.,result.reason)
                    return
                if result.reason=='target_not_found' or color_unconfirmed:
                    self.acquisition_point=None
                    # A cloud reply can arrive after the previous hold has
                    # drifted. Request a new stop and match its confirmation
                    # before starting the next scan heading.
                    self.brake('SCAN_NEXT',result.reason)
                else:
                    self.transition('FAILED',reason=result.reason or result.status.lower())
                return
            if self.estimator.point is None:
                if self.acquisition_point is None:
                    self.acquisition_point=result.point
                    self.settled_at=stamp
                    self.transition('CONFIRM_TARGET',6.,'confirm_initial_localization')
                    return
                if math.dist(self.acquisition_point[:2],result.point[:2])>.65:
                    self.transition('FAILED',reason='initial_target_unconfirmed')
                    return
                self.acquisition_point=None
            if not self.estimator.observe(result.point,result.capture_stamp,stamp):
                self.transition('FAILED',reason='target_'+self.estimator.reason)
                return
            fb=self.feedback()
            if not fb:
                self.transition('FAILED',reason='odometry_stale')
                return
            try:
                actual=fb[0]
                distance=math.dist(actual[:2],result.point[:2])
                if distance < self.standoff-self.standoff_tolerance:
                    self.brake('FAILED','observation_too_close')
                    return
                heading=math.atan2(result.point[1]-actual[1],result.point[0]-actual[0])
                if abs(angle_delta(heading,fb[2]))>math.radians(7.):
                    self.target_heading=heading
                    self.brake('ALIGN')
                    return
                beyond=distance>self.standoff+self.standoff_tolerance
                self.short_standoff=beyond and math.hypot(distance-self.standoff,self.height-actual[2])<.32
                final=observation_goal(actual,result.point,self.height,self.standoff,self.fence,
                                       min_step=.32 if beyond else 0.,rejected=self.rejected_standoff)
                if not beyond:
                    flight=self.flight_status()
                    if (flight.get('flight_session_id')!=self.flight_session
                            or not flight.get('owns_flight') or not self.confirmed_hold(flight)):
                        self.brake('DETECT','arrival_hold_unconfirmed')
                        return
                    self.final_goal=actual
                    self.transition('DONE',reason='observation_standoff_reached')
                    return
                self.final_goal=final.position
            except (KeyError,ValueError):
                self.transition('FAILED',reason='observation_outside_fence')
                return
            self.map_retried=False
            self.plan_segment('approach')

    def on_occupancy(self,msg):
        if msg.header.frame_id!='map' or not {'x','y','z'} <= {f.name for f in msg.fields}:
            return
        with self.lock:
            ready=self.planner_status()
            if ready:
                self.occupancy=(msg,time.monotonic(),ready['planner_session_id'])

    def plan_segment(self,kind,require_detour=False):
        fb=self.feedback()
        if not fb:
            self.transition('FAILED',reason='odometry_stale')
            return
        start=fb[0]
        while self.detour and math.dist(start,self.detour[0])<=.23:
            self.detour.pop(0)
        destination=self.detour[0] if self.detour else self.final_goal
        distance=math.dist(start,destination)
        tolerance=self.visual_arrival_tolerance if kind=='approach' else .23
        if distance<=tolerance:
            if kind=='approach':
                # Only a fresh visual result may certify the final standoff.
                self.brake('DETECT')
            elif kind=='search':
                self.request_detection(time.monotonic())
            else:
                self.transition('DONE',reason='destination_reached')
            return
        if self.segment_count>=self.max_segments:
            self.transition('FAILED',reason='segment_budget_exhausted')
            return
        stride=self.manual_stride if kind=='manual' else self.stride
        ratio=min(1.,stride/distance)
        self.goal=tuple(a+(b-a)*ratio for a,b in zip(start,destination))
        if kind=='manual' and not self.detour_used and self.occupancy:
            cloud,received,session=self.occupancy
            ready=self.planner_status()
            # EGO's inflated-map message has no capture stamp. Pair its receive
            # window with the same live planner's depth/odometry readiness.
            if ready and ready['planner_session_id']==session and time.monotonic()-received<=.6:
                cells=point_cloud2.read_points(cloud,field_names=('x','y','z'),skip_nans=True)
                route=local_detour(start,self.goal,cells,self.inside)
                if route:
                    self.detour=list(route)
                    self.detour_used=True
                    self.goal=self.detour[0]
        if require_detour and not self.detour:
            self.transition('FAILED',reason='planner_stop')
            return
        if not self.inside(self.goal):
            self.transition('FAILED',reason='segment_outside_fence')
            return
        self.kind=kind
        if self.detour:
            heading=math.atan2(self.goal[1]-start[1],self.goal[0]-start[0])
            if abs(angle_delta(heading,fb[2]))>math.radians(7.):
                self.target_heading=heading
                self.brake('ALIGN_PLAN')
                return
        self.goal_id+=1
        self.epoch=None
        self.transition('AUTHORIZE',5.)

    def handle_unknown_space(self, reason):
        if self.map_retried:
            self.brake('FAILED',reason)
        else:
            self.map_retried=True
            self.brake('OBSERVE_MAP',reason)

    def handle_occupied_path(self):
        if self.kind=='manual' and not self.detour_used and self.recovery_count<1:
            self.recovery_count+=1
            self.brake('REPLAN','planner_stop')
        else:
            self.brake('FAILED','occupied_trajectory')

    def on_plan(self,msg):
        d=self.object(msg)
        with self.lock:
            if (self.phase not in ('WAIT_PLAN','TRACK') or not self.epoch
                    or (d.get('mission_id'),d.get('goal_id'))!=(self.mission,self.goal_id)
                    or (d.get('gateway_session_id'),d.get('planner_session_id'))!=self.epoch):
                return
            status=d.get('status')
            reason=d.get('reason')
            if status=='FAILED' and reason in ('unknown_trajectory','outside_known_map'):
                self.handle_unknown_space(reason)
            elif self.phase=='TRACK' and (status=='STOP' or
                    status=='FAILED' and reason=='occupied_trajectory'):
                self.handle_occupied_path()
            elif (self.phase=='WAIT_PLAN' and status=='REJECTED' and reason=='invalid_or_occupied_goal'
                  and self.kind=='approach' and self.short_standoff and self.rejected_standoff is None):
                # Re-measure while holding, then offer a distinct point on the
                # same observation circle. Both points need full EGO authorization.
                self.rejected_standoff=self.goal
                self.brake('DETECT','short_standoff_goal_rejected')
            elif status in PLAN_FAILURES:
                self.brake('FAILED','planner_'+status.lower())

    def tick(self,now):
        if self.phase in TERMINAL:
            return
        flight=self.flight_status()
        stamp=rospy.Time.now().to_sec()
        if self.last_ros is not None and stamp<self.last_ros:
            self.occupancy=None
            self.heading_sample=None
            self.brake('FAILED','ros_clock_reset')
            self.last_ros=stamp
            return
        self.last_ros=stamp
        if flight and flight['flight_session_id']!=self.flight_session:
            self.registry.cancel()
            self.transition('FAILED',reason='flight_session_changed')
            return
        if self.phase == 'WAIT_ABORT_STOP':
            if (flight and flight.get('mode') == 'HOLD' and flight.get('context') is None
                    and flight.get('stop_confirmed') and
                    ((self.stop_id is not None and flight.get('stop_id') == self.stop_id)
                     or flight.get('reason') == 'mission_feedback_timeout')):
                self.transition('FAILED',reason='flight_feedback_unavailable')
            elif now >= self.deadline:
                self.transition('FAILED',reason='flight_feedback_unavailable_stop_unconfirmed')
            return
        if self.phase=='LANDING':
            if flight and not flight.get('owns_flight') and flight.get('mode')=='COMPLETE':
                self.transition('LANDED',reason=self.reason)
            elif now>=self.deadline:
                self.transition('FAILED',reason='landing_feedback_timeout')
            return
        if self.phase=='TAKEOFF':
            if flight.get('mode')=='HOLD' and flight.get('owns_flight') and self.initial_heading_ready(now):
                self.brake('PLAN' if self.mode=='manual' else 'DETECT')
            elif flight.get('mode')=='FAILED' or now>=self.deadline:
                self.command_flight('LAND')
                waiting_heading=flight.get('mode')=='HOLD' and flight.get('owns_flight')
                self.transition('FAILED',reason='takeoff_heading_unavailable' if waiting_heading else 'takeoff_failed')
            return
        if not flight:
            self.registry.cancel()
            self.stop_id = self.command_flight('HOVER')
            self.transition('WAIT_ABORT_STOP', self.settle_timeout, 'flight_feedback_unavailable')
            return
        if not flight.get('owns_flight') or flight.get('mode') in ('FAILED','LANDING','COMPLETE'):
            self.registry.cancel()
            self.transition('FAILED',reason='flight_feedback_unavailable')
            return
        status_at = flight.get('status_at')
        if (self.phase in ('AUTHORIZE','WAIT_PLAN','TRACK') and self.epoch and status_at is not None
                and status_at != self.acknowledged_status
                and flight.get('context') == [self.mission, self.goal_id, self.epoch[1]]):
            self.flight_pub.publish(String(data=json.dumps(dict(command='ACK_STATUS', status_at=status_at,
                context=flight['context'], flight_session_id=self.flight_session))))
            self.acknowledged_status = status_at
        if now-self.started>self.mission_timeout and self.phase not in ('BRAKE','SETTLE'):
            self.brake('FAILED','mission_deadline')
            return
        if self.phase in ('BRAKE','SETTLE'):
            fb=self.feedback()
            if (self.phase=='BRAKE' and flight.get('stop_id')==self.stop_id
                    and flight.get('mode')=='HOLD' and flight.get('context') is None):
                self.transition('SETTLE',self.settle_timeout,self.reason)
            still = fb and math.sqrt(sum(v*v for v in fb[1]))<=.15 and fb[3]<=.12
            if self.phase=='SETTLE' and still and flight.get('stop_id')==self.stop_id and flight.get('stop_confirmed'):
                if self.settled_at is None:
                    self.settled_at=stamp
                    self.intended_yaw=fb[2]
                if stamp>=self.settled_at+.18:
                    after,reason=self.after_stop
                    if after=='DETECT':
                        if not self.initial_heading_ready(now):
                            if now>=self.deadline:
                                self.brake('FAILED','observation_heading_unavailable')
                            return
                        self.request_detection(now)
                    elif after=='PLAN':
                        self.plan_segment('manual' if self.mode=='manual' else self.kind)
                    elif after=='REPLAN':
                        self.plan_segment(self.kind,require_detour=reason=='planner_stop')
                    elif after=='OBSERVE_MAP':
                        self.transition('OBSERVE_MAP',3.,reason)
                    elif after=='ALIGN_PLAN':
                        self.align_target(map_only=True)
                    elif after=='ALIGN':
                        self.align_target()
                    elif after=='SCAN_NEXT':
                        self.advance_scan()
                    else:
                        self.transition(after,reason=reason)
                    return
            else:
                self.settled_at=None
            if now>=self.deadline:
                self.command_flight('LAND')
                self.transition('FAILED',reason='stop_confirmation_timeout')
        elif self.phase=='OBSERVE_MAP':
            if now>=self.deadline:
                self.transition('FAILED',reason='map_observation_timeout')
            elif (stamp>=self.settled_at+1.0 and self.planner_status()
                    and self.confirmed_hold(flight)):
                self.plan_segment(self.kind)
        elif self.phase in ('SCAN_TURN','ALIGN_TARGET','ALIGN_MAP'):
            fb=self.feedback()
            still=(fb and flight.get('mode')=='HOLD' and flight.get('context') is None
                   and flight.get('stop_id')==self.stop_id and flight.get('stop_confirmed')
                   and abs(angle_delta(self.intended_yaw,fb[2]))<=math.radians(7.)
                   and math.hypot(*fb[1])<=.15 and fb[3]<=.12)
            if still:
                if self.settled_at is None:
                    self.settled_at=stamp
                if stamp>=self.settled_at+.22:
                    if self.phase=='ALIGN_MAP':
                        self.brake('OBSERVE_MAP','detour_view')
                    else:
                        self.request_detection(now)
                    return
            else:
                self.settled_at=None
            if now>=self.deadline:
                self.brake('FAILED','map_alignment_timeout' if self.phase=='ALIGN_MAP' else 'target_alignment_timeout' if self.phase=='ALIGN_TARGET' else 'scan_turn_timeout')
        elif self.phase in ('RETRY_DETECT','CONFIRM_TARGET'):
            confirmation=self.phase=='CONFIRM_TARGET'
            delay=.22 if confirmation or self.reason=='invalid_bbox_response' else .65
            if self.confirmed_hold(flight) and stamp>=self.settled_at+delay:
                self.request_detection(now)
            elif now>=self.deadline:
                reason='confirmation_observation_unstable' if confirmation else 'retry_observation_unstable'
                self.brake('FAILED',reason)
        elif self.phase=='WAIT_VLM':
            if now>=self.deadline:
                self.registry.cancel()
                self.transition('FAILED',reason='detection_timeout')
        elif self.phase=='AUTHORIZE':
            ready=self.planner_status()
            if not self.epoch and ready:
                self.epoch=ready['gateway_session_id'],ready['planner_session_id']
                self.command_flight('BEGIN',mission_id=self.mission,goal_id=self.goal_id,require_status_ack=True,
                    gateway_session_id=self.epoch[0],planner_session_id=self.epoch[1])
            if self.epoch and flight.get('context')==[self.mission,self.goal_id,self.epoch[1]]:
                self.transition('WAIT_PLAN',9.)
                self.plan_pub.publish(String(data=json.dumps(dict(schema_version=1,frame_id='map',
                    mission_id=self.mission,goal_id=self.goal_id,gateway_session_id=self.epoch[0],
                    goal=self.goal))))
            elif now>=self.deadline:
                self.brake('FAILED','planning_authorization_timeout')
        elif self.phase=='WAIT_PLAN':
            if flight.get('mode')=='TRACK' and flight.get('context')==[self.mission,self.goal_id,self.epoch[1]]:
                self.segment_count+=1
                self.transition('TRACK',20.)
            elif flight.get('reason')=='trajectory_outside_fence':
                self.brake('FAILED','trajectory_outside_fence')
            elif now>=self.deadline:
                self.brake('FAILED','planning_timeout')
        elif self.phase=='TRACK':
            fb=self.feedback()
            if not fb or flight.get('context')!=[self.mission,self.goal_id,self.epoch[1]]:
                if fb and flight.get('reason') in ('planner_unknown_trajectory','planner_outside_known_map'):
                    self.handle_unknown_space(flight['reason'][len('planner_'):])
                elif fb and flight.get('reason') in ('planner_occupied_trajectory','ego_stop','planner_stop'):
                    self.handle_occupied_path()
                elif fb and flight.get('reason')=='discontinuous_trajectory' and self.recovery_count<1:
                    self.recovery_count+=1
                    self.brake('REPLAN','replan_from_settled_pose')
                else:
                    self.brake('FAILED','trajectory_lost')
            elif self.arrival.update(fb[0],fb[1],self.goal,now):
                self.map_retried=False
                if self.mode=='manual' or self.kind=='search' and math.dist(fb[0],self.final_goal)>.23:
                    self.brake('PLAN')
                else:
                    self.brake('DETECT')
            elif now>=self.deadline:
                self.brake('FAILED','arrival_timeout')

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.tick(time.monotonic())
            time.sleep(.04)


if __name__=='__main__':
    SegmentMission().run()
