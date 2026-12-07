#!/usr/bin/env python3
"""Target-based action manager for the isolated Phase 7 reference launch."""
import json
import math
import threading
import time
import uuid

import rospy
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseActionGoal, MoveBaseActionResult
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from following_geometry import candidates, separation, visible
from navigation_guard import Guard, planar
from swept_path import Grid, RADIUS, validate
from toddler_sim.msg import FollowingPermit, TargetObservation


def distance(a,b):
    return math.hypot(a[0]-b[0],a[1]-b[1])


def stamped(p):
    msg=PoseStamped()
    msg.header.frame_id='map'
    msg.header.stamp=rospy.Time.now()
    msg.pose.position.x,msg.pose.position.y=p[:2]
    msg.pose.orientation.z=math.sin(p[2]/2)
    msg.pose.orientation.w=math.cos(p[2]/2)
    return msg


class Following:
    def __init__(self):
        if rospy.get_param('/phase6/mode','')!='virtual' or rospy.has_param('/robot_description'):
            raise RuntimeError('Following requires the separate reference master')
        self.cfg=rospy.get_param('~')
        self.lock=threading.RLock()
        self.target=self.pose=self.scan=self.goal=self.pending=None
        self.static=self.dynamic=None
        self.guard=None
        self.hazard=False
        self.last_target=None
        self.latest_stamp=0.
        self.samples=0
        self.acquisition_start=None
        self.invalid_since=time.monotonic()
        self.issue_time=-math.inf
        self.failure_anchor=None
        self.cancelling=None
        self.completed_anchor=None
        self.worker=None
        self.last_clock=rospy.get_time()
        self.seen=False
        self.candidate_points=[]
        self.state='idle'
        self.why='waiting_for_target'
        self.goal_pub=rospy.Publisher('/move_base/goal',MoveBaseActionGoal,queue_size=1)
        self.cancel_pub=rospy.Publisher('/move_base/cancel',GoalID,queue_size=1)
        self.permit_pub=rospy.Publisher('/phase7/permit',FollowingPermit,queue_size=1,latch=True)
        self.status_pub=rospy.Publisher('/phase7/status',String,queue_size=5,latch=True)
        self.markers=rospy.Publisher('/phase7/markers',MarkerArray,queue_size=1)
        inputs=[
            ('/phase7/target',TargetObservation,self.observation),
            ('/phase7/target_lost',String,self.lost),
            ('/phase6/reference/pose',PoseWithCovarianceStamped,self.localization),
            ('/phase6/obstacle_scan',LaserScan,self.laser),
            ('/phase6/synthetic/hazard_inhibit',Bool,self.inhibit),
            ('/phase6/validation/status',String,self.guard_status),
            ('/map',OccupancyGrid,lambda m:self.grid(m,False)),
            ('/move_base/global_costmap/costmap',OccupancyGrid,lambda m:self.grid(m,True)),
            ('/move_base/result',MoveBaseActionResult,self.result),
            ('/move_base/status',GoalStatusArray,self.action_status),
        ]
        self.subs=[rospy.Subscriber(name,kind,callback,queue_size=1) for name,kind,callback in inputs]
        rospy.on_shutdown(self.stop)

    def lost(self,msg):
        if msg.data==self.cfg['target_id']:
            with self.lock:
                self.invalidate('explicit_loss')

    def invalidate(self,reason):
        if self.target is not None or self.samples:
            self.invalid_since=time.monotonic()
        self.target=None
        self.samples=0
        self.acquisition_start=None
        self.why=reason
        self.stop()

    def observation(self,msg):
        with self.lock:
            self.seen=True
            stamp=msg.header.stamp.to_sec()
            pt=msg.metric_position.point
            p=(pt.x,pt.y)
            sigma=msg.position_sigma_m
            if (msg.target_id!=self.cfg['target_id'] or not msg.visible or not msg.synthetic
                    or not msg.header.frame_id or not msg.has_metric_position
                    or msg.metric_position.header.frame_id!='map'
                    or msg.metric_position.header.stamp!=msg.header.stamp
                    or not all(math.isfinite(v) for v in (*p,pt.z,sigma,msg.confidence))
                    or abs(pt.z)>.25 or max(map(abs,p))>10
                    or not 0<=sigma<=self.cfg['maximum_position_sigma']
                    or not self.cfg['minimum_confidence']<=msg.confidence<=1.
                    or not -.05<=rospy.get_time()-stamp<=self.cfg['target_freshness']
                    or stamp<=self.latest_stamp):
                self.invalidate('invalid_observation')
                return
            if self.last_target and stamp-self.latest_stamp<1.:
                previous=self.last_target
                bound=self.cfg['maximum_target_speed']*(stamp-self.latest_stamp)+self.cfg['target_jump_slack']
                if distance(previous,p)>bound:
                    self.invalidate('inconsistent_position')
                    return
            velocity=0.
            if self.last_target and 0<stamp-self.latest_stamp<1.:
                velocity=min(self.cfg['maximum_target_speed'],distance(p,self.last_target)/(stamp-self.latest_stamp))
            self.latest_stamp=stamp
            self.last_target=p
            self.target=(p,sigma,time.monotonic(),stamp,velocity)
            if self.acquisition_start is None:
                self.acquisition_start=stamp
            self.samples=min(self.cfg['acquisition_samples'],self.samples+1)

    def localization(self,msg):
        with self.lock:
            if msg._connection_header.get('callerid')!='/navigation_reference':
                return
            p=planar(msg.pose.pose)
            cov=[msg.pose.covariance[i] for i in (0,7,35)]
            if (msg.header.frame_id=='map' and all(math.isfinite(v) for v in p+cov)
                    and all(0<=v<=.04 for v in cov[:2]) and 0<=cov[2]<=.09):
                self.pose=(p,math.sqrt(max(cov[:2])),time.monotonic(),msg.header.stamp.to_sec())
            else:
                self.pose=None
                self.invalidate('pose_uncertain')

    def laser(self,msg):
        with self.lock:
            if msg._connection_header.get('callerid')!='/navigation_reference':
                return
            forward=[v for i,v in enumerate(msg.ranges) if abs(msg.angle_min+i*msg.angle_increment)<=math.pi/4]
            self.scan=(time.monotonic(),msg.header.stamp.to_sec()) if forward and all(
                not math.isnan(v) and v>=msg.range_min for v in forward) else None

    def inhibit(self,msg):
        with self.lock:
            self.hazard=msg.data
            self.invalidate('hazard_asserted' if msg.data else 'hazard_released')

    def guard_status(self,msg):
        with self.lock:
            self.guard=json.loads(msg.data)['reason'],time.monotonic()

    def grid(self,msg,dynamic):
        if (msg.header.frame_id!='map' or len(msg.data)!=msg.info.width*msg.info.height
                or msg.info.resolution<=0 or abs(planar(msg.info.origin)[2])>1e-8):
            return
        expected='/move_base' if dynamic else '/map_server'
        if msg._connection_header.get('callerid')!=expected:
            return
        mask=bytes(int(v<0 or (v>=100 if dynamic else v!=0)) for v in msg.data)
        origin=tuple(planar(msg.info.origin)[:2])
        key=(mask,origin,msg.info.width,msg.info.height,msg.info.resolution)
        with self.lock:
            previous=self.dynamic if dynamic else self.static
            tree=previous[0] if previous and previous[1]==key else Grid(
                list(mask),msg.info.width,msg.info.height,msg.info.resolution,origin)
            rec=(tree,key,time.monotonic(),msg.header.stamp.to_sec())
            if dynamic:
                self.dynamic=rec
            else:
                self.static=rec

    def permit(self,enabled,radius=0.):
        msg=FollowingPermit()
        msg.header.stamp=rospy.Time.now()
        msg.header.frame_id='map'
        msg.permitted=enabled
        if enabled:
            msg.goal_id=self.goal['id']
            msg.target.x,msg.target.y=self.target[0]
            msg.exclusion_radius_m=radius
        self.permit_pub.publish(msg)

    def stop(self):
        self.permit(False)
        self.pending=None
        if self.goal:
            self.cancelling=(self.goal['id'],time.monotonic())
            self.cancel_pub.publish(GoalID(id=self.goal['id']))
            self.goal=None

    def result(self,msg):
        with self.lock:
            if msg._connection_header.get('callerid')!='/move_base':
                return
            if self.cancelling and msg.status.goal_id.id==self.cancelling[0]:
                self.cancelling=None
            if not self.goal or msg.status.goal_id.id!=self.goal['id']:
                return
            code=msg.status.status
            if code==3:
                self.completed_anchor=self.goal['target']
            else:
                self.failure_anchor=self.goal['target']
            self.goal=None
            self.permit(False)

    def action_status(self,msg):
        with self.lock:
            if self.goal and msg._connection_header.get('callerid')=='/move_base':
                for status in msg.status_list:
                    if status.goal_id.id==self.goal['id']:
                        self.goal['status']=status.status
                        break

    def query(self,pending,robot,target,options,grids,radius):
        chosen=None
        try:
            plan=rospy.ServiceProxy('/move_base/make_plan',GetPlan)
            for pose in options:
                if time.monotonic()>pending['deadline']:
                    break
                path=plan(stamped(robot),stamped(pose),0.).plan
                route=[robot]+[planar(p.pose) for p in path.poses]+[pose]
                if (path.poses and path.header.frame_id in ('map','')
                        and distance(planar(path.poses[-1].pose),pose)<.06
                        and separation(route,target)>radius+RADIUS
                        and (validate(route,grids) or -1)>0):
                    chosen=pose
                    break
        except rospy.ServiceException:
            pass
        with self.lock:
            if self.pending is pending:
                pending.update(done=True,choice=chosen)

    def step(self,now,sim):
        if sim<self.last_clock:
            self.latest_stamp=0.
            self.last_target=None
            self.pose=self.scan=self.dynamic=None
            self.invalidate('clock_rollback')
        self.last_clock=sim
        if self.hazard:
            self.invalidate('hazard_asserted')
            return 'hazard_inhibition','synthetic_hazard'
        if not self.pose or not Guard.fresh(self.pose[2:],now,sim,.75):
            self.invalidate('localization_invalid')
            return 'localization_invalid','pose_invalid_or_stale'
        if (not Guard.fresh(self.scan,now,sim,.45) or not self.dynamic or not self.static
                or not Guard.fresh(self.dynamic[2:],now,sim,.8)):
            self.invalidate('sensors_invalid')
            return 'stationary_observation','scan_or_costmap_unhealthy'
        if not self.guard or now-self.guard[1]>.35:
            self.invalidate('guard_stale')
            return 'stationary_observation','guard_unhealthy'
        if not self.target or not Guard.fresh(self.target[2:4],now,sim,self.cfg['target_freshness']):
            if self.target:
                self.invalidate('stale_target')
            if not self.seen:
                return 'idle','waiting_for_target'
            return ('target_acquisition' if now-self.invalid_since<self.cfg['loss_debounce']
                    else 'target_lost'),self.why
        if (self.samples<self.cfg['acquisition_samples']
                or self.target[3]-self.acquisition_start<self.cfg['acquisition_dwell']):
            return 'target_acquisition','collecting_fresh_observations'
        if self.cfg.get('observation_only', False):
            self.stop()
            return 'stationary_observation','monitoring_only'
        robot,pose_sigma=self.pose[:2]
        target,sigma=self.target[:2]
        radius=(self.cfg['child_exclusion_radius']+2*(sigma+pose_sigma)+.08
                +self.target[4]*self.cfg['target_freshness'])
        range_m=distance(robot,target)
        nominal=self.cfg['observation_distance']
        if range_m<=radius+RADIUS or range_m<nominal-self.cfg['distance_deadband']:
            self.stop()
            return 'stationary_observation','close_target_no_retreat'
        if self.failure_anchor and distance(target,self.failure_anchor)<self.cfg['replacement_deadband']:
            return 'navigation_failure','target_must_change_before_retry'
        if self.completed_anchor and distance(target,self.completed_anchor)<self.cfg['replacement_deadband']:
            return 'goal_completion','goal_arrived'
        if self.goal:
            if range_m<=nominal+self.cfg['distance_deadband'] and distance(robot,self.goal['target'])-range_m>.06:
                self.stop()
                return 'stationary_observation','approaching_target'
            if now-self.issue_time>self.cfg['goal_timeout']:
                self.failure_anchor=target
                self.stop()
                return 'navigation_failure','goal_timeout'
            changed=distance(target,self.goal['target'])>=self.cfg['replacement_deadband']
            blocked=self.guard[0] in ('target_exclusion','swept_path_blocked','local_sweep_blocked')
            if blocked or (changed and now-self.issue_time>=self.cfg['minimum_goal_interval']):
                self.stop()
                if blocked:
                    self.failure_anchor=target
                    return 'navigation_failure','guard_rejected_route'
                return 'observation_position_planning','replacing_goal'
            self.permit(True,radius)
            return 'following','goal_active'
        if range_m<=nominal+self.cfg['distance_deadband'] and visible(robot,target,(self.static[0],self.dynamic[0])):
            self.pending=None
            return 'stationary_observation','observation_band'
        if self.cancelling:
            if now-self.cancelling[1]>1.5:
                return 'navigation_failure','cancellation_unconfirmed'
            return 'observation_position_planning','waiting_for_cancel_result'
        if self.pending:
            work=self.pending
            if now>work['deadline']:
                self.pending=None
                self.failure_anchor=target
                return 'navigation_failure','planning_timeout'
            if not work['done']:
                return 'observation_position_planning','checking_routes'
            self.pending=None
            if distance(target,work['target'])>.08:
                return 'observation_position_planning','target_moved_during_query'
            goal=work['choice']
            if not goal:
                self.failure_anchor=target
                return 'navigation_failure','no_feasible_observation_pose'
            if self.goal_pub.get_num_connections()<2 or not visible(goal,target,(self.static[0],self.dynamic[0])):
                return 'observation_position_planning','waiting_for_goal_consumers_or_visibility'
            ident='phase7-'+uuid.uuid4().hex
            msg=MoveBaseActionGoal()
            msg.header.stamp=msg.goal_id.stamp=rospy.Time.now()
            msg.goal_id.id=ident
            msg.goal.target_pose=stamped(goal)
            self.goal=dict(id=ident,pose=goal,target=target,status=0)
            self.issue_time=now
            self.failure_anchor=self.completed_anchor=None
            self.goal_pub.publish(msg)
            self.permit(True,radius)
            return 'following','goal_sent'
        if (now-self.issue_time<self.cfg['minimum_goal_interval']
                or self.worker and self.worker.is_alive()):
            return 'observation_position_planning','rate_or_worker_hold'
        grids=(self.static[0],self.dynamic[0])
        options=list(candidates(robot,target,radius,nominal,grids))
        self.candidate_points=options
        self.pending=dict(target=target,deadline=now+self.cfg['planning_timeout'],done=False)
        self.worker=threading.Thread(target=self.query,args=(self.pending,robot,target,options,grids,radius),daemon=True)
        self.worker.start()
        return 'observation_position_planning','checking_routes'

    def visualize(self):
        def item(i,kind,p,diameter,color,text=''):
            m=Marker()
            m.header.frame_id='map'
            m.header.stamp=rospy.Time.now()
            m.ns='phase7'
            m.id=i
            m.type=kind
            m.pose.position.x,m.pose.position.y=p[:2]
            m.pose.position.z=.08 if kind!=Marker.TEXT_VIEW_FACING else .35
            m.pose.orientation.w=1.
            m.scale.x=m.scale.y=diameter
            m.scale.z=.14 if kind==Marker.TEXT_VIEW_FACING else .08
            m.color.r,m.color.g,m.color.b,m.color.a=color
            m.text=text
            m.lifetime=rospy.Duration(.35)
            return m
        ms=[]
        if self.target:
            target,sigma=self.target[:2]
            ms.extend([item(1,Marker.SPHERE,target,.16,(.95,.55,.1,1)),
                       item(2,Marker.CYLINDER,target,4*sigma,(1,.7,.1,.35)),
                       item(3,Marker.CYLINDER,target,2*(self.cfg['child_exclusion_radius']+2*sigma+.08),(.9,.18,.15,.25))])
        ms.extend(item(20+i,Marker.SPHERE,p,.08,(.2,.7,1,.65)) for i,p in enumerate(self.candidate_points))
        if self.goal:
            ms.append(item(4,Marker.SPHERE,self.goal['pose'],.16,(.2,1,.3,.9)))
        if self.pose:
            ms.append(item(5,Marker.TEXT_VIEW_FACING,self.pose[0],.16,(1,1,1,1),
                           self.state+' | '+self.why+' | '+(self.guard[0] if self.guard else 'guard pending')))
        self.markers.publish(MarkerArray(markers=ms))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                now,sim=time.monotonic(),rospy.get_time()
                self.state,self.why=self.step(now,sim)
                self.status_pub.publish(String(data=json.dumps(dict(stamp=sim,state=self.state,
                    reason=self.why,goal=self.goal,target=self.target[0] if self.target else None,
                    hazard=self.hazard,guard=self.guard[0] if self.guard else None,
                    localization=bool(self.pose and Guard.fresh(self.pose[2:],now,sim,.75))))))
                self.visualize()
            time.sleep(.05)


if __name__=='__main__':
    rospy.init_node('following')
    Following().run()
