#!/usr/bin/env python3
"""Fail-closed diagnostic validator. Its only Twist output is reference-only."""
import json
import math
import threading
import time

import rospy
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseActionGoal, MoveBaseActionResult
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from qualification_metrics import compose_pose
from swept_path import Grid, validate

RAW='/phase6/diagnostic/cmd_vel'
VALIDATED='/phase6/reference/validated_cmd_vel'


def planar(p):
    q=p.orientation
    return [p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]


class Guard:
    def __init__(self):
        self.lock=threading.RLock()
        self.goal=self.route=self.command=self.pose=self.scan=None
        self.active=False
        self.static=self.dynamic=None
        self.hazard=False
        self.scan_forward_ok=True
        self.last_sim=None
        self.mode=rospy.get_param('/phase6/mode')
        if self.mode not in ('virtual','stationary_jethexa'):
            raise ValueError('Unknown diagnostic launch')
        self.forward_cone=rospy.get_param('~forward_cone',False)
        self.cached=None
        self.following_enabled=rospy.get_param('/phase7/enabled',False)
        self.following_permit=None
        self.vel=rospy.Publisher(VALIDATED,Twist,queue_size=1)
        self.status=rospy.Publisher('/phase6/validation/status',String,queue_size=5,latch=True)
        inputs=[
            (RAW,Twist,self.twist),
            ('/map',OccupancyGrid,lambda m:self.grid(m,False)),
            ('/move_base/global_costmap/costmap',OccupancyGrid,lambda m:self.grid(m,True)),
            ('/move_base/NavfnROS/plan',Path,self.path),
            ('/move_base/goal',MoveBaseActionGoal,self.new_goal),
            ('/move_base/cancel',GoalID,self.cancel),
            ('/move_base/status',GoalStatusArray,self.action_status),
            ('/move_base/result',MoveBaseActionResult,self.result),
            ('/phase6/obstacle_scan',LaserScan,self.laser),
            ('/phase6/synthetic/hazard_inhibit',Bool,self.inhibit),
            ('/phase6/reference/pose' if self.mode=='virtual' else '/amcl_pose',
                PoseWithCovarianceStamped,self.localization),
        ]
        if self.following_enabled:
            from toddler_sim.msg import FollowingPermit
            inputs.append(('/phase7/permit',FollowingPermit,self.permit))
        self.subs=[rospy.Subscriber(topic,msg,callback,queue_size=1 if topic==RAW else 10)
                   for topic,msg,callback in inputs]

    def reset(self):
        self.goal=self.route=self.command=None
        self.active=False
        self.cached=None

    def grid(self,msg,dynamic):
        with self.lock:
            if msg._connection_header.get('callerid')!=('/move_base' if dynamic else '/map_server'):
                return
            if (msg.header.frame_id!='map' or msg.info.resolution<=0
                    or abs(planar(msg.info.origin)[2])>1e-8):
                if dynamic:
                    self.dynamic=None
                else:
                    self.static=None
                return
            mask=bytes(int(v<0 or (v>=100 if dynamic else v!=0)) for v in msg.data)
            previous=self.dynamic if dynamic else self.static
            signature=(mask,msg.info.width,msg.info.height,msg.info.resolution,tuple(planar(msg.info.origin)[:2]))
            tree=previous[1] if previous and previous[0]==signature else Grid(
                list(mask),msg.info.width,msg.info.height,msg.info.resolution,planar(msg.info.origin)[:2])
            record=(signature,tree,time.monotonic(),msg.header.stamp.to_sec())
            if dynamic:
                self.dynamic=record
            else:
                self.static=record

    def new_goal(self,msg):
        with self.lock:
            self.reset()
            if msg.goal_id.id and msg.goal.target_pose.header.frame_id=='map':
                self.goal=(msg.goal_id.id,planar(msg.goal.target_pose.pose),msg.goal_id.stamp)

    def cancel(self,msg):
        with self.lock:
            if self.goal and (msg.id==self.goal[0] or not msg.id and
                              (msg.stamp.is_zero() or self.goal[2]<=msg.stamp)):
                self.reset()
                self.publish(Twist(),'goal_cancelled',None)

    def result(self,msg):
        if msg._connection_header.get('callerid')!='/move_base':
            return
        with self.lock:
            if self.goal and msg.status.goal_id.id==self.goal[0]:
                self.reset()
                self.publish(Twist(),'planner_terminal_{}'.format(msg.status.status),None)

    def action_status(self,msg):
        if msg._connection_header.get('callerid')!='/move_base':
            return
        with self.lock:
            if self.goal:
                self.active=any(s.goal_id.id==self.goal[0] and s.status==1 for s in msg.status_list)

    def path(self,msg):
        if msg._connection_header.get('callerid')!='/move_base':
            return
        with self.lock:
            self.route=None
            if not self.goal or msg.header.frame_id!='map' or not msg.poses:
                return
            route=[planar(p.pose) for p in msg.poses]
            if any(p.header.frame_id not in ('','map') for p in msg.poses):
                return
            if math.hypot(route[-1][0]-self.goal[1][0],route[-1][1]-self.goal[1][1])<=.06:
                self.route=(route,time.monotonic(),msg.header.stamp.to_sec())

    def twist(self,msg):
        with self.lock:
            if msg._connection_header.get('callerid')=='/move_base':
                self.command=(msg,time.monotonic())

    def laser(self,msg):
        with self.lock:
            if (msg._connection_header.get('callerid') in ('/navigation_reference','/navigation_scan')
                    and msg.header.stamp.to_sec()>0):
                self.scan=(time.monotonic(),msg.header.stamp.to_sec())
                forward=[r for i,r in enumerate(msg.ranges)
                         if abs(msg.angle_min+i*msg.angle_increment)<=math.pi/4]
                self.scan_forward_ok=bool(forward) and all(
                    not math.isnan(r) and r>=msg.range_min for r in forward)

    def localization(self,msg):
        with self.lock:
            if msg._connection_header.get('callerid') not in ('/amcl','/navigation_reference'):
                return
            p=planar(msg.pose.pose)
            cov=[msg.pose.covariance[i] for i in (0,7,35)]
            if (msg.header.frame_id!='map' or not all(math.isfinite(v) for v in p+cov)
                    or any(not 0<=v<=.04 for v in cov[:2]) or not 0<=cov[2]<=.09):
                self.pose=None
            else:
                self.pose=(p,time.monotonic(),msg.header.stamp.to_sec())

    def inhibit(self,msg):
        with self.lock:
            self.hazard=msg.data
            self.command=None
            if self.hazard:
                self.publish(Twist(),'synthetic_hazard',None)

    def permit(self,msg):
        if msg._connection_header.get('callerid')!='/following':
            return
        with self.lock:
            pt=(msg.target.x,msg.target.y)
            if (msg.permitted and msg.header.frame_id=='map'
                    and all(math.isfinite(v) for v in pt+(msg.exclusion_radius_m,))
                    and .30<=msg.exclusion_radius_m<=1.5):
                self.following_permit=(msg.goal_id,pt,msg.exclusion_radius_m,
                                       time.monotonic(),msg.header.stamp.to_sec())
            else:
                self.following_permit=None
                self.command=None
                self.publish(Twist(),'following_inhibited',None)

    @staticmethod
    def fresh(stamp,now,sim,limit):
        return stamp is not None and now-stamp[0]<=limit and -.05<=sim-stamp[1]<=limit

    def decision(self,now,sim):
        if self.hazard:
            return 'synthetic_hazard',None
        if not self.goal or not self.active:
            return 'no_active_goal',None
        following=getattr(self,'following_enabled',False)
        lease=self.following_permit if following else None
        if following and (not lease or lease[0]!=self.goal[0] or not self.fresh(lease[3:],now,sim,.25)):
            return 'following_lease_missing',None
        if not self.fresh(self.scan,now,sim,.45):
            return 'scan_stale',None
        if not self.scan_forward_ok:
            return 'scan_forward_obstructed',None
        if not self.pose or not self.fresh(self.pose[1:],now,sim,.75):
            return 'localization_invalid_or_stale',None
        if not self.dynamic or not self.static or not self.fresh(self.dynamic[2:],now,sim,.80):
            return 'costmap_stale',None
        if not self.route or not self.fresh(self.route[1:],now,sim,1.25):
            return 'path_missing_or_stale',None
        path=self.route[0]
        grids=(self.static[1],self.dynamic[1])
        key=(tuple(tuple(p) for p in path),grids)
        if self.cached is None or self.cached[0]!=key:
            self.cached=(key,validate(path,grids))
        clear=self.cached[1]
        if clear is None or clear<=0:
            return 'swept_path_blocked',clear
        if lease:
            from following_geometry import separation
            from swept_path import RADIUS
            if separation(path,lease[1])<=RADIUS+lease[2]:
                return 'target_exclusion',clear
        if not self.command or now-self.command[1]>.35:
            return 'command_stale',clear
        twist=self.command[0]
        x,y,z,w,a,b=twist.linear.x,twist.linear.y,twist.linear.z,twist.angular.z,twist.angular.x,twist.angular.y
        if not all(math.isfinite(v) for v in (x,y,z,w,a,b)):
            return 'nonfinite_command',clear
        if x<0 or math.hypot(x,y)>.025 or abs(w)>.12 or any((z,a,b)):
            return 'velocity_limit',clear
        if self.forward_cone and abs(y)>x*.5+1e-8:
            return 'direction_incompatible',clear
        # A brief reachable segment checks the actual command as well as the global route.
        p=self.pose[0]
        nearest=min(path,key=lambda q:math.hypot(p[0]-q[0],p[1]-q[1]))
        if math.hypot(p[0]-nearest[0],p[1]-nearest[1])>.15:
            return 'pose_off_plan',clear
        arc=[p]
        for _ in range(6):
            arc.append(compose_pose(arc[-1],[x*.10,y*.10,w*.10]))
        if lease and (y!=0 or (x==0 and w!=0)):
            return 'following_direction',clear
        if lease and separation([nearest]+arc,lease[1])<=RADIUS+lease[2]:
            return 'target_exclusion',clear
        local=validate([nearest]+arc,grids)
        if local is None or local<=0:
            return 'local_sweep_blocked',local
        return 'accepted',min(clear,local)

    def publish(self,twist,reason,clearance):
        self.vel.publish(twist)
        self.status.publish(String(data=json.dumps(dict(reason=reason,clearance_m=clearance,
                                                        stamp=rospy.get_time()))))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                sim=rospy.get_time()
                if self.last_sim is not None and sim<self.last_sim:
                    self.reset()
                    self.scan=self.pose=self.dynamic=None
                    self.following_permit=None
                self.last_sim=sim
                reason,clear=self.decision(time.monotonic(),sim)
                self.publish(self.command[0] if reason=='accepted' else Twist(),reason,clear)
            time.sleep(.05)


if __name__=='__main__':
    rospy.init_node('navigation_guard')
    Guard().run()
