#!/usr/bin/env python3
"""Separate-master planar test fixture for navigation logic."""
import math
import os
from pathlib import Path
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, SetBoolResponse
from tf2_msgs.msg import TFMessage

from evaluate_mapping import cast, turn
from navigation_geometry import survey
from qualification_metrics import compose_pose, wrap


class Reference:
    def __init__(self, root, world):
        registration = yaml.safe_load((root/'config/localization_maps.yaml').read_text())[world]
        tx,ty,yaw = registration['world_to_map']
        self.world_from_map=compose_pose([0,0,-yaw],[-tx,-ty,0])
        self.boxes=survey(root,world)
        self.x,self.y,self.yaw=[float(v) for v in rospy.get_param('~start')]
        self.latest=(0.,0.,0.,0.)
        self.localized=True
        self.hold=rospy.get_param('~hold',False)
        self.scan_enabled=True
        self.feedback=rospy.Publisher('/phase6/reference/odom',Odometry,queue_size=2)
        self.pose_pub=rospy.Publisher('/phase6/reference/pose',PoseWithCovarianceStamped,queue_size=2)
        self.scan_pub=rospy.Publisher('/phase6/obstacle_scan',LaserScan,queue_size=2)
        self.tf=rospy.Publisher('/tf',TFMessage,queue_size=5)
        self.tf_static=rospy.Publisher('/tf_static',TFMessage,queue_size=1,latch=True)
        self.tf_static.publish(TFMessage([
            self.edge('map','odom',0.,0.,0.),
            self.edge('base_link','phase6_reference_laser',-.023,0.,0.,.16)]))
        self.sub=rospy.Subscriber('/phase6/reference/validated_cmd_vel',Twist,self.command,queue_size=1)
        self.services=[
            rospy.Service('/phase6/enable_scan',SetBool,self.enable_scan),
            rospy.Service('/phase6/reference/localized',SetBool,self.enable_pose),
        ]

    def enable_scan(self, request):
        self.scan_enabled=request.data
        return SetBoolResponse(True,'Reference scan updated')

    def enable_pose(self, request):
        self.localized=request.data
        self.latest=(0.,0.,0.,0.)
        return SetBoolResponse(True,'Reference localization updated')

    def command(self, msg):
        if msg._connection_header.get('callerid')!='/navigation_guard':
            return
        x,y,w=msg.linear.x,msg.linear.y,msg.angular.z
        if (not all(math.isfinite(v) for v in (x,y,w)) or x<0
                or math.hypot(x,y)>.02501 or abs(w)>.12001):
            self.latest=(0.,0.,0.,0.)
            return
        self.latest=(time.monotonic(),x,y,w)

    @staticmethod
    def edge(parent,child,x,y,yaw,z=0.):
        msg=TransformStamped()
        msg.header.stamp=rospy.Time.now()
        msg.header.frame_id,msg.child_frame_id=parent,child
        msg.transform.translation.x,msg.transform.translation.y,msg.transform.translation.z=x,y,z
        msg.transform.rotation.z,msg.transform.rotation.w=math.sin(yaw/2),math.cos(yaw/2)
        return msg

    def position(self,vx,vy,w):
        odom=Odometry()
        edge=self.edge('odom','base_link',self.x,self.y,self.yaw)
        odom.header,odom.child_frame_id=edge.header,edge.child_frame_id
        odom.pose.pose.position.x,odom.pose.pose.position.y=self.x,self.y
        odom.pose.pose.orientation=edge.transform.rotation
        odom.twist.twist.linear.x,odom.twist.twist.linear.y,odom.twist.twist.angular.z=vx,vy,w
        self.feedback.publish(odom)
        if self.localized:
            self.tf.publish(TFMessage([edge]))
            pose=PoseWithCovarianceStamped()
            pose.header.stamp=edge.header.stamp
            pose.header.frame_id='map'
            pose.pose=odom.pose
            if rospy.get_param('/phase6/reference/uncertain',False):
                pose.pose.covariance[0]=.25
            self.pose_pub.publish(pose)

    def scan(self):
        p=compose_pose([self.x,self.y,self.yaw],[-.023,0.,0.])
        x,y,yaw=compose_pose(self.world_from_map,p)
        origin=np.array([x,y,.16])
        angles=np.linspace(-math.pi,math.pi,721)
        boxes=self.boxes
        block=rospy.get_param('/phase6/reference/block',[])
        if block:
            bx,by,angle=compose_pose(self.world_from_map,[block[0],block[1],0.])
            boxes=boxes+[('diagnostic/block','obstacle',np.array([bx,by,(block[4] if len(block)>4 else .50)/2,angle]),
                          np.array([block[2]/2,block[3]/2,(block[4] if len(block)>4 else .50)/2]))]
        hits,_,names=cast(origin,angles+yaw,boxes)
        ranges=np.where(names!='',np.linalg.norm(hits-origin[:2],axis=1),np.inf)
        msg=LaserScan()
        msg.header.stamp=rospy.Time.now()
        msg.header.frame_id='phase6_reference_laser'
        msg.angle_min,msg.angle_max=-math.pi,math.pi
        msg.angle_increment=2*math.pi/720
        msg.range_min,msg.range_max=.12,8.
        msg.scan_time=.10
        half=math.radians(rospy.get_param('/phase6/reference/mask_deg',0))
        if half:
            ranges[np.abs(angles)<=half]=np.nan
        if rospy.get_param('/phase6/reference/stale_scan',False):
            msg.header.stamp-=rospy.Duration(2.)
        msg.ranges=ranges.tolist()
        self.scan_pub.publish(msg)

    def run(self):
        previous=last_scan=time.monotonic()
        while not rospy.is_shutdown():
            now=time.monotonic()
            dt=min(.075,now-previous)
            previous=now
            stamp,vx,vy,w=self.latest
            if self.hold or not self.localized or not self.scan_enabled or now-stamp>.35:
                vx=vy=w=0.
            dx,dy=turn((vx*dt,vy*dt),self.yaw)
            self.x+=dx
            self.y+=dy
            self.yaw=wrap(self.yaw+w*dt)
            self.position(vx,vy,w)
            if self.scan_enabled and now-last_scan>=.095:
                self.scan()
                last_scan=now
            time.sleep(.025)


def main():
    rospy.init_node('navigation_reference')
    port=os.environ.get('TODDLER_SIM_ROS_PORT','')
    if (not port or port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port
            or rospy.get_param('/phase6/mode')!='virtual'):
        raise RuntimeError('Use the isolated reference launch')
    if rospy.has_param('/robot_description'):
        raise RuntimeError('Robot model found on the reference master')
    Reference(Path(rospy.get_param('~package_root')),rospy.get_param('/phase6/world')).run()


if __name__=='__main__':
    main()
