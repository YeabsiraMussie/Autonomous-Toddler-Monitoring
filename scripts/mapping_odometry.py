#!/usr/bin/env python3
"""Exclusive planar TF bridge for isolated simulation mapping comparisons."""
import math
import threading

import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

from qualification_metrics import local_xy, wrap


def heading(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class MappingOdometry:
    def __init__(self, mode):
        self.mode = mode
        # Melodic's installed tf2_py extension is built for Python 2.
        # A dynamic edge is a standard generated message, with no native import.
        self.broadcaster = rospy.Publisher('/tf', TFMessage, queue_size=10)
        self.publisher = rospy.Publisher('/phase4/odometry_input', Odometry, queue_size=4)
        self.origin = self.latest = self.previous = None
        self.x = self.y = self.yaw = 0.
        self.lock = threading.Lock()
        if mode == 'truth':
            self.subscriptions = [rospy.Subscriber('/simulation/ground_truth/odom', Odometry,
                                                    self.truth, queue_size=2)]
        else:
            self.subscriptions = [
                rospy.Subscriber('/odom/raw', Odometry, self.raw, queue_size=2),
                rospy.Subscriber('/phase3/imu', Imu, self.gyro, queue_size=10),
            ]

    def raw(self, msg):
        with self.lock:
            self.latest = msg.header.stamp.to_sec(), msg.twist.twist

    def gyro(self, msg):
        t = msg.header.stamp.to_sec()
        w = msg.angular_velocity.z
        if msg.header.frame_id != 'base_link' or not math.isfinite(w) or t <= 0:
            return
        with self.lock:
            prev, self.previous = self.previous, (t, w)
            if not self.latest or not prev:
                return
            dt = t-prev[0]
            age = t-self.latest[0]
            if dt <= 0:
                if dt < 0:
                    self.latest = None
                    self.x = self.y = self.yaw = 0.
                return
            if dt > .08 or not -.03 <= age <= .08:
                return
            v = self.latest[1].linear
            if not all(map(math.isfinite, (v.x, v.y))):
                return
            increment = .5*(prev[1]+w)*dt
            dx, dy = local_xy(v.x*dt, v.y*dt, -self.yaw-increment/2)
            self.x += dx
            self.y += dy
            self.yaw = wrap(self.yaw+increment)
            self.publish(msg.header.stamp, self.x, self.y, self.yaw)

    def truth(self, msg):
        if (msg.header.frame_id != 'gazebo_world'
                or msg.child_frame_id != 'jethexa_gazebo_model' or not msg.header.stamp.to_sec()):
            return
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, heading(p.orientation)
        if not all(map(math.isfinite, (x, y, yaw))):
            return
        if self.origin is None or msg.header.stamp < self.previous:
            self.origin = x, y, yaw
        self.previous = msg.header.stamp
        ox, oy, oa = self.origin
        x, y = local_xy(x-ox, y-oy, oa)
        self.publish(msg.header.stamp, x, y, wrap(yaw-oa))

    def publish(self, stamp, x, y, angle):
        tf = TransformStamped()
        tf.header.frame_id = 'odom'
        tf.header.stamp = stamp
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = math.sin(angle/2)
        tf.transform.rotation.w = math.cos(angle/2)
        self.broadcaster.publish(TFMessage([tf]))
        odom = Odometry()
        odom.header, odom.child_frame_id = tf.header, tf.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = tf.transform.rotation
        self.publisher.publish(odom)


if __name__ == '__main__':
    rospy.init_node('mapping_odometry')
    mode = rospy.get_param('~mode')
    if not rospy.get_param('/use_sim_time', False) or mode not in ('gyro', 'truth'):
        raise SystemExit('Alternate odometry is for isolated simulation mapping only')
    bridge = MappingOdometry(mode)
    rospy.spin()
