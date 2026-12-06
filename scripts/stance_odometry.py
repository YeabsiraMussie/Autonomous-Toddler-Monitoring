#!/usr/bin/env python3
"""Experimental planar odometry from measured leg positions and a rate gyro."""
import math
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
import json


def rotation(axis, angle):
    x, y, z = axis
    cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + math.sin(angle)*cross + (1-math.cos(angle))*cross.dot(cross)


def vector(node, key, default):
    return np.fromstring(node.get(key, default), sep=' ') if node is not None else np.fromstring(default, sep=' ')


class Feet:
    def __init__(self, description):
        joints = {j.find('child').get('link'): j for j in ET.fromstring(description).findall('joint')}
        self.chains = []
        for tip in sorted(name for name in joints if name.startswith('end_')):
            chain = []
            while tip != 'base_link':
                joint = joints[tip]
                origin = joint.find('origin')
                roll, pitch, yaw = vector(origin, 'rpy', '0 0 0')
                orientation = (rotation((0, 0, 1), yaw).dot(rotation((0, 1, 0), pitch))
                               .dot(rotation((1, 0, 0), roll)))
                name = None if joint.get('type') == 'fixed' else joint.get('name')
                chain.append((name, vector(origin, 'xyz', '0 0 0'), orientation,
                              vector(joint.find('axis'), 'xyz', '1 0 0')))
                tip = joint.find('parent').get('link')
            self.chains.append(list(reversed(chain)))
        if len(self.chains) != 6:
            raise ValueError('Expected six URDF foot chains')

    def points(self, angles):
        points = []
        for chain in self.chains:
            origin = np.zeros(3)
            axes = np.eye(3)
            for name, translation, orientation, axis in chain:
                origin += axes.dot(translation)
                axes = axes.dot(orientation)
                if name is not None:
                    axes = axes.dot(rotation(axis, angles[name]))
            points.append(origin)
        return np.array(points)


class Estimator:
    def __init__(self):
        self.feet = Feet(rospy.get_param('/robot_description'))
        self.lock = threading.Lock()
        self.previous = self.gyro = None
        self.x = self.y = self.yaw = 0.
        self.odom = rospy.Publisher('/odom/stance_candidate', Odometry, queue_size=1)
        self.status = rospy.Publisher('/odom/stance_quality', String, queue_size=1)
        self.subscribers = [
            rospy.Subscriber('/phase3/imu', Imu, self.rate, queue_size=4),
            rospy.Subscriber('/jethexa/joint_states', JointState, self.update, queue_size=1),
        ]

    def rate(self, message):
        value = message.angular_velocity.z
        if message.header.frame_id == 'base_link' and math.isfinite(value):
            with self.lock:
                self.gyro = message.header.stamp.to_sec(), value

    def update(self, message):
        start = time.thread_time() if hasattr(time, 'thread_time') else time.process_time()
        stamp = message.header.stamp.to_sec()
        angles = dict(zip(message.name, message.position))
        if not all(map(math.isfinite, angles.values())):
            return
        try:
            feet = self.feet.points(angles)
        except KeyError:
            return
        with self.lock:
            previous, self.previous = self.previous, (stamp, feet)
            gyro = self.gyro
            if previous is None:
                return
            dt = stamp - previous[0]
            if dt < 0:
                self.x = self.y = self.yaw = 0.
                self.gyro = None
            if not 0 < dt <= .08 or gyro is None or abs(stamp - gyro[0]) > .05:
                self.status.publish(json.dumps(dict(stamp=stamp, valid=False, reason='timing')))
                return
            before = previous[1]
            da = gyro[1] * dt
            candidates = (before[:, 2] <= before[:, 2].min() + .012) & (
                feet[:, 2] <= feet[:, 2].min() + .012)
            offsets = (before - feet.dot(rotation((0, 0, 1), da).T))[candidates, :2]
            support = len(offsets)
            if support >= 3:
                consensus = np.median(offsets, axis=0)
                offsets = offsets[np.linalg.norm(offsets-consensus, axis=1) <= .12*dt+.0004]
            valid = support >= 3 and len(offsets) >= 3
            delta = np.median(offsets, axis=0) if valid else np.zeros(2)
            world = rotation((0, 0, 1), self.yaw).dot([delta[0], delta[1], 0.])
            self.x += world[0]
            self.y += world[1]
            self.yaw += da
            output = Odometry()
            output.header.stamp = message.header.stamp
            output.header.frame_id = 'odom_stance_candidate'
            output.child_frame_id = 'base_link'
            output.pose.pose.position.x, output.pose.pose.position.y = self.x, self.y
            output.pose.pose.orientation.z = math.sin(self.yaw/2)
            output.pose.pose.orientation.w = math.cos(self.yaw/2)
            output.twist.twist.linear.x, output.twist.twist.linear.y = delta/dt
            output.twist.twist.angular.z = gyro[1]
            for i in range(6):
                output.pose.covariance[i*7] = 1e3
                output.twist.covariance[i*7] = 1e3
            self.odom.publish(output)
            clock = time.thread_time if hasattr(time, 'thread_time') else time.process_time
            self.status.publish(json.dumps(dict(stamp=stamp, valid=bool(valid),
                                                support=int(len(offsets)),
                                                cpu_s=clock()-start)))


if __name__ == '__main__':
    rospy.init_node('stance_odometry')
    if not rospy.get_param('/use_sim_time', False):
        raise SystemExit('Experimental launch requires simulation time')
    estimator = Estimator()
    rospy.spin()
