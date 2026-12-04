#!/usr/bin/env python
"""Check a stationary default playroom scan, wall and obstacle returns, and TF."""
from __future__ import print_function

import math
import sys
import time

import rospy
import tf2_ros
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import LaserScan


def require(condition, description):
    if not condition:
        raise RuntimeError(description)


def finite(value):
    return not math.isnan(value) and not math.isinf(value)


def heading(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def check_ray(scan, target_angle, expected_distance, label):
    indices = [i for i in range(len(scan.ranges))
               if abs(math.atan2(math.sin(scan.angle_min + i * scan.angle_increment - target_angle),
                                 math.cos(scan.angle_min + i * scan.angle_increment - target_angle)))
               <= 0.025]
    values = sorted(scan.ranges[i] for i in indices if finite(scan.ranges[i]))
    require(bool(values), '{} has no finite return'.format(label))
    measured = values[len(values) // 2]
    print('{} measured {:.3f} m, expected approximately {:.3f} m'.format(
        label, measured, expected_distance))
    require(abs(measured - expected_distance) <= 0.12, label + ' return outside tolerance')


def main():
    rospy.init_node('check_playroom_scan', anonymous=True)
    require(rospy.get_param('/use_sim_time', False), 'Simulation time is disabled')
    tf_buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf_buffer)
    states = rospy.wait_for_message('/gazebo/model_states', ModelStates, timeout=10)
    require(all(name in states.name for name in ('jethexa', 'walls', 'foam_block')),
            'Expected playroom models are missing')
    pose = states.pose[states.name.index('jethexa')]
    yaw = heading(pose.orientation)
    require(math.hypot(pose.position.x, pose.position.y) < 0.10 and abs(yaw) < 0.12,
            'Run this check from a fresh stationary centre spawn')

    scan = rospy.wait_for_message('/scan', LaserScan, timeout=10)
    following = rospy.wait_for_message('/scan', LaserScan, timeout=10)
    require(scan.header.frame_id == 'lidar_visual_link', 'Unexpected scan frame')
    require(rospy.Time() < scan.header.stamp < following.header.stamp <= rospy.Time.now(),
            'Expected increasing simulation timestamps')
    require(0 < scan.range_min < scan.range_max and scan.angle_increment > 0
            and len(scan.ranges) > 1, 'Invalid scan geometry')
    require(abs(scan.angle_min + (len(scan.ranges) - 1) * scan.angle_increment
                - scan.angle_max) < 1e-4, 'Scan sample count and angles disagree')
    require(all(not math.isnan(r) and (math.isinf(r)
                or scan.range_min - 1e-5 <= r <= scan.range_max + 1e-5)
                for r in scan.ranges), 'Expected in-range distances or infinity')

    deadline = time.time() + 5
    while time.time() < deadline and not rospy.is_shutdown():
        if tf_buffer.can_transform('odom', scan.header.frame_id, following.header.stamp):
            break
        time.sleep(0.05)
    else:
        raise RuntimeError('No odom-to-LiDAR transform at the scan timestamp')
    mounting = tf_buffer.lookup_transform('base_link', scan.header.frame_id, rospy.Time())
    sensor_x = pose.position.x + mounting.transform.translation.x * math.cos(yaw)
    sensor_y = pose.position.y + mounting.transform.translation.x * math.sin(yaw)
    block_x = 1.19 - sensor_x
    block_angle = math.atan2(-sensor_y, block_x) - yaw
    check_ray(scan, block_angle, math.hypot(block_x, sensor_y), 'Foam block near face return')
    check_ray(scan, math.pi - yaw, 2.5 + sensor_x, 'West wall return')
    print('{} rays in {}, scan period {:.3f} s, connected odom -> base_link -> {}'.format(
        len(scan.ranges), scan.header.frame_id,
        (following.header.stamp - scan.header.stamp).to_sec(), scan.header.frame_id))
    return listener


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, rospy.ROSException, tf2_ros.TransformException) as error:
        print(error, file=sys.stderr)
        sys.exit(1)
