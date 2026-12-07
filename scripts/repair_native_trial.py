#!/usr/bin/env python3
"""Bounded native-gait diagnostic for a dedicated loopback Gazebo master."""
import argparse
import gzip
import json
import math
import os
from pathlib import Path
import time

import rosgraph
import rospy
from geometry_msgs.msg import Twist
from jethexa_controller import config
from jethexa_controller_interfaces.msg import Traveling

from qualify_motion import BODY_LIMITS, LEG_LIMIT, Capture, VECTORS, displacement, odometry, stop_check
from measure_motion import twist, wait_for


def native_node(name):
    return name == '/jethexa_controller' or name.startswith('/jethexa_control_')


class NativeCapture(Capture):
    def target(self, msg, name):
        caller = msg._connection_header.get('callerid', '')
        if native_node(caller):
            self.record('target', dict(name=name, position=msg.data))


def run(args, capture, report):
    wait_for(lambda: len(capture.joints) >= 20 and len(capture.body) >= 20,
             36, 'Gazebo feedback')
    graph = rosgraph.Master(rospy.get_name()).getSystemState()
    subscriber_nodes = dict(graph[1]).get('/cmd_vel', [])
    if (len(subscriber_nodes) != 1 or
            not native_node(subscriber_nodes[0]) or
            any(name.startswith('/motion/') for name, _ in graph[2])):
        raise RuntimeError('Native experiment requires a separate supervised-free diagnostic master')
    native = subscriber_nodes[0]
    namespace = '/' + native.split('/')[1]
    # ROS private topic expansion follows the anonymous vendor node name.
    travel = rospy.Publisher(namespace + '/traveling', Traveling, queue_size=1)
    velocity = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    wait_for(lambda: travel.get_num_connections() == velocity.get_num_connections() == 1,
             4, 'native subscribers')
    cancel = Traveling(gait=0, time=.5)
    try:
        travel.publish(Traveling(gait=-2, time=.5))
        stance_requested = rospy.get_time()

        def stable():
            sim = rospy.get_time()
            recent = [row for row in capture.joints if row['sim'] >= sim - .4]
            bodies = [row['values'] for row in capture.body if row['sim'] >= sim - .4]
            return (sim - stance_requested >= 1.0 and len(recent) >= 10 and len(bodies) >= 10
                    and all(len(row['values']['velocity']) == 18 and
                            max(map(abs, row['values']['velocity'])) < LEG_LIMIT for row in recent)
                    and all(row[6] < BODY_LIMITS[0] and row[7] < BODY_LIMITS[1]
                            and max(abs(row[4]), abs(row[5])) < .10 for row in bodies))

        wait_for(stable, 16, 'initial native stance')
        if args.adapted:
            travel.publish(Traveling(gait=11, height=40, time=.8))
            time.sleep(.2)
        initial = capture.body[-1]
        start = capture.record('motion_request', dict(vector=VECTORS[args.mode]))
        vector = twist(*VECTORS[args.mode])
        wall_deadline = time.monotonic() + 3
        while rospy.get_time() - start['sim'] < args.duration:
            if rospy.is_shutdown() or time.monotonic() >= wall_deadline:
                raise RuntimeError('Native command reached independent wall termination limit')
            velocity.publish(vector)
            time.sleep(.04)
        request = capture.record('stop_request', dict(interface='Traveling.gait=0'))
        travel.publish(cancel)
        at_cancel = capture.body[-1]
        wait_for(lambda: rospy.get_time() >= request['sim'] + 5, 10, 'native stop observation')
        end = capture.record('trial_end', {})
        report.update(stop_check(capture, request, end, initial))
        report['body_displacement_while_commanded'] = displacement(initial['values'], at_cancel['values'])
        report['actual_planar_mean_m_s'] = math.hypot(*report['body_displacement_while_commanded'][:2]) / (request['sim'] - start['sim'])
        if capture.odom:
            report['odometry'] = odometry(capture, initial, capture.body[-1])
        report['completed'] = True
    finally:
        travel.publish(cancel)
        time.sleep(.08)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=VECTORS)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--adapted', action='store_true')
    parser.add_argument('--duration', type=float, default=.7)
    args = parser.parse_args()
    if not .1 <= args.duration <= 2:
        parser.error('Use a bounded command duration between .1 and 2 simulation seconds')
    port = os.environ.get('TODDLER_SIM_ROS_PORT')
    if (config.SIMULATE is not True or port in (None, '11311')
            or os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:' + port
            or os.environ.get('ROS_IP') != '127.0.0.1'):
        parser.error('Requires the vendor simulation build and a dedicated loopback ROS master')
    def configured():
        try:
            return rospy.get_param('/use_sim_time', False) is True
        except (OSError, rospy.ROSException):
            return False
    wait_for(configured, 15, 'simulation clock configuration')
    rospy.init_node('phase3r_native_measurement')
    report = dict(mode=args.mode, adapted=args.adapted, duration=args.duration, completed=False)
    with open(str(args.prefix) + '.json', 'x') as output, gzip.open(str(args.prefix) + '.jsonl.gz', 'xt') as raw:
        capture = NativeCapture(raw, instrument=True)
        try:
            run(args, capture, report)
        except Exception as exc:
            report['error'] = repr(exc)
            raise
        finally:
            capture.close()
            json.dump(report, output, indent=2, sort_keys=True)
            output.write('\n')


if __name__ == '__main__':
    main()
