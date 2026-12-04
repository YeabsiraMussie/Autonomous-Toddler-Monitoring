#!/usr/bin/env python3
"""Run one bounded Gazebo-only gait trial, record data, then pause physics."""
import argparse
import csv
import json
import math
import os
import subprocess
import time
from collections import namedtuple

import rospy
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64

PUBLIC = '/cmd_vel'
PRIVATE = '/jethexa_controller/cmd_vel'
MODEL_TOPIC = '/gazebo/model_states'
JOINT_TOPIC = '/jethexa/coxa_joint_LF_position_controller/command'
Sample = namedtuple('Sample', 'wall sim x y z yaw linear_speed angular_speed')
Estimate = namedtuple('Estimate', 'x y yaw vx vy wz')


def heading(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def delta(first, last):
    dx, dy = last.x - first.x, last.y - first.y
    c, s = math.cos(first.yaw), math.sin(first.yaw)
    return (c * dx + s * dy, -s * dx + c * dy, wrap(last.yaw - first.yaw))


class Recorder:
    def __init__(self):
        self.samples = []
        self.estimate = None
        self.commands = []
        self.joint_targets = []
        self.subscribers = [
            rospy.Subscriber('/odom/raw', Odometry, self.on_odom, queue_size=1),
            rospy.Subscriber(MODEL_TOPIC, ModelStates, self.on_model, queue_size=1),
            rospy.Subscriber(JOINT_TOPIC, Float64, self.on_joint_target, queue_size=10),
        ]
        for topic in (PUBLIC, PRIVATE):
            self.subscribers.append(rospy.Subscriber(
                topic, Twist, self.on_command, topic, queue_size=10,
            ))

    def on_command(self, message, topic):
        self.commands.append((rospy.get_time(), topic, message.linear.x,
                              message.linear.y, message.angular.z))

    def on_odom(self, message):
        pose, twist = message.pose.pose, message.twist.twist
        self.estimate = Estimate(pose.position.x, pose.position.y, heading(pose.orientation),
                                 twist.linear.x, twist.linear.y, twist.angular.z)

    def on_joint_target(self, message):
        if message._connection_header.get('callerid') == '/jethexa_controller':
            self.joint_targets.append((rospy.get_time(), message.data))

    def on_model(self, message):
        if message._connection_header.get('callerid') != '/gazebo':
            return
        if 'jethexa' not in message.name or self.estimate is None:
            return
        index = message.name.index('jethexa')
        pose, velocity = message.pose[index], message.twist[index]
        position = pose.position
        actual = Sample(time.monotonic(), rospy.get_time(), position.x, position.y,
                        position.z, heading(pose.orientation),
                        math.hypot(velocity.linear.x, velocity.linear.y),
                        abs(velocity.angular.z))
        self.samples.append((actual, self.estimate))


def wait_for(condition, seconds, description):
    deadline = time.monotonic() + seconds
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.02)
    raise RuntimeError('Timed out waiting for ' + description)


def stop_simulation():
    subprocess.run(['rosservice', 'call', '/gazebo/pause_physics'],
                   check=True, timeout=5)


def twist(x, y, yaw):
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = x, y, yaw
    return message


def send_for(publisher, message, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and not rospy.is_shutdown():
        publisher.publish(message)
        time.sleep(0.05)


def run_trial(mode, recorder, publishers):
    public, private = publishers
    vectors = {
        'forward': (0.04, 0, 0),
        'backward': (-0.04, 0, 0),
        'lateral': (0, 0.04, 0),
        'rotate': (0, 0, 0.18),
        'disconnect': (0.04, 0, 0),
        'conflict': (0.04, 0, 0),
    }
    wait_for(lambda: len(recorder.samples) > 10 and rospy.get_time() >= 5
             and all(pub.get_num_connections() >= 2 for pub in publishers),
             15, 'simulation, estimator and both gait subscribers')
    time.sleep(0.6)
    before = recorder.samples[-1]
    if math.hypot(before[0].x, before[0].y) > 0.45 or before[0].z < -0.12:
        raise RuntimeError('Start each trial on a fresh launch near the room centre')
    start_index = len(recorder.commands)
    if mode == 'disconnect':
        payload = '{linear: {x: 0.04, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}'
        process = subprocess.Popen(['rostopic', 'pub', '-r', '20', PUBLIC,
                                    'geometry_msgs/Twist', payload],
                                   stdout=subprocess.DEVNULL)
        try:
            wait_for(lambda: len(recorder.commands) > start_index, 5, 'child velocity publisher')
            time.sleep(0.7)
        finally:
            process.terminate()
            process.wait(timeout=3)
        end_command = rospy.get_time()
        time.sleep(3)
    elif mode == 'conflict':
        send_for(public, twist(*vectors[mode]), 0.5)
        send_for(private, twist(-0.04, 0, 0), 2.3)
        end_command = rospy.get_time()
    else:
        send_for(public, twist(*vectors[mode]), 0.7)
        end_command = rospy.get_time()

    recovery = rospy.get_time()
    send_for(public, Twist(), 3.2)
    if len(recorder.commands) <= start_index:
        raise RuntimeError('No commands were received by the diagnostic subscriber')
    targets = [angle for stamp, angle in recorder.joint_targets
               if stamp >= recorder.commands[start_index][0]]
    if not targets or max(targets) - min(targets) < 1e-4:
        raise RuntimeError('No changing gait targets observed on ' + JOINT_TOPIC)
    return before, recorder.commands[start_index][0], end_command, recovery


def summarize(samples, before, first_command, end_command, recovery):
    start, estimate_start = before
    last, estimate_last = samples[-1]
    motion = [row for row, _ in samples if row.sim >= first_command]
    idle = [row for row, _ in samples if row.sim < first_command]
    applied = next((row.sim - first_command for row, est in samples
                    if row.sim >= first_command and (est.vx or est.vy or est.wz)), None)
    onset = next((row.sim - first_command for row in motion
                  if math.hypot(*delta(start, row)[:2]) >= 0.005
                  or abs(delta(start, row)[2]) >= 0.02), None)
    stopped_samples = [row for row in motion if row.sim >= recovery]
    def slow(row):
        return row.linear_speed < 0.02 and row.angular_speed < 0.10

    suffix_start = len(stopped_samples)
    while suffix_start and slow(stopped_samples[suffix_start - 1]):
        suffix_start -= 1
    stop = None
    if suffix_start < len(stopped_samples):
        candidate = stopped_samples[suffix_start]
        if last.sim - candidate.sim >= 0.5:
            stop = candidate
    at_end, _ = min(samples, key=lambda pair: abs(pair[0].sim - end_command))
    at_recovery, _ = min(samples, key=lambda pair: abs(pair[0].sim - recovery))
    stop_path = None
    if stop:
        path = [at_recovery] + [row for row in stopped_samples if recovery <= row.sim <= stop.sim]
        stop_path = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(path, path[1:]))
    actual = delta(start, last)
    estimate = delta(estimate_start, estimate_last)
    return {
        'onset_sim_s': onset,
        'first_nonzero_estimate_sim_s': applied,
        'idle_span_sim_s': idle[-1].sim - idle[0].sim if idle else None,
        'idle_peak_displacement_m': max((math.hypot(*delta(idle[0], row)[:2])
                                         for row in idle), default=None),
        'idle_peak_yaw_rad': max((abs(delta(idle[0], row)[2]) for row in idle), default=None),
        'last_sample_sim_s': last.sim,
        'stop_after_zero_sim_s': stop.sim - recovery if stop else None,
        'stop_net_distance_after_zero_m': math.hypot(*delta(at_recovery, stop)[:2]) if stop else None,
        'stop_path_distance_after_zero_m': stop_path,
        'net_x_y_yaw_during_publisher_gap': delta(at_end, at_recovery),
        'gazebo_net_x_y_yaw': actual,
        'estimated_net_x_y_yaw': estimate,
        'estimate_minus_gazebo_x_y_yaw': (
            estimate[0] - actual[0], estimate[1] - actual[1], wrap(estimate[2] - actual[2])),
        'first_command_sim_s': first_command,
        'command_end_sim_s': end_command,
        'zero_recovery_sim_s': recovery,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('forward', 'backward', 'lateral', 'rotate',
                                         'disconnect', 'conflict'))
    parser.add_argument('csv_path', help='New output file for model state and raw odometry')
    args = parser.parse_args()
    port = os.environ.get('TODDLER_SIM_ROS_PORT') or '11425'
    if (not port.isdigit() or not 0 < int(port) <= 65535 or int(port) == 11311
            or os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:' + port
            or os.environ.get('ROS_IP') != '127.0.0.1'
            or os.environ.get('ROS_HOSTNAME')):
        parser.error('Source the project simulation session first')
    rospy.init_node('toddler_motion_diagnostic', anonymous=True)
    master = rospy.get_master()
    if not rospy.get_param('/use_sim_time', False):
        raise RuntimeError('Simulation time is required')
    _, _, (sources, sinks, services) = master.getSystemState()
    sources, sinks, services = dict(sources), dict(sinks), dict(services)
    if sources.get(MODEL_TOPIC) != ['/gazebo'] or services.get('/gazebo/pause_physics') != ['/gazebo']:
        raise RuntimeError('Expected isolated Gazebo model feedback and physics service')
    for topic in (PUBLIC, PRIVATE):
        if sources.get(topic) or sinks.get(topic) != ['/jethexa_controller']:
            raise RuntimeError('Expected only the simulation controller on ' + topic)
    service = '/jethexa/controller_manager/list_controllers'
    rospy.wait_for_service(service, timeout=8)
    controllers = rospy.ServiceProxy(service, ListControllers)().controller
    if len(controllers) != 19 or any(controller.state != 'running' for controller in controllers):
        raise RuntimeError('Expected 19 running controllers')

    with open(args.csv_path, 'x', newline='') as output:
        recorder = Recorder()
        publishers = [rospy.Publisher(topic, Twist, queue_size=1) for topic in (PUBLIC, PRIVATE)]
        trial = None
        try:
            trial = run_trial(args.mode, recorder, publishers)
        finally:
            try:
                if trial is None:
                    send_for(publishers[0], Twist(), 0.25)
            finally:
                try:
                    stop_simulation()
                finally:
                    writer = csv.writer(output)
                    writer.writerow(Sample._fields + tuple('estimate_' + field for field in Estimate._fields))
                    writer.writerows(actual + estimated for actual, estimated in list(recorder.samples))
        result = summarize(list(recorder.samples), *trial)
        print(json.dumps({'mode': args.mode, 'measurements': result,
                          'controllers': [controller.name for controller in controllers],
                          'joint_target_topic': JOINT_TOPIC,
                          'joint_targets_sim_s_rad': recorder.joint_targets,
                          'commands_sim_topic_x_y_yaw': recorder.commands}, indent=2))


if __name__ == '__main__':
    main()
