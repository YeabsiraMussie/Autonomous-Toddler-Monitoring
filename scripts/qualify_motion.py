#!/usr/bin/env python3
"""Run one bounded trial on a fresh, isolated supervised Gazebo launch."""
import argparse
import gzip
import json
import math
import os
import select
import subprocess
import sys
import time
from pathlib import Path

import rospy
from gazebo_msgs.msg import ContactsState, LinkStates, ModelStates
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64, String
from jethexa_controller import config
from std_srvs.srv import Empty, Trigger

from measure_motion import delta, heading, twist, wait_for, wrap
from types import SimpleNamespace


VECTORS = {
    'forward': (0.04, 0, 0), 'backward': (-0.04, 0, 0),
    'lateral': (0, 0.04, 0), 'rotate': (0, 0, 0.18),
    'combined': (0.028, 0.028, 0.18),
}
MODES = tuple(VECTORS) + ('disconnect', 'conflict', 'estop', 'pause', 'clock_reset',
                         'controller_fault', 'stale_limits', 'out_back', 'recovery_check')
MANUAL = '/motion/manual/cmd_vel'
CONTROLLER = '/jethexa/controller_manager'
BODY_LIMITS = (0.02, 0.10)
LEG_LIMIT = 0.10
WINDOW = 0.5


def now():
    return rospy.get_time(), time.monotonic()


def pose(p):
    q = p.orientation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x*q.x + q.y*q.y))
    pitch = math.asin(max(-1, min(1, 2 * (q.w*q.y - q.z*q.x))))
    return [p.position.x, p.position.y, p.position.z, heading(q), roll, pitch]


class Capture:
    def __init__(self, file, instrument=False, scans=False):
        self.file = file
        self.events = []
        self.body = []
        self.odom = []
        self.joints = []
        self.statuses = []
        self.subscribers = [
            rospy.Subscriber('/gazebo/model_states', ModelStates, self.model, queue_size=20),
            rospy.Subscriber('/jethexa/joint_states', JointState, self.legs, queue_size=20),
            rospy.Subscriber('/odom/raw', Odometry, self.estimate, queue_size=20),
            rospy.Subscriber('/motion/status', String, self.status, queue_size=20),
        ]
        self.subscribers.extend(rospy.Subscriber(topic, TwistStamped, self.input, topic,
                                                 queue_size=20)
                                for topic in (MANUAL, '/motion/navigation/cmd_vel',
                                              '/motion/following/cmd_vel'))

        if scans:
            self.subscribers.append(rospy.Subscriber('/scan', LaserScan, self.scan, queue_size=10))
        if instrument:
            self.subscribers.append(rospy.Subscriber('/gazebo/link_states', LinkStates,
                                                     self.links, queue_size=10))
            self.subscribers.extend([
                rospy.Subscriber('/odom/stance_candidate', Odometry, self.candidate, queue_size=20),
                rospy.Subscriber('/odom/stance_quality', String, self.quality, queue_size=20),
                rospy.Subscriber('/phase3/imu', Imu, self.imu, queue_size=20),
            ])
            for leg in ('LF', 'LM', 'LR', 'RF', 'RM', 'RR'):
                self.subscribers.append(rospy.Subscriber('/phase3/contact/' + leg,
                    ContactsState, self.contact, leg, queue_size=10))
            for index in range(1, 19):
                name = config.SERVOS[index]['name']
                self.subscribers.append(rospy.Subscriber(
                    '/jethexa/' + name + '_position_controller/command', Float64,
                    self.target, name, queue_size=10))

    def scan(self, msg):
        if msg._connection_header.get('callerid') == '/gazebo':
            self.record('scan', dict(stamp=msg.header.stamp.to_sec(), frame=msg.header.frame_id,
                angle_min=msg.angle_min, angle_increment=msg.angle_increment,
                range_min=msg.range_min, range_max=msg.range_max,
                ranges=[r if math.isfinite(r) else None for r in msg.ranges]))

    def links(self, msg):
        if msg._connection_header.get('callerid') == '/gazebo':
            self.record('tibia_links', {
                name: pose(msg.pose[i]) for i, name in enumerate(msg.name)
                if name.startswith('jethexa::tibia_')})

    def contact(self, msg, leg):
        if msg._connection_header.get('callerid') != '/gazebo':
            return
        self.record('contacts', dict(leg=leg, stamp=msg.header.stamp.to_sec(),
            frame=msg.header.frame_id,
            collisions=[(s.collision1_name, s.collision2_name) for s in msg.states],
            positions=[(p.x, p.y, p.z) for s in msg.states for p in s.contact_positions]))

    def target(self, msg, name):
        if msg._connection_header.get('callerid') == '/jethexa_controller':
            self.record('target', dict(name=name, position=msg.data))

    def record(self, kind, values, series=None, stamp=None):
        sim, wall = stamp or now()
        row = dict(kind=kind, sim=sim, wall=wall, values=values)
        self.events.append(row)
        if series is not None:
            series.append(row)
        return row

    def model(self, msg):
        if msg._connection_header.get('callerid') == '/gazebo' and 'jethexa' in msg.name:
            i = msg.name.index('jethexa')
            v = msg.twist[i]
            self.record('body', pose(msg.pose[i]) + [math.hypot(v.linear.x, v.linear.y),
                         math.sqrt(v.angular.x**2 + v.angular.y**2 + v.angular.z**2),
                         v.linear.x, v.linear.y, v.angular.z], self.body)

    def legs(self, msg):
        if msg._connection_header.get('callerid') == '/gazebo':
            self.record('joints', dict(stamp=msg.header.stamp.to_sec(), names=list(msg.name),
                                       position=list(msg.position), velocity=list(msg.velocity)),
                        self.joints)

    def estimate(self, msg):
        v = msg.twist.twist
        self.record('odom', dict(stamp=msg.header.stamp.to_sec(), pose=pose(msg.pose.pose),
                                 twist=[v.linear.x, v.linear.y, v.angular.z]), self.odom)

    def candidate(self, msg):
        self.record('candidate', dict(stamp=msg.header.stamp.to_sec(), pose=pose(msg.pose.pose)))

    def imu(self, msg):
        self.record('imu', dict(stamp=msg.header.stamp.to_sec(), frame=msg.header.frame_id,
                                wx=msg.angular_velocity.x, wy=msg.angular_velocity.y,
                                wz=msg.angular_velocity.z))

    def quality(self, msg):
        self.record('candidate_quality', json.loads(msg.data))

    def status(self, msg):
        state = json.loads(msg.data)
        self.record('status', state, self.statuses, (state['sim'], state['wall']))

    def input(self, msg, topic):
        cmd = msg.twist
        self.record('input', dict(topic=topic, stamp=msg.header.stamp.to_sec(),
                                  caller=msg._connection_header.get('callerid'),
                                  vector=[cmd.linear.x, cmd.linear.y, cmd.angular.z]))

    def close(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
        for row in sorted(self.events, key=lambda item: item['wall']):
            self.file.write(json.dumps(row) + '\n')


def stamped(pub, vector, stamp=None):
    msg = TwistStamped()
    msg.header.stamp = rospy.Time.now() if stamp is None else rospy.Time.from_sec(stamp)
    msg.twist = twist(*vector)
    pub.publish(msg)


def stream(pub, vector, seconds, extra=lambda: None, stop_when=None):
    start = rospy.get_time()
    deadline = time.monotonic() + 8
    while not rospy.is_shutdown() and rospy.get_time() - start < seconds:
        if time.monotonic() > deadline:
            raise RuntimeError('Simulation clock did not advance during command stream')
        if stop_when is not None and stop_when():
            return True
        stamped(pub, vector)
        extra()
        time.sleep(0.04)
    return False


def gait_progress(capture, origin, vector):
    current = capture.odom[-1]['values']['pose']
    x, y, yaw = displacement(origin, current)
    if vector[2]:
        elapsed = yaw / vector[2]
    else:
        elapsed = math.hypot(x, y) / math.hypot(*vector[:2])
    return round(elapsed / .02)


def publisher_child():
    rospy.init_node('phase3_disconnect_publisher')
    pub = rospy.Publisher(MANUAL, TwistStamped, queue_size=1)
    wait_for(lambda: pub.get_num_connections() >= 2, 5, 'supervisor and recorder')
    print('ready', flush=True)
    sys.stdin.readline()
    stream(pub, VECTORS['forward'], 6)


def call(name, capture):
    result = rospy.ServiceProxy('/motion/' + name, Trigger)()
    capture.record('service', dict(name=name, success=result.success, message=result.message))
    return result.success


def stop_check(capture, request, end, initial):
    body = [r for r in capture.body if request['wall'] <= r['wall'] <= end['wall']]
    legs = [r for r in capture.joints if request['wall'] <= r['wall'] <= end['wall']]
    if not body or not legs:
        raise RuntimeError('Missing body or joint measurements after stop request')
    anchor = next((r for r in reversed(capture.body) if r['wall'] <= request['wall']), body[0])
    rows = [anchor] + body
    paths = [0.0]
    for a, b in zip(rows, rows[1:]):
        paths.append(paths[-1] + math.hypot(b['values'][0] - a['values'][0],
                                           b['values'][1] - a['values'][1]))
    last_bad = max([request['wall']] + [
        r['wall'] for r in body if (r['values'][6] >= BODY_LIMITS[0]
                                    or r['values'][7] >= BODY_LIMITS[1])
    ] + [
        r['wall'] for r in legs if len(r['values']['velocity']) != 18
        or max(map(abs, r['values']['velocity'])) >= LEG_LIMIT
    ])
    candidate_index = next((i for i, row in enumerate(rows) if row['wall'] > last_bad), None)
    final = body[-1]['values']
    stable = (max(abs(final[4]), abs(final[5])) < 0.10
              and abs(final[2] - initial['values'][2]) < 0.03)
    stop = None if candidate_index is None else rows[candidate_index]
    joint_tail = [] if stop is None else [r for r in legs if r['wall'] >= stop['wall']]
    confirmed = (stop is not None and body[-1]['sim'] - stop['sim'] >= WINDOW
                 and joint_tail and joint_tail[-1]['sim'] - stop['sim'] >= WINDOW
                 and stable)
    stop_event = next((r for r in capture.statuses if r['wall'] >= request['wall']
                       and r['values']['phase'] == 'draining'), None)
    residual_angles = [wrap(r['values'][3] - anchor['values'][3]) for r in body]
    leg_start = legs[0]['values']
    return dict(
        confirmed=bool(confirmed), stable=stable,
        stop_request_latency_wall_s=stop_event['wall']-request['wall'] if stop_event else None,
        stop_request_latency_sim_s=stop_event['sim']-request['sim'] if stop_event else None,
        stop_sim_s=stop['sim']-request['sim'] if confirmed else None,
        stop_wall_s=stop['wall']-request['wall'] if confirmed else None,
        stop_path_m=paths[candidate_index] if confirmed else None,
        observed_path_m=paths[-1], residual_yaw_rad=max(map(abs, residual_angles)),
        residual_leg_excursion_rad=max(abs(v-w) for r in legs
                                       if r['values']['names'] == leg_start['names']
                                       for v, w in zip(r['values']['position'],
                                                       leg_start['position'])),
        final_z_roll_pitch=[final[i] for i in (2, 4, 5)],
    )


def displacement(start, end):
    def unpack(values):
        return SimpleNamespace(x=values[0], y=values[1], yaw=values[3])
    return delta(unpack(start), unpack(end))


def odometry(capture, start, end):
    body = [r for r in capture.body if start['wall'] <= r['wall'] <= end['wall']]
    odom = [r for r in capture.odom if start['wall'] <= r['wall'] <= end['wall']]
    if len(body) < 2 or len(odom) < 2:
        raise RuntimeError('Missing paired displacement samples')
    actual = displacement(body[0]['values'], body[-1]['values'])
    estimate = displacement(odom[0]['values']['pose'], odom[-1]['values']['pose'])
    error = [estimate[0]-actual[0], estimate[1]-actual[1], wrap(estimate[2]-actual[2])]
    linear_error = math.hypot(*error[:2])
    linear_actual = math.hypot(*actual[:2])
    # Pair by receipt sim time since ModelStates has no header.
    drift = []
    index = 0
    for sample in body:
        while index+1 < len(odom) and odom[index+1]['sim'] <= sample['sim']:
            index += 1
        a = displacement(body[0]['values'], sample['values'])
        e = displacement(odom[0]['values']['pose'], odom[index]['values']['pose'])
        drift.append([math.hypot(a[0]-e[0], a[1]-e[1]), abs(wrap(e[2]-a[2]))])
    return dict(gazebo=actual, raw=estimate, error=error, linear_error_m=linear_error,
                angular_error_rad=abs(error[2]),
                relative_linear=linear_error/linear_actual if linear_actual >= 0.005 else None,
                relative_angular=abs(error[2]/actual[2]) if abs(actual[2]) >= 0.02 else None,
                peak_linear_drift_m=max(d[0] for d in drift),
                peak_angular_drift_rad=max(d[1] for d in drift))


def trial(args, capture, result):
    pub = rospy.Publisher(MANUAL, TwistStamped, queue_size=1, tcp_nodelay=True)
    nav = rospy.Publisher('/motion/navigation/cmd_vel', TwistStamped, queue_size=1)
    following = rospy.Publisher('/motion/following/cmd_vel', TwistStamped, queue_size=1)
    legacy = [rospy.Publisher(topic, Twist, queue_size=1)
              for topic in ('/cmd_vel', '/jethexa_controller/cmd_vel')]
    wait_for(lambda: len(capture.body) > 10 and len(capture.joints) > 10
             and capture.statuses and capture.statuses[-1]['values']['phase'] == 'idle'
             and pub.get_num_connections() >= 2, 18, 'standing and feedback')
    wait_for(lambda: rospy.get_time() - capture.statuses[-1]['sim'] >= 0.5, 5, 'settled spawn')
    initial = capture.body[-1]
    result['initial_heading_rad'] = initial['values'][3]
    result['guest_load_start'] = os.getloadavg()[0]
    if math.hypot(initial['values'][0] - args.spawn_xy[0],
                  initial['values'][1] - args.spawn_xy[1]) > 0.45:
        raise RuntimeError('Expected a fresh spawn near the origin')
    mode = args.mode
    competing = (-0.04, 0, -0.18)

    def conflicting_input():
        stamped(nav, competing)
        stamped(following, competing)
        for publisher in legacy:
            publisher.publish(twist(*competing))

    if mode == 'conflict':
        result['legacy_connections'] = [p.get_num_connections() for p in legacy]
        result['navigation_rejected'] = not call('authorize_navigation', capture)
        result['following_rejected'] = not call('authorize_following', capture)
    if mode == 'recovery_check':
        if capture.statuses[-1]['values']['latch'] != 'recovery_restart':
            raise RuntimeError('Restart did not begin with the recovery latch')
        result['authorization_blocked_before_reset'] = not call('authorize_manual', capture)
        probe = capture.record('latched_restart_command', mode)
        stream(pub, (.01, 0, 0), .25)
        result['latched_restart_command_blocked'] = not any(
            any(r['values']['twist']) for r in capture.odom if r['wall'] >= probe['wall'])
        if not (result['authorization_blocked_before_reset'] and
                result['latched_restart_command_blocked']):
            raise RuntimeError('Recovery latch did not block motion')
        result['explicit_reset_accepted'] = call('reset', capture)
        if not result['explicit_reset_accepted']:
            raise RuntimeError('Fresh healthy standing check did not permit reset')
        probe = capture.record('disarmed_restart_command', mode)
        stream(pub, (.01, 0, 0), .25)
        result['reset_left_disarmed'] = not any(
            any(r['values']['twist']) for r in capture.odom if r['wall'] >= probe['wall'])
        if not result['reset_left_disarmed']:
            raise RuntimeError('Reset granted unexpected movement')
    start = capture.record('trial_start', args.duration)
    if mode == 'disconnect':
        child = subprocess.Popen([sys.executable, __file__, '--publisher-child'],
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            readable, _, _ = select.select([child.stdout], [], [], 8)
            if not readable or child.stdout.readline().strip() != b'ready':
                raise RuntimeError('Disconnect publisher failed to initialize')
            if not call('authorize_manual', capture):
                raise RuntimeError('Manual authorization failed')
            child.stdin.write(b'go\n')
            child.stdin.flush()
            wait_for(lambda: any(any(r['values']['twist']) for r in capture.odom
                                 if r['wall'] >= start['wall']), 5, 'child motion')
            began = rospy.get_time()
            wait_for(lambda: rospy.get_time() - began >= args.duration, 6, 'child stream')
            request = capture.record('stop_request', mode)
        finally:
            child.terminate()
            child.wait(timeout=3)
    else:
        if not call('authorize_manual', capture):
            raise RuntimeError('Manual authorization failed')
        if mode == 'conflict':
            result['duplicate_authorization_rejected'] = not call('authorize_manual', capture)
        vector = (0.08, 0.08, 0.36) if mode == 'stale_limits' else VECTORS.get(
            mode, VECTORS['forward'])
        if mode != 'stale_limits':
            scales = args.linear_speed / .04, args.angular_speed / .18
            vector = (vector[0]*scales[0], vector[1]*scales[0], vector[2]*scales[1])
        result['requested_twist'] = vector
        goal = args.target_gait_ticks
        origin = capture.odom[-1]['values']['pose'] if goal else None
        reached = stream(pub, vector, args.duration,
                         conflicting_input if mode == 'conflict' else lambda: None,
                         (lambda: gait_progress(capture, origin, vector) >= goal) if goal else None)
        if goal:
            result['target_gait_ticks'] = goal
            result['target_gait_ticks_reached'] = reached
            result['ticks_at_cancel_proxy'] = gait_progress(capture, origin, vector)
        request = capture.record('stop_request', mode)
        if mode == 'estop':
            result['estop_accepted'] = call('estop', capture)
            result['authorization_latched'] = not call('authorize_manual', capture)
        elif mode == 'stale_limits':
            replay_stamp = request['sim'] - 0.6
            deadline = time.monotonic() + 0.7
            while time.monotonic() < deadline:
                stamped(pub, vector, replay_stamp)
                stamped(pub, vector, rospy.get_time() + 1.0)
                time.sleep(0.04)
        elif mode == 'pause':
            rospy.ServiceProxy('/gazebo/pause_physics', Empty)()
            time.sleep(1.0)
            rospy.ServiceProxy('/gazebo/unpause_physics', Empty)()
            # Replay a pre-pause command.
            stamped(pub, VECTORS['forward'], request['sim']-0.55)
        elif mode == 'clock_reset':
            rospy.ServiceProxy('/gazebo/reset_simulation', Empty)()
            wait_for(lambda: rospy.get_time() < request['sim'] - 1, 5, 'new clock epoch')
        elif mode == 'controller_fault':
            from controller_manager_msgs.srv import SwitchController, SwitchControllerRequest
            fault = SwitchControllerRequest(stop_controllers=['coxa_joint_LF_position_controller'],
                                            strictness=SwitchControllerRequest.STRICT,
                                            timeout=1.0)
            result['controller_stopped'] = rospy.ServiceProxy(
                CONTROLLER + '/switch_controller', SwitchController
            )(fault).ok
        else:
            result['cancel_accepted'] = call('cancel', capture)

    if mode == 'out_back':
        wait_for(lambda: capture.statuses[-1]['wall'] >= request['wall']
                 and capture.statuses[-1]['values']['phase'] == 'idle'
                 and capture.statuses[-1]['values']['reason'] == 'cancel'
                 and not capture.statuses[-1]['values']['source']
                 and not capture.statuses[-1]['values']['latch'], 15, 'standing at turnaround')
        capture.record('turnaround', mode)
        if not call('authorize_manual', capture):
            raise RuntimeError('Return leg authorization failed')
        stream(pub, (-args.linear_speed, 0, 0), args.duration)
        request = capture.record('stop_request', mode)
        call('cancel', capture)

    elapsed_from = rospy.get_time()
    wait_for(lambda: rospy.get_time() - elapsed_from >= 3.7, 25, 'stop observation')
    end = capture.record('observation_end', mode)
    if mode == 'clock_reset':
        # A world reset discontinuity makes a cross-epoch path or time meaningless.
        transition = next((r for r in capture.statuses
                           if r['wall'] >= request['wall'] and r['values']['latch'] == 'clock_reset'),
                          None)
        result['clock_reset_latched'] = transition is not None
        result['authorization_latched'] = not call('authorize_manual', capture)
        result['fresh_joint_samples_after_reset'] = sum(
            0 <= r['sim'] < request['sim'] and abs(r['sim'] - r['values']['stamp']) <= 0.1
            for r in capture.joints if r['wall'] >= request['wall'])
        result['motion_applied'] = any(any(r['values']['twist']) for r in capture.odom
                                       if start['wall'] <= r['wall'] < request['wall'])
        result['stop_request_latency_wall_s'] = transition['wall']-request['wall'] if transition else None
        result['confirmed'] = False
        result['reset_rejected'] = not call('reset', capture)
        return
    result['command_rtf'] = (request['sim'] - start['sim']) / (request['wall'] - start['wall'])
    result['guest_load_end'] = os.getloadavg()[0]
    result.update(stop_check(capture, request, end, initial))
    result['odometry'] = odometry(capture, start, end)
    seen = [r['values']['twist'] for r in capture.odom if start['wall'] <= r['wall'] <= end['wall']]
    result['motion_applied'] = any(any(v) for v in seen)
    result['opposing_command_applied'] = any(v[0] < 0 or v[2] < 0 for v in seen)
    result['observed_stop_reasons'] = [r['values']['reason'] for r in capture.statuses
                                       if request['wall'] <= r['wall'] <= end['wall']]
    if mode == 'controller_fault':
        result['authorization_latched'] = not call('authorize_manual', capture)
        restart = SwitchControllerRequest(start_controllers=['coxa_joint_LF_position_controller'],
                                          strictness=SwitchControllerRequest.STRICT, timeout=1.0)
        result['controller_restored'] = rospy.ServiceProxy(
            CONTROLLER + '/switch_controller', SwitchController)(restart).ok
        # A restart never grants a lease. Observe whether the same hold can be verified.
        try:
            wait_for(lambda: capture.statuses[-1]['values']['phase']=='idle', 8,
                     'standing after controlled controller restart')
        except RuntimeError:
            result['recovery_standing'] = False
        else:
            result['recovery_standing'] = True
        result['authorization_still_latched'] = not call('authorize_manual', capture)
        result['recovery_reset_accepted'] = call('reset', capture)
    if mode == 'stale_limits':
        result['limits_applied'] = (result['motion_applied']
                                    and all(math.hypot(*v[:2]) <= 0.0400001
                                            and abs(v[2]) <= 0.1800001 for v in seen))
        result['stale_replay_expired'] = 'timeout' in result['observed_stop_reasons']
    if mode == 'estop':
        blocked = capture.record('blocked_probe_start', mode)
        stream(pub, VECTORS['forward'], 0.6)
        result['latched_command_rejected'] = not any(
            any(r['values']['twist']) for r in capture.odom if r['wall'] >= blocked['wall'])
        result['reset_accepted'] = call('reset', capture)
        blocked = capture.record('unarmed_probe_start', mode)
        stream(pub, VECTORS['forward'], 0.3)
        result['unarmed_command_rejected'] = not any(
            any(r['values']['twist']) for r in capture.odom if r['wall'] >= blocked['wall'])
        rearm = capture.record('rearm_probe_start', mode)
        result['reauthorized'] = call('authorize_manual', capture)
        stream(pub, VECTORS['forward'], 0.4)
        result['reauthorized_motion'] = any(
            any(r['values']['twist']) for r in capture.odom if r['wall'] >= rearm['wall'])
        call('cancel', capture)
        wait_for(lambda: capture.statuses[-1]['values']['phase'] == 'idle', 8, 'second stop')


def main():
    if sys.argv[1:] == ['--publisher-child']:
        publisher_child()
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=MODES)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--spawn-xy', nargs=2, type=float, default=(0., 0.))
    parser.add_argument('--instrument', action='store_true')
    parser.add_argument('--scans', action='store_true')
    parser.add_argument('--target-gait-ticks', type=int, default=0)
    parser.add_argument('--linear-speed', type=float, default=.04)
    parser.add_argument('--angular-speed', type=float, default=.18)
    parser.add_argument('--duration', type=float, default=0.7)
    args = parser.parse_args()
    if not 0.1 <= args.duration <= 2.0:
        parser.error('Trial duration must be between 0.1 and 2.0 simulation seconds')
    if not 0 < args.linear_speed <= .04 or not 0 < args.angular_speed <= .18:
        parser.error('Speeds must be positive and within the existing caps')
    if not 0 <= args.target_gait_ticks <= 70 or (args.target_gait_ticks and args.mode not in VECTORS):
        parser.error('Tick targets (up to 70) are supported only for directional motion trials')
    port = os.environ.get('TODDLER_SIM_ROS_PORT', '11425')
    if (port == '11311' or os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:' + port
            or os.environ.get('ROS_IP') != '127.0.0.1'):
        parser.error('Source the isolated simulation session')
    def sim_configured():
        try:
            return rospy.get_param('/use_sim_time', False) is True
        except (OSError, rospy.ROSException):
            return False

    # rospy chooses its clock at init_node. Gazebo launch may still be setting parameters.
    wait_for(sim_configured, 15, 'simulation time parameter')
    rospy.init_node('phase3_qualification')
    rospy.wait_for_service('/motion/cancel', timeout=18)
    wait_for(lambda: not rospy.rostime.is_wallclock() and rospy.get_time() > 0,
             10, 'first Gazebo clock sample')
    out = str(args.prefix)
    result = dict(mode=args.mode, duration=args.duration, completed=False)
    with open(out + '.json', 'x') as report, gzip.open(out + '.jsonl.gz', 'xt') as raw:
        capture = Capture(raw, args.instrument, args.scans)
        try:
            trial(args, capture, result)
            result['completed'] = True
        except Exception as error:
            result['error'] = repr(error)
            raise
        finally:
            try:
                call('cancel', capture)
            except rospy.ServiceException as error:
                result['cleanup_error'] = repr(error)
            finally:
                capture.close()
                json.dump(result, report, indent=2, sort_keys=True)
                report.write('\n')


if __name__ == '__main__':
    main()
