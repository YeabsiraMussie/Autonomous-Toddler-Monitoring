#!/usr/bin/env python3
"""Simulation-only exclusive command ingress and native gait stop supervisor."""
import json
import math
import runpy
import threading
import time
from collections import Counter

import kinematics
import roslib.packages
import rospy
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped, TwistWithCovarianceStamped
from jethexa_controller import build_in_pose, config, jethexa, x_joint_control
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from sim_gait import SimulationOS


SOURCES = ('manual', 'navigation', 'following')
LEG_NAMES = {config.SERVOS[index]['name'] for index in range(1, 19)}
CONTROLLERS = {'joint_state_controller'} | {name + '_position_controller' for name in LEG_NAMES}


def standing_targets():
    targets = {}
    for leg, foot in enumerate(build_in_pose.DEFAULT_POSE, start=1):
        for index, angle in enumerate(kinematics.set_leg_position(leg, foot), start=1):
            servo = config.SERVOS[(leg - 1) * 3 + index]
            targets[servo['name']] = servo['direction'] * (servo['offset'] + angle)
    return targets


class SimulationROS:
    """Keep the vendor gait thread alive across a backwards /clock jump."""

    def __getattr__(self, name):
        return getattr(rospy, name)

    @staticmethod
    def sleep(duration):
        try:
            rospy.sleep(duration)
        except rospy.exceptions.ROSTimeMovedBackwardsException:
            pass


class StandingBlend:
    """Optional simulation experiment through the vendor's existing pose setter."""

    def __init__(self, controller, duration):
        self.controller = controller
        self.duration = duration
        self.last_pose = None
        self.active = False
        self.next_sim = 0.0
        self.apply_pose = controller.set_pose_base
        controller.set_pose_base = self.record_pose

    def record_pose(self, pose, duration, pseudo=False, update_pose=False):
        self.apply_pose(pose, duration, pseudo=pseudo, update_pose=update_pose)
        if not pseudo:
            self.last_pose = tuple(map(tuple, pose))

    def start(self, sim):
        self.origin = self.last_pose
        self.goal = build_in_pose.DEFAULT_POSE
        # Only interpolate a near-support pose at the completed gait boundary.
        if self.origin is None or len(self.origin) != len(self.goal):
            rospy.loginfo('Standing blend refused: no complete last actuated pose')
            return False
        vertical = [abs(leg[2] - goal[2]) for leg, goal in zip(self.origin, self.goal)]
        if not all(math.isfinite(delta) and delta <= 5.0 for delta in vertical):
            rospy.loginfo('Standing blend refused: vertical offsets in mm %s', vertical)
            return False
        self.start_sim = self.next_sim = sim
        self.active = True
        self.step(sim)
        return True

    def step(self, sim):
        if sim + 1e-9 < self.next_sim:
            return
        fraction = min(1.0, max(0.0, (sim - self.start_sim) / self.duration))
        weight = fraction * fraction * (3.0 - 2.0 * fraction)
        pose = tuple(tuple(a + (b - a) * weight for a, b in zip(leg, goal))
                     for leg, goal in zip(self.origin, self.goal))
        # Preserve the manufacturer approach to inverse kinematics and joint publishing.
        self.controller.set_pose(pose, build_in_pose.DEFAULT_POSE_TRANSFORM, .02)
        self.next_sim = sim + .02
        self.active = fraction < 1.0



class Supervisor:
    def __init__(self):
        self.lock = threading.RLock()
        self.timeout = self.limit('command_timeout')
        self.feedback_timeout = self.limit('feedback_timeout_wall')
        self.controller_timeout = self.limit('controller_timeout_wall')
        self.stop_timeout = self.limit('stop_timeout_sim')
        self.settle = self.limit('settle_sim')
        self.max_linear = self.limit('max_linear')
        self.max_angular = self.limit('max_angular')
        period = self.limit('gait_period')
        self.enabled = set(rospy.get_param('~enabled_sources'))
        if not self.enabled <= set(SOURCES):
            raise ValueError('Unknown enabled motion source')
        self.source = self.owner = None
        self.latch = 'recovery_restart' if rospy.get_param('~recovery_restart', False) else None
        self.command_sim = self.command_wall = 0.0
        self.feedback_wall = self.body_wall = self.controllers_wall = 0.0
        self.joints_not_still = self.body_not_still = 0.0
        self.targets = standing_targets()
        self.clock_sim = 0.0
        self.clock_wall = time.monotonic()
        self.phase = 'startup'
        self.phase_sim = 0.0
        self.reason = 'startup'
        self.last_status = None
        self.fault_detail = None
        self.last_joint_stamp = None
        self.last_joint_rejection = None
        self.last_body_rejection = None
        self.last_command_stamp_rejection = None
        self.timestamp_rejections = Counter()
        self.controller_issue = None
        self.last_joint_posture = None
        self.last_body_posture = None

        jethexa.os = SimulationOS()
        jethexa.rospy = SimulationROS()
        # Establish transport before the first one-shot standing target.
        x_joint_control.initialize_publisher('/jethexa')
        self.controller = jethexa.JetHexa(self, pwm=False)
        self.controller.cmd_period = period
        height = float(rospy.get_param('~gait_height_mm', 40))
        if not 25 <= height <= 40:
            raise ValueError('Simulation gait lift must be between 25 and 40 mm')
        self.controller.cmd_height = height
        self.standing_blend = (StandingBlend(self.controller, self.settle)
                               if rospy.get_param('~experimental_standing_blend', False) else None)

        # Reuse the vendor odometry output format without registering its motion endpoints.
        vendor = roslib.packages.find_node('jethexa_controller', 'jethexa_controller_main.py')[0]
        self.publish_odom = runpy.run_path(vendor)['jethexaControlNode'].odometry_publish
        self.tf_prefix = ''
        self.odom_trans_pub = rospy.Publisher('~middle_tf', TransformStamped, queue_size=2)
        self.odometry_pub = rospy.Publisher('/odom/raw', Odometry, queue_size=2)
        self.twist_pub = rospy.Publisher('/twist_raw', TwistWithCovarianceStamped, queue_size=2)
        self.status_pub = rospy.Publisher('/motion/status', String, queue_size=10, latch=True)
        self.timer = rospy.Timer(rospy.Duration(0.02), lambda event: self.publish_odom(self, event),
                                 reset=True)
        self.subscribers = [
            rospy.Subscriber('/motion/' + source + '/cmd_vel', TwistStamped, self.command,
                             source, queue_size=1, tcp_nodelay=True)
            for source in SOURCES
        ]
        self.subscribers.extend([
            rospy.Subscriber('/jethexa/joint_states', JointState, self.feedback, queue_size=1),
            rospy.Subscriber('/gazebo/model_states', ModelStates, self.body_feedback, queue_size=1),
        ])
        self.services = [
            rospy.Service('/motion/authorize_' + source, Trigger,
                          lambda request, source=source: self.authorize(source))
            for source in SOURCES
        ]
        self.services.extend([
            rospy.Service('/motion/cancel', Trigger, self.cancel),
            rospy.Service('/motion/estop', Trigger, self.estop),
            rospy.Service('/motion/reset', Trigger, self.reset),
        ])
        threading.Thread(target=self.poll_controllers, daemon=True).start()

    @staticmethod
    def limit(name):
        value = float(rospy.get_param('~' + name))
        if not math.isfinite(value) or value <= 0:
            raise ValueError('Expected a positive finite ' + name)
        return value

    def feedback(self, message):
        publisher = message._connection_header.get('callerid')
        names = set(message.name)
        if (publisher != '/gazebo' or names != LEG_NAMES
                or not len(message.position) == len(message.velocity) == len(LEG_NAMES)
                or not all(map(math.isfinite, list(message.position) + list(message.velocity)))):
            with self.lock:
                self.last_joint_rejection = dict(
                    reason='invalid_joint_message', publisher=publisher,
                    missing_joints=sorted(LEG_NAMES - names),
                    unexpected_joints=sorted(names - LEG_NAMES),
                    position_count=len(message.position), velocity_count=len(message.velocity),
                    finite=all(map(math.isfinite, list(message.position) + list(message.velocity))),
                    wall=time.monotonic())
            return
        with self.lock:
            sim = rospy.get_time()
            stamp = message.header.stamp.to_sec()
            age = sim - stamp
            if 0 <= age <= self.feedback_timeout:
                self.feedback_wall = time.monotonic()
                self.last_joint_stamp = stamp
                speed = max(map(abs, message.velocity))
                if (speed >= 0.10
                        or any(abs(angle - self.targets[name]) >= 0.10
                               for name, angle in zip(message.name, message.position))):
                    self.joints_not_still = sim
                    self.last_joint_posture = dict(
                        sim=sim, max_speed_rad_s=speed,
                        outside_target=sorted(name for name, angle in zip(message.name, message.position)
                                              if abs(angle - self.targets[name]) >= 0.10))
            else:
                reason = 'future_stamp' if age < 0 else 'stale_stamp'
                self.timestamp_rejections['joint_' + reason] += 1
                self.last_joint_rejection = dict(
                    reason=reason, stamp=stamp, sim=sim, age_sim_s=age,
                    max_age_sim_s=self.feedback_timeout, wall=time.monotonic())

    def body_feedback(self, message):
        publisher = message._connection_header.get('callerid')
        if publisher != '/gazebo' or 'jethexa' not in message.name:
            with self.lock:
                self.last_body_rejection = dict(
                    publisher=publisher, reason=('unexpected_publisher' if publisher != '/gazebo'
                                                 else 'missing_jethexa'), wall=time.monotonic())
            return
        index = message.name.index('jethexa')
        linear, angular = message.twist[index].linear, message.twist[index].angular
        pose = message.pose[index]
        q = pose.orientation
        if not all(map(math.isfinite, (
                linear.x, linear.y, angular.x, angular.y, angular.z,
                pose.position.z, q.x, q.y, q.z, q.w))):
            with self.lock:
                self.last_body_rejection = dict(reason='nonfinite_model_state', wall=time.monotonic())
            return
        with self.lock:
            self.body_wall = time.monotonic()
            if (math.hypot(linear.x, linear.y) >= 0.02
                    or angular.x**2 + angular.y**2 + angular.z**2 >= 0.10**2
                    or 2 * (q.x**2 + q.y**2) > 1 - math.cos(0.10)):
                self.body_not_still = rospy.get_time()
                self.last_body_posture = dict(
                    sim=self.body_not_still, planar_speed_m_s=math.hypot(linear.x, linear.y),
                    angular_speed_rad_s=math.hypot(math.hypot(angular.x, angular.y), angular.z),
                    tilt_rad=2 * math.asin(min(1, math.hypot(q.x, q.y))))

    def poll_controllers(self):
        list_controllers = rospy.ServiceProxy('/jethexa/controller_manager/list_controllers',
                                             ListControllers)
        while not rospy.is_shutdown():
            issue = None
            try:
                controllers = list_controllers().controller
                running = {entry.name for entry in controllers if entry.state == 'running'}
                stamp = time.monotonic() if CONTROLLERS <= running else 0.0
                if not stamp:
                    states = {entry.name: entry.state for entry in controllers}
                    issue = dict(missing=sorted(CONTROLLERS - states.keys()),
                                 not_running={name: states[name] for name in CONTROLLERS - running
                                              if name in states})
            except (rospy.ServiceException, rospy.ROSException) as error:
                stamp = 0.0
                issue = dict(service_error=str(error))
            with self.lock:
                self.controllers_wall = stamp
                self.controller_issue = issue
            time.sleep(0.25)

    def health_checks(self, wall):
        yield 'gait_thread', self.controller.loop_thread.is_alive()
        yield 'controllers', wall - self.controllers_wall < self.controller_timeout
        yield 'joint_feedback', wall - self.feedback_wall < self.feedback_timeout
        yield 'body_feedback', wall - self.body_wall < self.feedback_timeout
        yield 'joint_connections', all(x_joint_control.topics[name].get_num_connections()
                                       for name in LEG_NAMES)
        yield 'clock', wall - self.clock_wall < self.feedback_timeout

    def first_health_failure(self, wall):
        return next((name for name, passes in self.health_checks(wall) if not passes), None)

    def healthy(self, wall):
        return self.first_health_failure(wall) is None

    def standing_ready(self, sim):
        return sim - max(self.joints_not_still, self.body_not_still) >= self.settle

    def diagnostic(self, wall, sim):
        checks = dict(self.health_checks(wall))
        return dict(
            failed_checks=[name for name, passes in checks.items() if not passes],
            freshness={
                name: dict(age_wall_s=wall-stamp if stamp else None, limit_wall_s=limit)
                for name, stamp, limit in (
                    ('controllers', self.controllers_wall, self.controller_timeout),
                    ('joint_feedback', self.feedback_wall, self.feedback_timeout),
                    ('body_feedback', self.body_wall, self.feedback_timeout),
                    ('clock', self.clock_wall, self.feedback_timeout))
            },
            missing_connections=sorted(name for name in LEG_NAMES
                                       if not x_joint_control.topics[name].get_num_connections()),
            controller_issue=self.controller_issue,
            last_rejected_joint_sample=self.last_joint_rejection,
            last_rejected_body_sample=self.last_body_rejection,
            last_rejected_command_stamp=self.last_command_stamp_rejection,
            timestamp_rejection_counts=dict(self.timestamp_rejections),
            joint_stamp_age_sim_s=(sim-self.last_joint_stamp if self.last_joint_stamp is not None
                                   else None),
            standing=dict(
                ready=self.standing_ready(sim), required_still_sim_s=self.settle,
                joint_still_sim_s=sim-self.joints_not_still, body_still_sim_s=sim-self.body_not_still,
                last_joint_violation=self.last_joint_posture, last_body_violation=self.last_body_posture,
                joint_speed_limit_rad_s=0.10, joint_target_limit_rad=0.10,
                body_speed_limit_m_s=0.02, body_angular_limit_rad_s=0.10, body_tilt_limit_rad=0.10))

    def authorize(self, source):
        with self.lock:
            reasons = []
            if source not in self.enabled:
                reasons.append('source_disabled')
            if self.phase != 'idle':
                reasons.append('phase_' + self.phase)
            if self.source:
                reasons.append('source_busy')
            if self.latch:
                reasons.append('latch_' + self.latch)

            health_failure = None
            if not reasons:
                health_failure = self.first_health_failure(time.monotonic())
                if health_failure is not None:
                    reasons.append('health_check_failed')
                elif not self.standing_ready(rospy.get_time()):
                    reasons.append('standing_not_confirmed')
            if reasons:
                detail = self.diagnostic(time.monotonic(), rospy.get_time())
                detail.update(reasons=reasons, first_failed_check=health_failure,
                              requested_source=source, active_source=self.source,
                              latch=self.latch, latched_fault_detail=self.fault_detail)
                return TriggerResponse(False, json.dumps(detail, sort_keys=True))
            self.source = source
            self.command_sim = rospy.get_time()
            self.command_wall = time.monotonic()
            self.reason = 'authorized'
            self.status()
            return TriggerResponse(True, source)

    def stop(self, reason, latch=False, failure=None, observed=None):
        if latch and not self.latch:
            self.latch = reason
        active = self.source is not None
        self.source = self.owner = None
        begin_startup = self.phase == 'startup' and self.healthy(time.monotonic())
        stop_idle = self.phase == 'idle' and (active or reason == 'clock_reset')
        if begin_startup or stop_idle:
            self.controller.stop_running()
            self.phase = 'draining'
            self.phase_sim = rospy.get_time()
        self.reason = reason
        if failure is not None:
            self.fault_detail = self.diagnostic(*observed)
            self.fault_detail.update(first_failed_check=failure,
                                     observed_wall=observed[0], observed_sim=observed[1])
        self.status()

    def cancel(self, _):
        with self.lock:
            self.stop('cancel')
            return TriggerResponse(True, 'Cancellation requested')

    def estop(self, _):
        with self.lock:
            self.stop('estop', latch=True)
            return TriggerResponse(True, 'Emergency stop latched')

    def reset(self, _):
        with self.lock:
            if (not self.latch or self.phase != 'idle' or not self.healthy(time.monotonic())
                    or not self.standing_ready(rospy.get_time())):
                return TriggerResponse(False, 'Reset requires a latched stop, standing hold and healthy feedback')
            self.latch = None
            self.fault_detail = None
            self.reason = 'reset'
            self.status()
            return TriggerResponse(True, 'Reset complete. Authorize a source separately')

    def command(self, message, source):
        with self.lock:
            if source != self.source or self.latch:
                return
            wall, sim = time.monotonic(), rospy.get_time()
            if self.expired(wall, sim):
                self.stop('timeout')
                return
            failure = ('simulation_time_regressed' if sim < self.clock_sim
                       else self.first_health_failure(wall))
            if failure is not None:
                self.stop('feedback_fault', latch=True, failure=failure, observed=(wall, sim))
                return
            stamp = message.header.stamp.to_sec()
            if stamp <= self.command_sim or not 0 <= sim - stamp < self.timeout:
                if stamp <= self.command_sim:
                    reason = 'non_increasing_stamp'
                else:
                    reason = 'future_stamp' if sim < stamp else 'stale_stamp'
                self.timestamp_rejections['command_' + reason] += 1
                self.last_command_stamp_rejection = dict(
                    reason=reason, source=source, stamp=stamp, previous_stamp=self.command_sim,
                    sim=sim, age_sim_s=sim-stamp, max_age_sim_s=self.timeout, wall=wall)
                return
            caller = message._connection_header.get('callerid')
            if not caller or (self.owner and caller != self.owner):
                self.stop('publisher_conflict', latch=True)
                return
            command = message.twist
            x, y, yaw = command.linear.x, command.linear.y, command.angular.z
            if not all(map(math.isfinite, (x, y, yaw))):
                self.stop('invalid_command', latch=True)
                return
            if x == y == yaw == 0:
                self.stop('zero')
                return
            scale = max(abs(x), abs(y))
            if scale:
                unit_norm = math.hypot(x / scale, y / scale)
                if scale > self.max_linear / unit_norm:
                    x = (x / scale) * self.max_linear / unit_norm
                    y = (y / scale) * self.max_linear / unit_norm
            limited = Twist()
            limited.linear.x, limited.linear.y = x, y
            limited.angular.z = max(-self.max_angular, min(self.max_angular, yaw))
            self.owner = caller
            self.command_sim, self.command_wall = stamp, wall
            self.controller.cmd_vel(limited)

    def expired(self, wall, sim):
        return wall - self.command_wall >= self.timeout or sim - self.command_sim >= self.timeout

    def status(self):
        state = (self.phase, self.source, self.latch, self.reason)
        if state != self.last_status:
            self.last_status = state
            state_message = dict(phase=self.phase, source=self.source, latch=self.latch,
                                 reason=self.reason, sim=rospy.get_time(), wall=time.monotonic())
            if self.fault_detail is not None:
                state_message['fault_detail'] = self.fault_detail
            if self.reason in ('stop_timeout', 'timeout'):
                state_message['diagnostic'] = self.diagnostic(state_message['wall'], state_message['sim'])
            self.status_pub.publish(json.dumps(state_message))

    def tick(self):
        wall, sim = time.monotonic(), rospy.get_time()
        if sim < self.clock_sim:
            self.feedback_wall = self.body_wall = 0.0
            self.joints_not_still = self.body_not_still = sim
            self.phase_sim = sim
            self.stop('clock_reset', latch=True, failure='simulation_time_regressed',
                      observed=(wall, sim))
        if sim != self.clock_sim:
            self.clock_sim, self.clock_wall = sim, wall
        failure = self.first_health_failure(wall)
        healthy = failure is None
        if self.phase == 'startup' and healthy:
            self.stop('startup')
        elif self.phase != 'startup' and not healthy and not self.latch:
            self.stop('feedback_fault', latch=True, failure=failure, observed=(wall, sim))
        elif self.source and self.expired(wall, sim):
            self.stop('timeout')

        blend = self.standing_blend
        if self.phase == 'draining' and self.controller.stopped.is_set():
            # Only normal explicit cancellation can use the experimental transition.
            interpolating = (blend is not None and healthy and not self.latch
                             and self.reason == 'cancel' and blend.start(sim))
            if not interpolating:
                self.controller.set_build_in_pose('DEFAULT_POSE', self.settle)
            if blend is not None:
                rospy.loginfo('Experimental standing blend %s at %.6f',
                              'started' if interpolating else 'not applied', sim)
            self.phase, self.phase_sim = 'standing', sim
        elif self.phase == 'standing' and blend is not None and blend.active:
            if not healthy or self.latch:
                blend.active = False
                self.controller.set_build_in_pose('DEFAULT_POSE', self.settle)
            else:
                blend.step(sim)
        elif (self.phase == 'standing' and sim - self.phase_sim >= self.settle
              and self.standing_ready(sim)
              and self.controller.new_pose_setter is None and healthy):
            self.phase = 'idle'
        if self.phase in ('draining', 'standing') and sim - self.phase_sim > self.stop_timeout:
            self.latch = self.latch or 'stop_timeout'
            self.reason = 'stop_timeout'
        self.status()

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.tick()
            time.sleep(0.01)


if __name__ == '__main__':
    rospy.init_node('jethexa_controller')
    if config.SIMULATE is not True or not rospy.get_param('/use_sim_time', False):
        raise SystemExit('Motion supervisor requires simulation mode and simulation time')
    Supervisor().run()
