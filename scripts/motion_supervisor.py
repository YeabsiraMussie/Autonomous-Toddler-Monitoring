#!/usr/bin/env python3
"""Simulation-only exclusive command ingress and native gait stop supervisor."""
import json
import math
import runpy
import threading
import time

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
        self.source = self.owner = self.latch = None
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

        jethexa.os = SimulationOS()
        jethexa.rospy = SimulationROS()
        # Establish transport before the first one-shot standing target.
        x_joint_control.initialize_publisher('/jethexa')
        self.controller = jethexa.JetHexa(self, pwm=False)
        self.controller.cmd_period = period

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
        if (message._connection_header.get('callerid') != '/gazebo'
                or set(message.name) != LEG_NAMES
                or not len(message.position) == len(message.velocity) == len(LEG_NAMES)
                or not all(map(math.isfinite, list(message.position) + list(message.velocity)))):
            return
        with self.lock:
            sim = rospy.get_time()
            if 0 <= sim - message.header.stamp.to_sec() <= self.feedback_timeout:
                self.feedback_wall = time.monotonic()
                if (max(map(abs, message.velocity)) >= 0.10
                        or any(abs(angle - self.targets[name]) >= 0.10
                               for name, angle in zip(message.name, message.position))):
                    self.joints_not_still = sim

    def body_feedback(self, message):
        if (message._connection_header.get('callerid') != '/gazebo'
                or 'jethexa' not in message.name):
            return
        index = message.name.index('jethexa')
        linear, angular = message.twist[index].linear, message.twist[index].angular
        pose = message.pose[index]
        q = pose.orientation
        if not all(map(math.isfinite, (
                linear.x, linear.y, angular.x, angular.y, angular.z,
                pose.position.z, q.x, q.y, q.z, q.w))):
            return
        with self.lock:
            self.body_wall = time.monotonic()
            if (math.hypot(linear.x, linear.y) >= 0.02
                    or angular.x**2 + angular.y**2 + angular.z**2 >= 0.10**2
                    or 2 * (q.x**2 + q.y**2) > 1 - math.cos(0.10)):
                self.body_not_still = rospy.get_time()

    def poll_controllers(self):
        list_controllers = rospy.ServiceProxy('/jethexa/controller_manager/list_controllers',
                                             ListControllers)
        while not rospy.is_shutdown():
            try:
                running = {entry.name for entry in list_controllers().controller
                           if entry.state == 'running'}
                stamp = time.monotonic() if CONTROLLERS <= running else 0.0
            except (rospy.ServiceException, rospy.ROSException):
                stamp = 0.0
            with self.lock:
                self.controllers_wall = stamp
            time.sleep(0.25)

    def healthy(self, wall):
        return (self.controller.loop_thread.is_alive()
                and wall - self.controllers_wall < self.controller_timeout
                and wall - self.feedback_wall < self.feedback_timeout
                and wall - self.body_wall < self.feedback_timeout
                and all(x_joint_control.topics[name].get_num_connections() for name in LEG_NAMES)
                and wall - self.clock_wall < self.feedback_timeout)

    def standing_ready(self, sim):
        return sim - max(self.joints_not_still, self.body_not_still) >= self.settle

    def authorize(self, source):
        with self.lock:
            if (source not in self.enabled or self.phase != 'idle' or self.source
                    or self.latch or not self.healthy(time.monotonic())
                    or not self.standing_ready(rospy.get_time())):
                return TriggerResponse(False, 'Source disabled, busy, latched or unhealthy')
            self.source = source
            self.command_sim = rospy.get_time()
            self.command_wall = time.monotonic()
            self.reason = 'authorized'
            self.status()
            return TriggerResponse(True, source)

    def stop(self, reason, latch=False):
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
            if sim < self.clock_sim or not self.healthy(wall):
                self.stop('feedback_fault', latch=True)
                return
            stamp = message.header.stamp.to_sec()
            if stamp <= self.command_sim or not 0 <= sim - stamp < self.timeout:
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
            self.status_pub.publish(json.dumps(dict(
                phase=self.phase, source=self.source, latch=self.latch,
                reason=self.reason, sim=rospy.get_time(), wall=time.monotonic()
            )))

    def tick(self):
        wall, sim = time.monotonic(), rospy.get_time()
        if sim < self.clock_sim:
            self.feedback_wall = self.body_wall = 0.0
            self.joints_not_still = self.body_not_still = sim
            self.phase_sim = sim
            self.stop('clock_reset', latch=True)
        if sim != self.clock_sim:
            self.clock_sim, self.clock_wall = sim, wall
        healthy = self.healthy(wall)
        if self.phase == 'startup' and healthy:
            self.stop('startup')
        elif self.phase != 'startup' and not healthy and not self.latch:
            self.stop('feedback_fault', latch=True)
        elif self.source and self.expired(wall, sim):
            self.stop('timeout')

        if self.phase == 'draining' and self.controller.stopped.is_set():
            # Equivalent to Traveling.gait=0, without blocking an RPC or opening a bypass.
            self.controller.set_build_in_pose('DEFAULT_POSE', self.settle)
            self.phase, self.phase_sim = 'standing', sim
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
