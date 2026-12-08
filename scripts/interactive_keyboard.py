#!/usr/bin/env python3
"""One supervised pulse per accepted terminal key press."""
import json
import math
import os
import select
import signal
import sys
import termios
import time
import tty

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger


# Conservative profiles only. See the Phase 9A.2 report for the evidence.
LINEAR_SPEEDS = (.02,)
ANGULAR_SPEEDS = ()
PULSE_SECONDS = {'slam': .79, 'manual': .79}
FEEDBACK_LIMIT = .50
SUPERVISOR = '/jethexa_controller'


class Keyboard:
    def __init__(self):
        self.mode = rospy.get_param('/phase9a2/mode', '')
        if (self.mode not in PULSE_SECONDS
                or rospy.get_param('/phase9a/jethexa_disarmed', False)
                or not rospy.get_param('/use_sim_time', False)
                or rospy.get_param('/phase7/enabled', False)):
            raise RuntimeError('Use a fresh isolated interactive slam or manual simulation')
        self.state = {}
        self.samples = {}
        self.models = ()
        self.level = 0
        self.active = False
        self.failed = False
        self.deadline = 0.
        self.vector = (0., 0.)
        self.origin = {}
        self.next_input = 0.
        self.last_clock = 0.
        self.clock_wall = time.monotonic()
        self.publisher = rospy.Publisher('/motion/manual/cmd_vel', TwistStamped, queue_size=1)
        self.subscribers = [
            rospy.Subscriber('/motion/status', String, self.status, queue_size=1),
            rospy.Subscriber('/gazebo/model_states', ModelStates, self.model_states, queue_size=1),
            rospy.Subscriber('/jethexa/joint_states', JointState, self.feedback, 'joints', queue_size=1),
            rospy.Subscriber('/simulation/ground_truth/odom', Odometry, self.feedback, 'truth', queue_size=1),
            rospy.Subscriber('/odom/raw', Odometry, self.feedback, 'raw', queue_size=1),
        ]

    def status(self, msg):
        if msg._connection_header.get('callerid') == SUPERVISOR:
            self.state = json.loads(msg.data)
            print('Supervisor: ' + json.dumps(self.state, sort_keys=True), flush=True)

    def model_states(self, msg):
        self.models = tuple(msg.name)

    def feedback(self, msg, name):
        xy = None
        if name != 'joints':
            position = msg.pose.pose.position
            xy = (position.x, position.y)
        self.samples[name] = (time.monotonic(), msg.header.stamp.to_sec(), xy)

    def fresh(self):
        samples = [self.samples.get(name) for name in ('joints', 'truth', 'raw')]
        sim, wall = rospy.get_time(), time.monotonic()
        return (sim > 0 and wall - self.clock_wall < FEEDBACK_LIMIT
                and 'jethexa' in self.models and 'phase9a2_visual_child' not in self.models
                and self.publisher.get_num_connections() == 1
                and all(sample and wall - sample[0] < FEEDBACK_LIMIT
                        and 0 <= sim - sample[1] <= FEEDBACK_LIMIT
                        for sample in samples))

    def request(self, name):
        service = '/motion/' + name
        try:
            rospy.wait_for_service(service, timeout=.3)
            reply = rospy.ServiceProxy(service, Trigger)()
            print('{}: {}'.format(service, reply.message), flush=True)
            return reply.success
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.failed = True
            print('{} unavailable: {}'.format(service, error), flush=True)
            return False

    def stop(self, why, service='cancel', force=False):
        active, self.active = self.active, False
        if active or force:
            print('Stop requested: {}. Wait for supervisor idle and standing.'.format(why),
                  flush=True)
            self.request(service)
        if active:
            for name, start in self.origin.items():
                sample = self.samples.get(name)
                if sample and start and sample[2]:
                    delta = math.hypot(sample[2][0] - start[0], sample[2][1] - start[1])
                    print('{} XY displacement at request: {:.3f} m'.format(name, delta), flush=True)

    def pulse(self, key):
        if key in 'sqe' or (key in 'ad' and not ANGULAR_SPEEDS):
            print('{} disabled: insufficient stopping evidence for this control.'.format(key.upper()), flush=True)
            return
        if (self.active or self.failed or self.state.get('phase') != 'idle'
                or self.state.get('source') or self.state.get('latch')
                or not self.fresh()):
            print('Movement refused: requires no active source and healthy, verified idle between pulses.', flush=True)
            return
        if key == 'w':
            self.vector = (LINEAR_SPEEDS[self.level], 0.)
        else:
            angular = ANGULAR_SPEEDS[min(self.level, len(ANGULAR_SPEEDS) - 1)]
            self.vector = (0., angular if key == 'a' else -angular)
        if not self.request('authorize_manual'):
            return
        self.active = True
        self.start_sim, self.start_wall = rospy.get_time(), time.monotonic()
        self.deadline = self.start_wall + 2.5
        self.next_command = self.start_wall
        self.observed_lease = False
        self.origin = {name: self.samples[name][2] for name in ('raw', 'truth')}
        print('Pulse {}: {:.3f} m/s, {:.3f} rad/s for {:.2f} sim s'.format(
            key.upper(), self.vector[0], self.vector[1], PULSE_SECONDS[self.mode]), flush=True)

    def run(self):
        print('W forward | S/A/D/Q/E: see supported profiles | Space cancel | X E-stop | '
              '+/- speed | Esc/Ctrl+C exit. Tap keys; hold-to-move is unavailable.', flush=True)
        self.show_speed()
        fd = sys.stdin.fileno()
        saved = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while not rospy.is_shutdown():
                readable, _, _ = select.select([fd], [], [], .025)
                sim, wall = rospy.get_time(), time.monotonic()
                if sim < self.last_clock:
                    self.failed = True
                if sim != self.last_clock:
                    self.last_clock, self.clock_wall = sim, wall
                if readable:
                    char = os.read(fd, 1).decode('ascii', errors='ignore').lower()
                    if not char or char == '\x1b':
                        return
                    if char == 'x':
                        self.failed = True
                        self.stop('keyboard E-stop', 'estop', force=True)
                    elif char == ' ':
                        self.stop('keyboard cancel', force=True)
                    elif char in '+-=':
                        self.level = max(0, min(len(LINEAR_SPEEDS) - 1, self.level + (-1 if char == '-' else 1)))
                        self.show_speed()
                    elif char in 'wsadqe':
                        quiet = wall >= self.next_input
                        self.next_input = wall + .30
                        if quiet or self.failed or self.state.get('latch'):
                            self.pulse(char)
                if self.active:
                    source = self.state.get('source')
                    self.observed_lease |= source == 'manual'
                    pending = (source is None and not self.observed_lease
                               and wall - self.start_wall < .20)
                    if (self.failed or self.state.get('latch') or (source != 'manual' and not pending)
                            or not self.fresh()):
                        self.failed = True
                        self.stop('lost authorization or feedback')
                    elif (time.monotonic() >= self.deadline
                          or rospy.get_time() - self.start_sim >= PULSE_SECONDS[self.mode]):
                        if time.monotonic() >= self.deadline:
                            self.failed = True
                        self.stop('bounded input expired')
                    elif source == 'manual' and wall >= self.next_command:
                        self.next_command = wall + .035
                        command = TwistStamped()
                        command.header.stamp = rospy.Time.now()
                        command.twist.linear.x, command.twist.angular.z = self.vector
                        self.publisher.publish(command)
        finally:
            try:
                self.stop('keyboard exit')
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, saved)

    def show_speed(self):
        angular = (ANGULAR_SPEEDS[min(self.level, len(ANGULAR_SPEEDS) - 1)]
                   if ANGULAR_SPEEDS else 0.)
        print('Selected speed: {:.3f} m/s, {:.3f} rad/s, {:.2f} sim s'.format(
            LINEAR_SPEEDS[self.level], angular, PULSE_SECONDS[self.mode]), flush=True)


def main():
    if (not sys.stdin.isatty() or not os.environ.get('ROS_MASTER_URI', '').startswith('http://127.0.0.1:')
            or os.environ.get('ROS_IP') != '127.0.0.1'):
        raise SystemExit('Use a local isolated demo shell with a terminal')
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    rospy.init_node('interactive_keyboard', disable_signals=True)
    try:
        Keyboard().run()
    except KeyboardInterrupt:
        pass
    finally:
        rospy.signal_shutdown('keyboard exit')


if __name__ == '__main__':
    main()
