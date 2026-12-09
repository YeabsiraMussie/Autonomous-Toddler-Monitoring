#!/usr/bin/env python3
"""Record comparable GUI runs and inspect real actor and robot feedback."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import statistics
import subprocess
import time

import rospy
from gazebo_msgs.msg import LinkStates, ModelStates
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

ACTOR = 'phase9a3_animated_child'
PROXY = 'phase9a2_visual_child'
POSE_LINKS = ('hips', 'l_foot', 'r_foot', 'l_hand', 'r_hand')


def process_usage():
    lines = subprocess.check_output(['ps', '-eo', 'pid,comm,rss']).decode().splitlines()[1:]
    result = {}
    for line in lines:
        pid, name, rss = line.split()
        if name in ('gzserver', 'gzclient'):
            stat = Path('/proc/' + pid + '/stat').read_text().split(') ', 1)[1].split()
            result[name] = [int(stat[11]) + int(stat[12]), int(rss)]
    return result


def screenshot(output):
    windows = subprocess.check_output(['xwininfo', '-root', '-tree']).decode()
    win = re.search(r'^\s*(0x[0-9a-f]+) "Gazebo":', windows, re.M)
    if win:
        subprocess.run(['import', '-window', win[1], str(output)], check=True, timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', choices=('simple', 'animated', 'manual'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--duration', type=float, default=300.)
    parser.add_argument('--capture', action='store_true')
    parser.add_argument('--controls', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rospy.init_node('phase9a3_benchmark', anonymous=True)
    target = ACTOR if args.model == 'animated' else PROXY
    latest = {'sim': 0., 'robot': None, 'actor': None, 'bones': {},
              'state': {}, 'motion': {}}

    def models(msg):
        for key, name in [('robot', 'jethexa'), ('actor', target)]:
            if name in msg.name:
                pose = msg.pose[msg.name.index(name)]
                latest[key] = [pose.position.x, pose.position.y, pose.position.z,
                               2 * math.atan2(pose.orientation.z, pose.orientation.w)]

    def bones(msg):
        latest['bones'] = {name: [pose.position.x, pose.position.y, pose.position.z]
                           for name, pose in zip(msg.name, msg.pose)
                           if name.startswith(ACTOR + '::')}

    def decode(msg, key):
        latest[key] = json.loads(msg.data)

    def clock(msg):
        latest['sim'] = msg.clock.to_sec()

    subscribers = [
        rospy.Subscriber('/gazebo/model_states', ModelStates, models, queue_size=1),
        rospy.Subscriber('/gazebo/link_states', LinkStates, bones, queue_size=1),
        rospy.Subscriber('/clock', Clock, clock, queue_size=1),
        rospy.Subscriber('/motion/status', String, decode, 'motion', queue_size=2),
        rospy.Subscriber('/phase9a3/toddler_state', String, decode, 'state', queue_size=2),
    ]
    deadline = time.monotonic() + 60
    while not (latest['sim'] > 3 and latest['robot'] is not None and
               (latest['actor'] is not None or args.model == 'manual')):
        if time.monotonic() > deadline or rospy.is_shutdown():
            raise RuntimeError('World did not reach ready state: %r' % latest)
        time.sleep(.1)

    if args.model != 'manual':
        response = rospy.ServiceProxy('/motion/authorize_manual', Trigger)()
        assert not response.success, response
        (args.output / 'authorization.txt').write_text(str(response) + '\n')
    else:
        assert not rospy.get_param('/phase9a/jethexa_disarmed')
        assert not latest['bones']
        assert latest['actor'] is None
        (args.output / 'regression.txt').write_text(
            'Manual configuration loaded with JetHexa and no toddler actor. No gait requested.\n')

    if args.controls:
        movement = rospy.ServiceProxy('/phase9a2/toddler_movement', SetBool)
        reset = rospy.ServiceProxy('/phase9a3/reset_toddler', Trigger)
        deadline = time.monotonic() + 20
        while (latest['state'].get('state') != 'WALKING'
               or latest['actor'][:2] == [.60, .25]):
            if time.monotonic() >= deadline:
                raise RuntimeError('Actor did not enter a moving walking pose')
            time.sleep(.05)
        assert movement(False).success
        time.sleep(.6)
        paused = latest.copy()
        time.sleep(1.2)
        after = latest.copy()
        assert after['sim'] > paused['sim']
        assert after['actor'] == paused['actor'] and not after['state']['enabled']
        assert after['state']['state'] == 'WALKING'
        assert after['bones'] == paused['bones']
        assert reset().success
        time.sleep(.6)
        initial = latest.copy()
        assert initial['state']['state'] == 'STANDING_IDLE'
        assert initial['actor'][:2] == [.60, .25]
        assert movement(True).success
        deadline = time.monotonic() + 20
        while latest['actor'][:2] == [.60, .25]:
            if time.monotonic() >= deadline:
                raise RuntimeError('Resume did not advance along the seeded route')
            time.sleep(.1)
        report = {'paused': paused, 'after_pause': after, 'reset': initial, 'resumed': latest}
        (args.output / 'controls.json').write_text(json.dumps(report, indent=2) + '\n')

    first_usage = process_usage()
    started, initial_sim = time.monotonic(), latest['sim']
    previous_usage, previous_wall = first_usage, started
    captured, states = set(), {}
    last_state = None
    state_wall = started
    next_resource = started + 1.
    last_sim, last_advance = initial_sim, started
    with (args.output / 'poses.csv').open('w') as pose_file, (args.output / 'resources.csv').open('w') as res_file:
        pose_writer, res_writer = csv.writer(pose_file), csv.writer(res_file)
        pose_writer.writerow(['wall_s', 'sim_s', 'state', 'actor_x', 'actor_y', 'actor_z', 'actor_yaw',
                              'robot_x', 'robot_y', 'robot_z', 'robot_yaw', 'motion_source'] +
                             [name + '_' + axis for name in POSE_LINKS for axis in 'xyz'])
        res_writer.writerow(['wall_s', 'sim_s', 'server_cpu_pct', 'server_rss_kib',
                             'client_cpu_pct', 'client_rss_kib'])
        while time.monotonic() - started < args.duration:
            if rospy.is_shutdown():
                raise RuntimeError('ROS stopped during benchmark')
            now = time.monotonic()
            sim = latest['sim']
            if sim > last_sim:
                last_sim, last_advance = sim, now
            if now - last_advance > 4.0:
                raise RuntimeError('Gazebo clock stalled during benchmark')
            state = latest['state'].get('state', '')
            if state != last_state:
                states[state] = states.get(state, 0) + 1
                last_state, state_wall = state, now
            assert latest['motion'].get('source') is None
            actor = latest['actor'] or [None] * 4
            if actor[0] is not None:
                assert abs(actor[0]) <= 2.18 and abs(actor[1]) <= 1.68
            points = latest['bones']
            pose_writer.writerow([round(now - started, 3), sim, state] + actor + latest['robot'] +
                                 [latest['motion'].get('source')] +
                                 [v for name in POSE_LINKS for v in points.get(ACTOR + '::' + name, [None]*3)])
            if now >= next_resource:
                current = process_usage()
                row = [round(now - started, 3), sim]
                for name in ('gzserver', 'gzclient'):
                    if name in previous_usage and name in current and now > previous_wall:
                        ticks = current[name][0] - previous_usage[name][0]
                        row.extend([round(ticks / (os.sysconf("SC_CLK_TCK") * (now - previous_wall)) * 100, 2), current[name][1]])
                    else:
                        row.extend([None, None])
                res_writer.writerow(row)
                previous_usage, previous_wall = current, now
                next_resource = now + 1.
            if args.capture:
                label = state or 'simple'
                if label not in captured and now - state_wall > .55 and (state or args.model == 'simple'):
                    screenshot(args.output / (label.lower() + '.png'))
                    captured.add(label)
            time.sleep(.10)
    result = {'mode': args.model, 'duration_wall_s': time.monotonic() - started,
              'duration_sim_s': latest['sim'] - initial_sim, 'state_entries': states}
    result['real_time_factor'] = result['duration_sim_s'] / result['duration_wall_s']
    with (args.output / 'resources.csv').open() as rows:
        reader = list(csv.DictReader(rows))
    for field in ('server_cpu_pct', 'server_rss_kib', 'client_cpu_pct', 'client_rss_kib'):
        values = [float(row[field]) for row in reader if row[field]]
        result['mean_' + field] = statistics.mean(values) if values else None
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
