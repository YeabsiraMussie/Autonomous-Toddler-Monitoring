#!/usr/bin/env python3
"""Record one stationary scene sample, with extra checks for visual mode."""
import csv
import json
import math
import sys
import time
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger


CHILD = 'phase9a2_visual_child'
TOYS = 'phase9a2_visual_toys'


def wait(topic, message):
    return rospy.wait_for_message(topic, message, timeout=12)


def current_child():
    models = wait('/gazebo/model_states', ModelStates)
    return models.pose[models.name.index(CHILD)].position


def service(name, kind):
    rospy.wait_for_service(name, timeout=12)
    return rospy.ServiceProxy(name, kind)


def main():
    out = Path(sys.argv[1])
    mode = sys.argv[2]
    rospy.init_node('interactive_scene_test', anonymous=True)
    status = {}
    until = time.monotonic() + 20
    while time.monotonic() < until:
        status = json.loads(wait('/motion/status', String).data)
        if status['phase'] == 'idle' or status['latch']:
            break
        time.sleep(.15)
    assert status['phase'] == 'idle' and not status['source'] and not status['latch'], status
    expected = {'baseline': set(), 'toys': {TOYS}, 'visual': {CHILD, TOYS},
                'disabled': {TOYS}}[mode]
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        names = set(wait('/gazebo/model_states', ModelStates).name)
        if names & {CHILD, TOYS} == expected:
            break
    assert names & {CHILD, TOYS} == expected and 'jethexa' in names, names

    scan = []
    laser = rospy.Subscriber('/scan', LaserScan, lambda m: scan.append(m), queue_size=1)
    duration = 17 if mode == 'visual' else 5
    wall_start = time.monotonic()
    sim_start = rospy.get_time()
    trace = []
    previous = sim_start
    while rospy.get_time() - sim_start < duration and time.monotonic() - wall_start < 38:
        if mode == 'visual':
            p = current_child()
            stamp = rospy.get_time()
            if stamp != previous:
                trace.append((stamp, p.x, p.y, p.z))
                previous = stamp
        time.sleep(.045)
    elapsed_wall = time.monotonic() - wall_start
    elapsed_sim = rospy.get_time() - sim_start
    laser.unregister()
    assert len(scan) > 10
    with (out / 'scan.csv').open('w') as f:
        csv.writer(f).writerows([(m.header.stamp.to_sec(),) + tuple(m.ranges) for m in scan])
    metrics = dict(models=sorted(names), scan_messages=len(scan),
                   scan_hz=(len(scan)-1) / (scan[-1].header.stamp - scan[0].header.stamp).to_sec(),
                   ray_count=len(scan[-1].ranges), wall_s=elapsed_wall, sim_s=elapsed_sim,
                   rtf=elapsed_sim/elapsed_wall)
    if mode == 'visual':
        assert not service('/motion/authorize_manual', Trigger)().success
        with (out / 'child.csv').open('w') as f:
            writer = csv.writer(f)
            writer.writerow(('sim_s', 'x_m', 'y_m', 'z_m'))
            writer.writerows(trace)
        travel = [math.hypot(b[1]-a[1], b[2]-a[2]) for a,b in zip(trace, trace[1:])]
        assert sum(travel) > 1. and all(abs(row[3]) < .001 for row in trace)
        assert all(-2.29 < row[1] < 2.29 and -1.79 < row[2] < 1.79 for row in trace)
        toggle = service('/phase9a2/toddler_movement', SetBool)
        toggle(False)
        time.sleep(.25)
        p = current_child()
        time.sleep(.7)
        still = current_child()
        assert math.hypot(still.x-p.x, still.y-p.y) < .001
        toggle(True)
        time.sleep(2.4)
        resumed = current_child()
        assert math.hypot(resumed.x-p.x, resumed.y-p.y) > .03
        service('/gazebo/pause_physics', Empty)()
        freeze = rospy.get_time()
        time.sleep(.35)
        assert rospy.get_time() == freeze
        service('/gazebo/unpause_physics', Empty)()
        service('/gazebo/reset_simulation', Empty)()
        time.sleep(.25)
        reset = current_child()
        assert math.hypot(reset.x-.60, reset.y-.25) < .02
        metrics.update(child_samples=len(trace), child_path_m=sum(travel), child_max_step_m=max(travel),
                       child_reset=[reset.x, reset.y], manual_denied=True, pause_resume=True)
    (out / 'scene.json').write_text(json.dumps(metrics, indent=2) + '\n')


if __name__ == '__main__':
    main()
