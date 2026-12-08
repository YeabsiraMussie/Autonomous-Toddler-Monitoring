#!/usr/bin/env python3
"""Measure repeated stationary scans before, during and after visual overlays."""
import csv
import json
import math
import sys
import time
from pathlib import Path

import rospy
from gazebo_msgs.srv import DeleteModel, SpawnModel
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'scripts'))
from interactive_visuals import CHILD, TOYS, child_model, pose, toy_model


def main():
    out = Path(sys.argv[1])
    rospy.init_node('interactive_sensor_pair', anonymous=True)
    rospy.wait_for_service('/gazebo/spawn_sdf_model', timeout=20)
    assert rospy.get_param('/phase9a/jethexa_disarmed', False)
    rospy.wait_for_service('/gazebo/delete_model', timeout=20)
    spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
    delete = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
    status = {}
    until = time.monotonic() + 15
    while time.monotonic() < until:
        status = json.loads(rospy.wait_for_message('/motion/status', String, timeout=5).data)
        if status['phase'] == 'idle':
            break
        time.sleep(.3)
    assert status['phase'] == 'idle' and not status['latch'] and not status['source']
    trace = []
    def window(label):
        for _ in range(10):
            msg = rospy.wait_for_message('/scan', LaserScan, timeout=5)
            trace.append((label, msg.header.stamp.to_sec(), tuple(msg.ranges)))
    window('empty_first')
    window('empty_control')
    assert spawn(TOYS, toy_model().xml(), '', pose(), 'world').success
    time.sleep(.25)
    window('toys')
    assert spawn(CHILD, child_model().xml(), '', pose(.60, .25), 'world').success
    time.sleep(.25)
    window('toys_and_child')
    assert delete(CHILD).success and delete(TOYS).success
    time.sleep(.25)
    window('empty_after')
    with (out / 'paired-scan.csv').open('w') as sink:
        writer = csv.writer(sink)
        writer.writerows((label, stamp) + rays for label, stamp, rays in trace)

    baseline = trace[0][2]
    for label in sorted({item[0] for item in trace}):
        comparisons = [(a, b) for name, _, scan in trace if name == label
                       for a, b in zip(baseline, scan)]
        deltas = [abs(a-b) for a,b in comparisons if math.isfinite(a) and math.isfinite(b)]
        print(json.dumps(dict(window=label, finite=len(deltas), max_delta_m=max(deltas),
                              changed_gt_1cm=sum(x > .010001 for x in deltas),
                              finite_status_changes=sum(math.isfinite(a)!=math.isfinite(b)
                                                       for a,b in comparisons))))


if __name__ == '__main__':
    main()
