#!/usr/bin/env python3
"""Independent, passive arrival and Linux scheduling probe."""
import glob
import json
import os
from pathlib import Path
import threading
import time

import rospy
from gazebo_msgs.msg import ModelStates
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String

last = {}
maximum = {}
count = {}
lock = threading.Lock()

def emit(kind, **data):
    print(json.dumps(dict(kind=kind, wall=time.monotonic(), **data), sort_keys=True), flush=True)

def arrival(msg, key):
    now = time.monotonic()
    with lock:
        prev = last.get(key)
        last[key] = now
        count[key] = count.get(key, 0) + 1
        if prev is None:
            return
        gap = now-prev
        if gap > maximum.get(key,0):
            maximum[key] = gap
        if gap >= .20:
            emit('gap', stream=key, gap=gap,
                 stamp=(msg.clock.to_sec() if key == 'clock' else
                        msg.header.stamp.to_sec() if key == 'joint' else None))

def status(msg):
    emit('supervisor_status', status=json.loads(msg.data))

def main():
    rospy.init_node('phase2r_external_probe', anonymous=True)
    refs = [rospy.Subscriber('/clock', Clock, arrival, 'clock', queue_size=1),
            rospy.Subscriber('/jethexa/joint_states', JointState, arrival, 'joint', queue_size=1),
            rospy.Subscriber('/gazebo/model_states', ModelStates, arrival, 'body', queue_size=1),
            rospy.Subscriber('/motion/status', String, status, queue_size=20)]
    while not rospy.is_shutdown():
        sched = {}
        for candidate in glob.glob('/proc/[0-9]*/comm'):
            try:
                file = Path(candidate)
                if file.read_text().strip() not in ('gzserver','gzclient','rviz'):
                    continue
                prefix = file.parent
                stat = (prefix/'stat').read_text().rpartition(') ')[2].split()
                sched[prefix.name] = dict(name=file.read_text().strip(), ticks=int(stat[11])+int(stat[12]),
                    rss_pages=int(stat[21]), scheduling=(prefix/'schedstat').read_text().split())
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
        pressure = Path('/proc/pressure/cpu')
        with lock:
            emit('sample', maxima=dict(maximum), counts=dict(count),
                 sched=sched, host_cpu=Path('/proc/stat').read_text().splitlines()[0],
                 cpu_pressure=pressure.read_text().strip() if pressure.exists() else None)
        time.sleep(2)

if __name__ == '__main__':
    main()
