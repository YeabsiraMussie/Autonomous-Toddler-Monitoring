#!/usr/bin/env python3
"""Log long wall scheduling gaps without using Gazebo or ROS."""
import json
import os
import sys
import time

cpu = int(sys.argv[1])
os.sched_setaffinity(0, {cpu})
last = time.monotonic()
until = last + float(sys.argv[2])
while last < until:
    time.sleep(.02)
    now = time.monotonic()
    if now-last >= .15:
        print(json.dumps(dict(cpu=cpu, wall=now, previous=last, gap=now-last)), flush=True)
    last = now
