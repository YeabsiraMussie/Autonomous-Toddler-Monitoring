#!/usr/bin/env python3
"""Measure a single isolated, already launched playroom."""
import argparse
import json
import math
from pathlib import Path
import statistics
import time

import rospy
from tf2_msgs.msg import TFMessage
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import GetWorldProperties
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

MOTION_SERVICE = '/jethexa/controller_manager/list_controllers'


def rate(values):
    return (len(values)-1)/(values[-1]-values[0]) if len(values) > 1 else None


def cpu_memory(pid):
    directory = Path('/proc') / str(pid)
    fields = (directory/'stat').read_text().rpartition(') ')[2].split()
    memory = int((directory/'statm').read_text().split()[1])
    return int(fields[11])+int(fields[12]), memory


def host_usage():
    total = tuple(map(int,Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
    memory = {line.split(':')[0]:int(line.split()[1]) for line in
              Path('/proc/meminfo').read_text().splitlines() if ':' in line}
    return total, (memory['MemTotal']-memory['MemAvailable'])/1024


def descendants(root_pid):
    children = [root_pid]
    result = {}
    for pid in children:
        try:
            directory = Path('/proc') / str(pid)
            children.extend(map(int,(directory/'task'/str(pid)/'children').read_text().split()))
            name = (directory/'comm').read_text().strip()
            if name in ('gzclient','gzserver','rviz'):
                result[name] = pid
        except FileNotFoundError:
            pass
    return result


def run(args):
    import os
    rospy.init_node('phase2r_environment_probe', anonymous=True)
    data = {}
    scans = []
    body = []
    odom = {}
    edges = {}
    def clock(msg):
        data['clock'] = (time.monotonic(),msg.clock.to_sec())
    def scan(msg):
        data['scan'] = msg
        scans.append((time.monotonic(),msg.header.stamp.to_sec()))
    def models(msg):
        if 'jethexa' in msg.name:
            i = msg.name.index('jethexa')
            p = msg.pose[i]
            body.append((p.position.x,p.position.y,p.position.z,
                         p.orientation.x,p.orientation.y))
        if 'realistic_playroom' in msg.name:
            p = msg.pose[msg.name.index('realistic_playroom')]
            data.setdefault('room_origins',set()).add((p.position.x,p.position.y,p.position.z))
    def odometry(msg, topic):
        odom[topic] = odom.get(topic,0)+1
    def tf(msg):
        caller = msg._connection_header.get('callerid')
        for t in msg.transforms:
            record = edges.setdefault((t.header.frame_id,t.child_frame_id),{})
            record[caller] = t.header.stamp.to_sec()
    listeners = [rospy.Subscriber('/clock',Clock,clock,queue_size=5),
                 rospy.Subscriber('/tf',TFMessage,tf,queue_size=30),
                 rospy.Subscriber('/tf_static',TFMessage,tf,queue_size=10),
                 rospy.Subscriber('/scan',LaserScan,scan,queue_size=10),
                 rospy.Subscriber('/gazebo/model_states',ModelStates,models,queue_size=1)]
    listeners += [rospy.Subscriber(topic,Odometry,odometry,topic,queue_size=5)
                  for topic in ('/odom/raw','/simulation/ground_truth/odom')]
    rospy.wait_for_service(MOTION_SERVICE,timeout=45)
    list_controllers = rospy.ServiceProxy(MOTION_SERVICE,ListControllers)
    deadline = time.monotonic()+65
    while time.monotonic() < deadline:
        states = {c.name:c.state for c in list_controllers().controller}
        if len(states) == 19 and all(v == 'running' for v in states.values()) and scans and body and len(odom) == 2:
            break
        time.sleep(.15)
    else:
        raise RuntimeError('Controllers, scan, body and odometry did not all become ready')
    initial_controllers = states
    ready = time.monotonic()
    args.output.with_suffix('.ready').write_text(str(ready))
    time.sleep(args.settle)
    start = time.monotonic()
    sim_start = data['clock'][1]
    body.clear()
    hz = os.sysconf("SC_CLK_TCK")
    page_mb = os.sysconf("SC_PAGE_SIZE") / 1024**2
    resource = []
    while time.monotonic()-start < args.duration:
        pids = descendants(args.launch_pid)
        if args.gui_pid:
            pids.update(descendants(args.gui_pid))
        row = dict(monotonic=time.monotonic(), host=host_usage())
        for name,pid in pids.items():
            row[name] = cpu_memory(pid)
        resource.append(row)
        time.sleep(.5)
    end = time.monotonic()
    sim_end = data['clock'][1]
    window = [(t,s) for t,s in scans if start <= t <= end]
    graph = {child:(parent,publishers.copy()) for (parent,child),publishers in edges.copy().items()}
    transforms = {}
    for source in ('base_link','lidar_visual_link'):
        node = source
        chain = []
        while node in graph and len(chain) < 12:
            parent,publishers = graph[node]
            chain.append(dict(parent=parent,child=node,publishers=publishers))
            node = parent
            if node == 'odom':
                break
        transforms[source] = dict(connected=node == 'odom',chain=chain)
    states = {c.name:c.state for c in list_controllers().controller}
    world = rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)()
    message = data['scan']
    result = dict(startup_seconds=ready-args.started, start=start,end=end,sim_start=sim_start,
                  sim_end=sim_end, rtf=(sim_end-sim_start)/(end-start),
                  scan_wall_hz=rate([t for t,s in window]),scan_sim_hz=rate([s for t,s in window]),
                  scan_count=len(window),scan_stamps_strictly_increasing=all(
                      b[1]>a[1] for a,b in zip(window,window[1:])),
                  scan_frame=message.header.frame_id,scan_sample_count=len(message.ranges),
                  scan_bounds=[message.range_min,message.range_max],
                  tf=transforms,odometry_counts=odom,controllers=states,
                  initial_controllers=initial_controllers,world_models=world.model_names,
                  room_origins=sorted(data.get('room_origins',[])),body_samples=len(body),
                  body_bounds=list(zip(map(min,zip(*body)),map(max,zip(*body)))))
    finite = [(message.angle_min+i*message.angle_increment,r)
              for i,r in enumerate(message.ranges) if math.isfinite(r)]
    result['finite_beams'] = len(finite)
    result['closest_returns'] = sorted(finite,key=lambda pair:pair[1])[:12]
    cpu_a, cpu_b = resource[0]['host'][0], resource[-1]['host'][0]
    cpu_total = sum(cpu_b)-sum(cpu_a)
    cpu_idle = cpu_b[3]+cpu_b[4]-cpu_a[3]-cpu_a[4]
    result['resources'] = dict(host=dict(cpu_percent=100*(1-cpu_idle/cpu_total),
        ram_used_median_mib=statistics.median(row['host'][1] for row in resource)))

    for name in ('gzserver','gzclient','rviz'):
        rows = [r for r in resource if name in r]
        if len(rows)>1:
            result['resources'][name] = dict(
                cpu_percent=100*(rows[-1][name][0]-rows[0][name][0])/hz
                /(rows[-1]['monotonic']-rows[0]['monotonic']),
                rss_median_mib=statistics.median(r[name][1] for r in rows)*page_mb,
                rss_peak_mib=max(r[name][1] for r in rows)*page_mb)
    args.output.with_suffix('.scan.csv').write_text('angle_rad,range_m\n'+
                ''.join('{:.7f},{}\n'.format(message.angle_min+i*message.angle_increment,r)
                        for i,r in enumerate(message.ranges)))
    args.output.with_suffix('.json').write_text(json.dumps(result,indent=2,sort_keys=True)+'\n')
    args.output.with_suffix('.samples.json').write_text(json.dumps(
        dict(resources=resource, scans=window),separators=(',',':'))+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('started',type=float)
    parser.add_argument('launch_pid',type=int)
    parser.add_argument('--gui-pid',type=int)
    parser.add_argument('--duration',type=float,default=20)
    parser.add_argument('--settle',type=float,default=6)
    run(parser.parse_args())
