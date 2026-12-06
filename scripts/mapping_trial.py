#!/usr/bin/env python3
"""Capture one fixed, supervised mapping trial on an isolated local master."""
import argparse
import collections
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time

import rospy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_msgs.msg import TFMessage

from qualify_motion import Capture, MANUAL, call, pose, stop_check, stream
from measure_motion import wait_for


PULSES = ((.02, 0., 0.), (0., 0., .09), (0., .02, 0.), (-.02, 0., 0.))


class MappingCapture(Capture):
    def __init__(self, output):
        super().__init__(output, scans=True)
        self.maps = []
        self.latches = []
        self.scan_count = 0
        self.subscribers.extend([
            rospy.Subscriber('/map', OccupancyGrid, self.grid, queue_size=3),
            rospy.Subscriber('/tf', TFMessage, self.transforms, False, queue_size=30),
            rospy.Subscriber('/tf_static', TFMessage, self.transforms, True, queue_size=10),
            rospy.Subscriber('/phase4/odometry_input', Odometry, self.alternate, queue_size=10),
        ])

    def status(self, message):
        super().status(message)
        r = self.statuses[-1]
        s = r['values']
        if s['latch'] or s['reason'] in ('timeout','feedback_fault','stop_timeout'):
            self.latches.append(r)

    def scan(self, message):
        if message._connection_header.get('callerid') == '/gazebo':
            super().scan(message)
            self.scan_count += 1

    def grid(self, msg):
        data = bytes(v+1 for v in msg.data)
        info = msg.info
        self.record('grid', dict(stamp=msg.header.stamp.to_sec(), frame=msg.header.frame_id,
                    width=info.width,height=info.height,resolution=info.resolution,
                    origin=pose(info.origin),known=sum(v>0 for v in data),
                    occupied=sum(v>50 for v in data), sha256=hashlib.sha256(data).hexdigest()),
                    self.maps)

    def transforms(self, msg, static):
        caller = msg._connection_header.get('callerid')
        for edge in msg.transforms:
            parent, child = edge.header.frame_id, edge.child_frame_id
            if not static and (parent,child) not in (('map','odom'),('odom','base_link')):
                continue
            t,q = edge.transform.translation, edge.transform.rotation
            angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.record('tf', dict(parent=parent,child=child,caller=caller,static=static,
                stamp=edge.header.stamp.to_sec(),x=t.x,y=t.y,z=t.z,yaw=angle))

    def alternate(self, msg):
        self.record('alternate',dict(stamp=msg.header.stamp.to_sec(),pose=pose(msg.pose.pose)))

    def ensure_healthy(self):
        if self.latches:
            raise RuntimeError('Supervisor reported a lease or standing fault')
        if not self.body or time.monotonic()-self.body[-1]['wall']>.75:
            raise RuntimeError('Body evidence unavailable during trial')


def save_map(path):
    subprocess.run(['rosrun','map_server','map_saver','-f',path.name],cwd=str(path.parent.resolve()),check=True,timeout=20)


def node_cpu(node):
    """Read the local process clock. ROS and tests share the same PID namespace."""
    import xmlrpc.client
    _, _, uri = rospy.get_master().lookupNode(node)
    code, _, pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
    if code != 1:
        raise RuntimeError('Could not resolve PID for '+node)
    fields = Path('/proc/{}/stat'.format(pid)).read_text().rsplit(')',1)[1].split()
    return (int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK')


def sim_wait(seconds, wall=12):
    start = rospy.get_time()
    wait_for(lambda: rospy.get_time()-start>=seconds,wall,'simulation observation')


def trial(capture, report, output, count):
    pub = rospy.Publisher(MANUAL,TwistStamped,queue_size=1,tcp_nodelay=True)
    def ready():
        if capture.latches:
            raise RuntimeError('Supervisor fault before mapping trial')
        return (capture.maps and capture.maps[-1]['values']['known']>0 and
                capture.statuses and capture.statuses[-1]['values']['phase']=='idle' and
                len(capture.body)>10 and pub.get_num_connections()>=2)
    wait_for(ready,45,'initial map and healthy standing')
    sim_wait(.6)
    capture.ensure_healthy()
    report['initial_grid'] = capture.maps[-1]
    save_map(output/'initial')
    begin_wall,begin_sim = time.monotonic(),rospy.get_time()
    try:
        cpu = node_cpu('/phase4_gmapping')
    except (RuntimeError,OSError,ValueError) as error:
        cpu = None
        report['cpu_measurement_error'] = repr(error)
    start_maps = len(capture.maps)
    for index,vector in enumerate(PULSES[:count],1):
        capture.ensure_healthy()
        initial = capture.body[-1]
        start = capture.record('pulse_start',dict(index=index,vector=vector))
        if not call('authorize_manual',capture):
            raise RuntimeError('Manual lease denied before pulse {}'.format(index))
        try:
            stream(pub,vector,.79,capture.ensure_healthy)
            request = capture.record('pulse_cancel',index)
        finally:
            call('cancel',capture)
        sim_wait(3.7,27)
        end = capture.record('pulse_observation_end',index)
        metrics = stop_check(capture,request,end,initial)
        moves = [r for r in capture.body if start['wall']<=r['wall']<=end['wall']]
        peak = max(math.hypot(r['values'][0]-initial['values'][0],
                              r['values'][1]-initial['values'][1]) for r in moves)
        heading_delta = math.atan2(math.sin(moves[-1]['values'][3]-initial['values'][3]),
                                   math.cos(moves[-1]['values'][3]-initial['values'][3]))
        report['pulses'].append(dict(index=index,vector=vector,peak_translation_m=peak,
                                     net_yaw_rad=heading_delta,**metrics))
        capture.ensure_healthy()
        latest = capture.statuses[-1]['values']
        if not metrics['confirmed'] or latest['phase'] != 'idle' or latest['source']:
            raise RuntimeError('Pulse {} did not verify a disarmed standing hold'.format(index))
    if not count:
        sim_wait(2.)
    elapsed_wall = time.monotonic()-begin_wall
    report.update(map_updates=len(capture.maps)-start_maps,
                  elapsed_sim_s=rospy.get_time()-begin_sim, elapsed_wall_s=elapsed_wall)
    report['rtf'] = report['elapsed_sim_s']/elapsed_wall
    if cpu is not None:
        report['gmapping_cpu_percent_one_core'] = 100*(node_cpu('/phase4_gmapping')-cpu)/elapsed_wall
    if count and report['map_updates']==0:
        raise RuntimeError('No map update during movement observation')


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output',type=Path)
    cli.add_argument('--pulses',type=int,choices=range(len(PULSES)+1),default=len(PULSES))
    args=cli.parse_args()
    port=os.environ.get('TODDLER_SIM_ROS_PORT','11425')
    if (port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port
            or os.environ.get('ROS_IP')!='127.0.0.1'):
        cli.error('Source the isolated project simulation environment')
    def configured():
        try:
            return rospy.get_param('/use_sim_time',False) and rospy.has_param('/phase4/world')
        except (OSError,rospy.ROSException):
            return False
    wait_for(configured,20,'isolated mapping parameters')
    rospy.init_node('mapping_trial')
    rospy.wait_for_service('/motion/cancel',timeout=20)
    args.output.mkdir(exist_ok=True)
    report=dict(world=rospy.get_param('/phase4/world'),odometry=rospy.get_param('/phase4/odometry'),
                complete=False,pulses=[])
    with gzip.open(str(args.output/'capture.jsonl.gz'),'xt',compresslevel=3) as log:
        capture=MappingCapture(log)
        try:
            trial(capture,report,args.output,args.pulses)
            report['complete']=True
        except Exception as error:
            report['error']=repr(error)
        finally:
            try:
                call('cancel',capture)
            except rospy.ServiceException as error:
                report['cleanup_error']=repr(error)
            if capture.maps:
                try:
                    save_map(args.output/('final' if report['complete'] else 'aborted'))
                except (OSError,subprocess.SubprocessError) as error:
                    report['map_save_error']=repr(error)
                    report['complete']=False
                report['final_grid']=capture.maps[-1]
            report['scan_count']=capture.scan_count
            report['faults']=capture.latches
            authorities=collections.defaultdict(set)
            for event in capture.events:
                if event['kind']=='tf':
                    tf=event['values']
                    authorities[tf['parent']+' -> '+tf['child']].add(tf['caller'])
            report['tf_authorities']={k:sorted(v) for k,v in authorities.items()}
            capture.close()
            (args.output/'report.json').write_text(json.dumps(report,indent=2,sort_keys=True)+'\n')
    if not report['complete']:
        raise SystemExit(report.get('error') or report.get('map_save_error'))


if __name__=='__main__':
    main()
