#!/usr/bin/env python3
"""Record AMCL initialization and optional supervised pulses on a local simulation."""
import argparse
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import time

import rospy
import yaml
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty

from mapping_trial import MappingCapture, PULSES, node_cpu
from qualification_metrics import compose_pose
from qualify_motion import MANUAL, call, pose, stop_check, stream
from measure_motion import wait_for



class LocalizationCapture(MappingCapture):
    def __init__(self, output):
        super().__init__(output)
        self.subscribers.extend([
            rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.estimate_pose),
            rospy.Subscriber('/particlecloud', PoseArray, self.particles),
            rospy.Subscriber('/simulation/ground_truth/odom', Odometry, self.truth),
        ])
        if rospy.get_param('/phase5/mask_half_angle_deg',0):
            self.subscribers.append(rospy.Subscriber('/phase5/masked_scan',LaserScan,self.masked))

    def masked(self, msg):
        self.record('masked_scan', dict(stamp=msg.header.stamp.to_sec(),
            ray_count=len(msg.ranges), missing=sum(math.isnan(r) for r in msg.ranges)))

    def estimate_pose(self, msg):
        p = pose(msg.pose.pose)
        self.record('amcl_pose', dict(stamp=msg.header.stamp.to_sec(), frame=msg.header.frame_id,
                    pose=[p[0],p[1],p[3]], covariance=list(msg.pose.covariance)))

    def particles(self, msg):
        self.record('particles', dict(stamp=msg.header.stamp.to_sec(), frame=msg.header.frame_id,
                                      count=len(msg.poses)))

    def truth(self, msg):
        p = pose(msg.pose.pose)
        self.record('truth', dict(stamp=msg.header.stamp.to_sec(), pose=[p[0],p[1],p[3]]))


def window(capture, duration, update=None):
    start = rospy.get_time()
    last = start
    deadline = time.monotonic()+max(15, duration*8)
    while rospy.get_time()-start < duration:
        if time.monotonic() >= deadline or rospy.is_shutdown():
            raise RuntimeError('Simulation observation timed out')
        capture.ensure_healthy()
        if update is not None and rospy.get_time()-last >= .25:
            update()
            capture.record('nomotion', None)
            last = rospy.get_time()
        time.sleep(.02)


def run(args, capture, report, prior):
    initial = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
    manual = rospy.Publisher(MANUAL, TwistStamped, queue_size=1, tcp_nodelay=True)
    for service in ('/request_nomotion_update','/global_localization','/motion/cancel'):
        rospy.wait_for_service(service, timeout=25)
    def ready():
        return (capture.maps and capture.scan_count >= 5 and len(capture.body)>10
                and capture.statuses and capture.statuses[-1]['values']['phase']=='idle'
                and not capture.statuses[-1]['values']['source']
                and initial.get_num_connections()>0 and manual.get_num_connections()>=2)
    wait_for(ready, 50, 'map, subscriptions, LiDAR and disarmed standing')
    capture.ensure_healthy()
    report['grid'] = capture.maps[-1]['values']
    cpu = node_cpu('/amcl')
    bridge_cpu = None if report['odometry']=='raw' else node_cpu('/mapping_odometry')
    start_sim, start_wall = rospy.get_time(), time.monotonic()
    def seed(values, sigma):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.position.x, msg.pose.pose.position.y = values[:2]
        msg.pose.pose.orientation.z = math.sin(values[2]/2.)
        msg.pose.pose.orientation.w = math.cos(values[2]/2.)
        for i, sd in zip((0,7,35), sigma):
            msg.pose.covariance[i] = sd**2
        initial.publish(msg)

    if args.global_localization:
        rospy.ServiceProxy('/global_localization', Empty)()
    elif not args.observe:
        seed(prior, args.sigma)
    capture.record('initialization', dict(global_localization=args.global_localization, prior=prior))
    window(capture, 1.)
    update = rospy.ServiceProxy('/request_nomotion_update', Empty)
    window(capture, 7.2, update)
    capture.record('stationary_end',None)
    if args.reseed:
        recovery_prior = [p-d for p,d in zip(prior,args.offset)]
        seed(recovery_prior, (.25,.25,.35))
        capture.record('reseed', recovery_prior)
        window(capture, 1.)
        window(capture, 7.2, update)
    for index, vector in enumerate(PULSES[:args.pulses],1):
        capture.ensure_healthy()
        baseline = capture.body[-1]
        capture.record('pulse_start', dict(index=index, vector=vector))
        if not call('authorize_manual',capture):
            raise RuntimeError('Manual authorization denied')
        try:
            stream(manual,vector,.79,capture.ensure_healthy)
            request = capture.record('pulse_cancel', index)
        finally:
            call('cancel',capture)
        window(capture,3.7)
        end = capture.record('pulse_observation_end',index)
        result = stop_check(capture,request,end,baseline)
        report['pulses'].append(dict(index=index, vector=vector, **result))
        latest = capture.statuses[-1]['values']
        if not result['confirmed'] or latest['phase']!='idle' or latest['source']:
            raise RuntimeError('Pulse did not verify disarmed standing')
        window(capture,.6,update)
    elapsed = time.monotonic()-start_wall
    report.update(amcl_cpu_percent_one_core=100*(node_cpu('/amcl')-cpu)/elapsed,
                  rtf=(rospy.get_time()-start_sim)/elapsed, elapsed_wall_s=elapsed)
    if bridge_cpu is not None:
        report['bridge_cpu_percent_one_core'] = 100*(node_cpu('/mapping_odometry')-bridge_cpu)/elapsed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--offset',type=float,nargs=3,default=(0.,0.,0.))
    parser.add_argument('--sigma',type=float,nargs=3,default=(.25,.25,.35))
    parser.add_argument('--pulses',type=int,choices=range(5),default=0)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--global-localization',action='store_true')
    mode.add_argument('--observe',action='store_true',help='Record after an RViz or external initial pose')
    parser.add_argument('--reseed',action='store_true',help='Restore a nominal local seed after the first observation')
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in args.offset) or not all(math.isfinite(v) and v>0 for v in args.sigma):
        parser.error('Prior offsets must be finite and standard deviations must be finite and positive')
    if args.reseed and (args.pulses or args.global_localization or args.observe):
        parser.error('Reseeding requires a stationary local-initialization trial')
    if args.pulses and (args.global_localization or args.observe):
        parser.error('Movement requires an explicit local initial pose')
    port = os.environ.get('TODDLER_SIM_ROS_PORT','11425')
    if port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port or os.environ.get('ROS_IP')!='127.0.0.1':
        parser.error('Source the isolated project simulation environment')
    args.output.mkdir(parents=True,exist_ok=True)
    if (args.output/'capture.jsonl.gz').exists():
        parser.error('Choose a fresh evidence folder')
    report = dict(complete=False,pulses=[],offset=args.offset,sigma=args.sigma,
                  global_localization=args.global_localization,reseed=args.reseed,requested_pulses=args.pulses)
    def configured():
        try:
            return rospy.get_param('/phase5/ready', False)
        except (OSError, rospy.ROSException):
            return False

    try:
        wait_for(configured,35,'localization launch parameters')
        rospy.init_node('localization_trial')
        if not rospy.get_param('/use_sim_time',False):
            raise RuntimeError('Simulation time must be enabled')
        world = rospy.get_param('/phase5/world')
        mode = rospy.get_param('/phase5/odometry')
        source = Path(rospy.get_param('/phase5/map_file'))
        spawn = [float(v) for v in rospy.get_param('/phase5/spawn')]
        registration_path = Path(rospy.get_param('/phase5/registration'))
        registration = yaml.safe_load(registration_path.read_text())[world]
        meta = yaml.safe_load(source.read_text())
        image = source.parent/meta['image']
        if (hashlib.sha256(image.read_bytes()).hexdigest()!=registration['pgm_sha256']
                or hashlib.sha256(source.read_bytes()).hexdigest()!=registration['yaml_sha256']):
            raise RuntimeError('No registered alignment for this map and metadata')
        alignment = registration['world_to_map']
        nominal_map_pose = compose_pose(registration['nominal_world_to_map'],spawn)
        prior = [a+b for a,b in zip(nominal_map_pose,args.offset)]
        report.update(world=world,odometry=mode,spawn=spawn,prior=prior,world_to_map=alignment,
                      nominal_world_to_map=registration['nominal_world_to_map'],
                      map_metadata=meta, transform_tolerance_s=rospy.get_param('/amcl/transform_tolerance'),
                      mask_half_angle_deg=rospy.get_param('/phase5/mask_half_angle_deg'),
                      changed_obstacles=rospy.get_param('/phase5/changed_obstacles'))
        with gzip.open(str(args.output/'capture.jsonl.gz'),'wt',compresslevel=3) as log:
            capture = LocalizationCapture(log)
            try:
                run(args,capture,report,prior)
                report['complete'] = True
            finally:
                if args.pulses:
                    try:
                        call('cancel',capture)
                    except rospy.ServiceException as error:
                        report['cleanup_error'] = repr(error)
                        report['complete'] = False
                report.update(faults=capture.latches,scan_count=capture.scan_count)
                capture.close()
    except Exception as error:
        report['error'] = repr(error)
    (args.output/'report.json').write_text(json.dumps(report,indent=2,sort_keys=True)+'\n')
    if not report['complete']:
        raise SystemExit(report.get('error') or report.get('cleanup_error'))


if __name__=='__main__':
    main()
