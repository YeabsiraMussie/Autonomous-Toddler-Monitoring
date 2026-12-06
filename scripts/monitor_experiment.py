#!/usr/bin/env python3
"""Run and record one bounded, supervised JetHexa simulation experiment."""
import argparse
from bisect import bisect_left
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import resource
import subprocess
from threading import Lock, Thread
import time
from types import SimpleNamespace
from urllib.parse import urlparse

import rospy
from gazebo_msgs.srv import GetWorldProperties
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from measure_motion import wait_for, wrap
from motion_supervisor import LEG_NAMES, standing_targets
from qualification_metrics import local_xy
from qualify_motion import MANUAL, VECTORS, pose, stamped, stop_check


TOPICS = {
    'ground_truth': '/simulation/ground_truth/odom',
    'raw_odometry': '/odom/raw',
    'joints': '/jethexa/joint_states',
    'status': '/motion/status',
}
POSE = ('x_m', 'y_m', 'z_m', 'yaw_rad', 'roll_rad', 'pitch_rad')
VELOCITY = ('vx_m_s', 'vy_m_s', 'wz_rad_s')
TIMES = ('wall_s', 'sim_s', 'stamp_sim_s')


def now():
    return dict(wall_s=time.monotonic(), sim_s=rospy.get_time())


def call(topic, kind=Trigger):
    """Bound waiting on an isolated service without bypassing the watchdog."""
    result = Queue(maxsize=1)

    def invoke():
        try:
            result.put((True, rospy.ServiceProxy(topic, kind)()))
        except (rospy.ROSException, rospy.ServiceException, OSError) as error:
            result.put((False, error))

    Thread(target=invoke, daemon=True).start()
    try:
        success, value = result.get(timeout=3)
    except Empty:
        raise RuntimeError('Timed out calling ' + topic)
    if not success:
        raise RuntimeError('{}: {}'.format(topic, value))
    return value


def require_simulation():
    for key in ('ROS_MASTER_URI', 'GAZEBO_MASTER_URI'):
        uri = urlparse(os.environ.get(key, ''))
        if uri.scheme != 'http' or uri.hostname != '127.0.0.1' or not uri.port or uri.port in (11311, 11345):
            raise RuntimeError('Set isolated loopback ROS and Gazebo endpoints before running')
    if os.environ.get('ROS_IP') != '127.0.0.1' or not rospy.get_param('/use_sim_time', False):
        raise RuntimeError('This tool requires the local simulation environment and /use_sim_time')
    world = call('/gazebo/get_world_properties', GetWorldProperties)
    if not world.success or 'jethexa' not in world.model_names:
        raise RuntimeError('Gazebo JetHexa is unavailable')
    return world.model_names


class Recorder:
    def __init__(self):
        self.lock = Lock()
        self.rows = {name: [] for name in TOPICS}
        self.rows.update(commands=[], events=[])
        self.subscribers = [
            rospy.Subscriber(TOPICS[name], Odometry, self.odometry, name, queue_size=25,
                             tcp_nodelay=True)
            for name in ('ground_truth', 'raw_odometry')]
        self.subscribers += [
            rospy.Subscriber(TOPICS['joints'], JointState, self.joints, queue_size=25,
                             tcp_nodelay=True),
            rospy.Subscriber(TOPICS['status'], String, self.status, queue_size=20)]

    def record(self, name, fields, receipt=None):
        row = dict(receipt or now())
        row.update(fields)
        with self.lock:
            self.rows[name].append(row)
        return row

    def latest(self, name):
        with self.lock:
            return self.rows[name][-1] if self.rows[name] else None

    def event(self, name, **details):
        return self.record('events', dict(event=name, **details))

    def odometry(self, msg, name):
        receipt = now()
        expected = '/gazebo_reference_odom' if name == 'ground_truth' else '/jethexa_controller'
        if msg._connection_header.get('callerid') != expected:
            return
        p = pose(msg.pose.pose)
        t = msg.twist.twist
        twist = (t.linear.x, t.linear.y, t.angular.z)
        angular_speed = math.sqrt(t.angular.x**2 + t.angular.y**2 + t.angular.z**2)
        values = p + list(twist) + [angular_speed]
        if all(map(math.isfinite, values)):
            fields = dict(zip(POSE + VELOCITY, values))
            fields.update(stamp_sim_s=msg.header.stamp.to_sec(), frame=msg.header.frame_id,
                          child_frame=msg.child_frame_id, angular_speed_rad_s=angular_speed)
            self.record(name, fields, receipt)

    def joints(self, msg):
        receipt = now()
        if (msg._connection_header.get('callerid') != '/gazebo'
                or set(msg.name) != LEG_NAMES
                or not len(msg.name) == len(msg.position) == len(msg.velocity) == len(LEG_NAMES)
                or not all(map(math.isfinite, list(msg.position) + list(msg.velocity)))):
            return
        self.record('joints', dict(stamp_sim_s=msg.header.stamp.to_sec(),
                                  position=dict(zip(msg.name, msg.position)),
                                  velocity=dict(zip(msg.name, msg.velocity))), receipt)

    def status(self, message):
        receipt = now()
        if message._connection_header.get('callerid') == '/jethexa_controller':
            self.record('status', dict(status=json.loads(message.data)), receipt)

    def close(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
        with self.lock:
            return {key: sorted(value, key=lambda row: row['wall_s'])
                    for key, value in self.rows.items()}


def settled(recorder, publisher, limit):
    latest = recorder.latest('status')
    if not latest:
        return False
    state = latest['status']
    if state['latch'] or state['source']:
        raise RuntimeError('Supervisor unavailable: ' + json.dumps(state, sort_keys=True))
    if publisher.get_num_connections() != 1 or state['phase'] != 'idle':
        return False
    timepoints = now()
    for name in ('ground_truth', 'raw_odometry', 'joints'):
        row = recorder.latest(name)
        if (not row or timepoints['wall_s']-row['wall_s'] >= limit
                or not 0 <= timepoints['sim_s']-row['stamp_sim_s'] <= limit):
            return False
    return timepoints['sim_s']-state['sim'] >= .5


def drive(options, recorder, publisher, vector, freshness):
    wait_for(lambda: settled(recorder, publisher, freshness), 15,
             'healthy standing feedback and exactly one manual subscriber')
    recorder.event('authorization_requested')
    response = call('/motion/authorize_manual')
    recorder.event('authorization_response', success=response.success, message=response.message)
    if not response.success:
        raise RuntimeError('Manual authorization denied: ' + response.message)
    try:
        command = recorder.event('command_start')
        last_sim = command['sim_s']-1
        deadline = command['wall_s']+8
        while not rospy.is_shutdown():
            point = now()
            sim = point['sim_s']
            if point['wall_s'] >= deadline or sim < last_sim:
                raise RuntimeError('Simulation clock stalled or moved backward')
            if sim-command['sim_s'] >= options.duration:
                break
            state = recorder.latest('status')['status']
            if state['latch'] or (sim-command['sim_s'] > .15 and state['source'] != 'manual'):
                raise RuntimeError('Supervisor revoked motion: ' + json.dumps(state))
            for name in ('ground_truth', 'raw_odometry', 'joints'):
                if point['wall_s']-recorder.latest(name)['wall_s'] >= freshness:
                    raise RuntimeError('Monitor lost ' + name + ' feedback')
            if sim > last_sim:
                stamped(publisher, vector, sim)
                recorder.record('commands', dict(zip(VELOCITY, vector), stamp_sim_s=sim), point)
                last_sim = sim
            time.sleep(.04)
    finally:
        # This scope is entered only after a successful lease response.
        recorder.event('cancellation_request')
        response = call('/motion/cancel')
        recorder.event('cancellation_response', success=response.success, message=response.message)
        if not response.success:
            raise RuntimeError('Cancellation service rejected the request')


def observe_stop(recorder):
    start = now()
    wait_for(lambda: rospy.get_time()-start['sim_s'] >= 3.7, 12, 'post-cancellation feedback')
    recorder.event('observation_end')


def csv_rows(directory, name, columns, rows):
    with (directory/(name+'.csv')).open('w', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=columns, extrasaction='ignore', lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def export_raw(directory, data):
    for name in ('ground_truth', 'raw_odometry'):
        csv_rows(directory, name, TIMES+POSE+VELOCITY+('angular_speed_rad_s', 'frame', 'child_frame'),
                 data[name])
    csv_rows(directory, 'commands', TIMES+VELOCITY, data['commands'])
    columns = tuple(sorted(LEG_NAMES))
    for key in ('position', 'velocity'):
        csv_rows(directory, 'joint_'+key, TIMES+columns, (dict(row, **row[key]) for row in data['joints']))
    for name in ('status', 'events'):
        csv_rows(directory, name, TIMES+('event', 'details_json'),
                 (dict(row, details_json=json.dumps(row.get('status',row), sort_keys=True))
                  for row in data[name]))


def physical(row):
    values = [row[k] for k in POSE]
    values.extend([math.hypot(row['vx_m_s'], row['vy_m_s']), row['angular_speed_rad_s']])
    return dict(wall=row['wall_s'], sim=row['sim_s'], values=values)


def event_point(row):
    return dict(wall=row['wall_s'], sim=row['sim_s'])


def arc(rows):
    return sum(math.hypot(b['x_m']-a['x_m'], b['y_m']-a['y_m'])
               for a, b in zip(rows, rows[1:]))


def measured_window(rows, start, end, limit):
    selected = [r for r in rows if start <= r['wall_s'] <= end]
    times = [start]+[r['wall_s'] for r in selected]+[end]
    return selected if len(selected) >= 2 and max(b-a for a,b in zip(times,times[1:])) < limit else []


def varied_speed(rows):
    """Time-weighted mean planar speed over the sampled command interval."""
    speed = [math.hypot(row['vx_m_s'],row['vy_m_s']) for row in rows]
    if len(speed) < 2:
        return {}
    duration = rows[-1]['stamp_sim_s']-rows[0]['stamp_sim_s']
    if duration <= 0 or any(b['stamp_sim_s'] < a['stamp_sim_s'] for a,b in zip(rows,rows[1:])):
        return {}
    def average(values):
        return sum((u+v)*.5*(b['stamp_sim_s']-a['stamp_sim_s'])
                   for a,b,u,v in zip(rows,rows[1:],values,values[1:]))/duration
    yaw = [abs(row['wz_rad_s']) for row in rows]
    return dict(mean_planar_m_s=average(speed), peak_planar_m_s=max(speed),
                mean_absolute_yaw_rad_s=average(yaw), peak_absolute_yaw_rad_s=max(yaw),
                speed_sample_span_sim_s=duration)


def analyze(data, events, limit, distance):
    if not all(key in events for key in ('command_start','cancellation_request','observation_end')):
        return {}
    start, cancel, end = (events[k] for k in ('command_start','cancellation_request','observation_end'))
    ground = data['ground_truth']
    anchor = next((row for row in reversed(ground) if row['wall_s'] <= start['wall_s']), None)
    if not anchor or start['wall_s']-anchor['wall_s'] >= limit:
        return {}
    motion = measured_window(ground,start['wall_s'],end['wall_s'],limit)
    joints = measured_window(data['joints'],cancel['wall_s'],end['wall_s'],limit)
    results = dict(ground_window_complete=bool(motion), stop_joint_window_complete=bool(joints))
    if not motion:
        return results
    if any(b['sim_s'] < a['sim_s'] for a,b in zip(motion,motion[1:])):
        results['clock_epoch_valid'] = False
        return results
    travelled = 0.0
    distance.append(dict(anchor, cumulative_distance_m=travelled))
    for a,b in zip([anchor]+motion,motion):
        travelled += arc([a,b])
        distance.append(dict(b,cumulative_distance_m=travelled))
    onset = next((r for r in motion
                  if math.hypot(r['x_m']-anchor['x_m'],r['y_m']-anchor['y_m']) >= .005
                  or abs(wrap(r['yaw_rad']-anchor['yaw_rad'])) >= .02), None)
    if onset:
        events['physical_movement_start'] = dict(onset, event='physical_movement_start')
    results.update(total_distance_m=travelled,
                   response_wall_s=onset['wall_s']-start['wall_s'] if onset else None,
                   response_sim_s=onset['sim_s']-start['sim_s'] if onset else None)
    results.update(varied_speed([r for r in motion if r['wall_s'] <= cancel['wall_s']]))
    confirm = next((r for r in data['status'] if cancel['wall_s'] <= r['wall_s'] <= end['wall_s']
                    and r['status']['wall'] >= cancel['wall_s']
                    and r['status']['phase']=='idle' and r['status']['reason']=='cancel'
                    and not r['status']['source'] and not r['status']['latch']),None)
    if confirm:
        point = confirm['status']
        events['supervisor_stop_confirmed'] = dict(event='supervisor_stop_confirmed',
                                                   wall_s=point['wall'], sim_s=point['sim'])
    results['supervisor_stop_confirmed'] = bool(confirm)
    if not joints:
        return results
    parsed_joints = [dict(wall=r['wall_s'], sim=r['sim_s'],
                         values=dict(names=sorted(LEG_NAMES),
                                     position=[r['position'][j] for j in sorted(LEG_NAMES)],
                                     velocity=[r['velocity'][j] for j in sorted(LEG_NAMES)]))
                     for r in joints]
    capture = SimpleNamespace(body=[physical(r) for r in [anchor]+motion], joints=parsed_joints,
                              statuses=[dict(wall=r['status']['wall'], sim=r['status']['sim'],
                                             values=r['status']) for r in data['status']])
    stop = stop_check(capture,event_point(cancel),event_point(end),physical(anchor))
    results.update(stop)
    if stop['confirmed']:
        point = dict(event='physical_stationarity',wall_s=cancel['wall_s']+stop['stop_wall_s'],
                     sim_s=cancel['sim_s']+stop['stop_sim_s'])
        events[point['event']] = point
    targets = standing_targets()
    tail = joints[-1]
    results['final_joint_target_error_rad'] = max(abs(tail['position'][j]-targets[j]) for j in LEG_NAMES)
    results['final_joint_speed_rad_s'] = max(map(abs,tail['velocity'].values()))
    results['standing_confirmed'] = (bool(confirm) and stop['confirmed']
                                     and results['final_joint_target_error_rad'] < .10
                                     and results['final_joint_speed_rad_s'] < .10)
    results['joint_peak_speed_during_stop_rad_s'] = {
        j:max(abs(r['velocity'][j]) for r in joints) for j in sorted(LEG_NAMES)}
    return results


def aligned_odometry(data, events, max_pair_gap=.20):
    start = events.get('command_start')
    end = events.get('observation_end')
    if not start or not end:
        return []
    actual = data['ground_truth']
    estimated = data['raw_odometry']
    for stream in (actual,estimated):
        if (len(set((r['frame'],r['child_frame']) for r in stream))!=1
                or any(b['stamp_sim_s']<a['stamp_sim_s'] for a,b in zip(stream,stream[1:]))):
            return []
    raw = {r['stamp_sim_s']:r for r in estimated}
    ticks = sorted(raw)
    keys = ('x_m','y_m','yaw_rad')+VELOCITY
    aligned = []
    anchors = None
    for g in actual:
        t = g['stamp_sim_s']
        if not start['sim_s'] <= t <= end['sim_s']:
            continue
        index = bisect_left(ticks,t)
        if index<len(ticks) and ticks[index]==t:
            estimate = dict(raw[t])
        elif 0<index<len(ticks) and ticks[index]-ticks[index-1]<=max_pair_gap:
            a,b = ticks[index-1:index+1]
            fraction = (t-a)/(b-a)
            estimate = {k:raw[a][k]+fraction*(wrap(raw[b][k]-raw[a][k])
                        if k=='yaw_rad' else raw[b][k]-raw[a][k]) for k in keys}
        else:
            continue
        if anchors is None:
            anchors = g, estimate
        ag,ae = anchors
        theta = wrap(ag['yaw_rad']-ae['yaw_rad'])
        dx,dy = estimate['x_m']-ae['x_m'], estimate['y_m']-ae['y_m']
        rx, ry = local_xy(dx, dy, -theta)
        ex, ey = ag['x_m']+rx, ag['y_m']+ry
        aligned.append(dict(stamp_sim_s=t, actual_x_m=g['x_m'],actual_y_m=g['y_m'],
                            estimated_x_m=ex,estimated_y_m=ey,
                            position_error_m=math.hypot(ex-g['x_m'],ey-g['y_m']),
                            yaw_error_rad=wrap(estimate['yaw_rad']+theta-g['yaw_rad']),
                            **{'estimated_'+k:estimate[k] for k in VELOCITY}))
    return aligned


def parser():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('motion',choices=('forward','backward','sideways','turn'))
    cli.add_argument('--duration',type=float,default=1.4,help='Simulation seconds, between 0.1 and 2.0')
    cli.add_argument('--speed',type=float,help='Magnitude in m/s, or rad/s for a turn')
    cli.add_argument('--output',type=Path,default=Path.home()/'jethexa_experiments')
    cli.add_argument('--plot-python',default='/usr/bin/python2',
                     help='Interpreter with Matplotlib installed')
    return cli


def main():
    cli = parser()
    options = cli.parse_args()
    if not .1<=options.duration<=2.0:
        cli.error('Duration must be between 0.1 and 2.0 simulation seconds')
    axis = {'sideways':'lateral','turn':'rotate'}.get(options.motion,options.motion)
    maximum = .18 if axis=='rotate' else .04
    speed = options.speed if options.speed is not None else maximum
    if not 0 < speed <= maximum:
        cli.error('Speed magnitude must be greater than 0 and no more than {}'.format(maximum))
    vector = tuple(math.copysign(speed,v) if v else 0.0 for v in VECTORS[axis])
    subprocess.run([options.plot_python,'-c','import matplotlib'],check=True,timeout=10)
    world = require_simulation()
    thresholds = {name:rospy.get_param('/jethexa_controller/'+name) for name in
                  ('max_linear','max_angular','feedback_timeout_wall','command_timeout')}
    permitted = thresholds['max_angular' if axis=='rotate' else 'max_linear']
    if speed>permitted or thresholds['feedback_timeout_wall']!=.75 or thresholds['command_timeout']!=.5:
        raise RuntimeError('Active supervisor limits do not match this request or expected safety thresholds')
    rospy.init_node('monitor_experiment',anonymous=True,disable_signals=True)
    directory = options.output / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'-'+options.motion)
    directory.mkdir(parents=True,exist_ok=False)
    recorder = Recorder()
    publisher = rospy.Publisher(MANUAL,TwistStamped,queue_size=1,tcp_nodelay=True)
    print('Recording {}'.format(directory),flush=True)
    wall,cpu = time.monotonic(),time.process_time()
    failure = None
    try:
        drive(options,recorder,publisher,vector,.75)
    except (Exception, KeyboardInterrupt) as error:
        failure = str(error) or type(error).__name__
        recorder.event('experiment_interrupted',message=failure)
    finally:
        try:
            if recorder.latest('events') and recorder.rows['commands']:
                observe_stop(recorder)
        except (Exception, KeyboardInterrupt) as error:
            failure = failure or str(error) or type(error).__name__
            recorder.event('observation_interrupted',message=failure)
        data = recorder.close()
        publisher.unregister()
    wall_elapsed,cpu_elapsed = time.monotonic()-wall,time.process_time()-cpu
    overhead = dict(recording_wall_s=wall_elapsed, recording_process_cpu_s=cpu_elapsed,
                    recording_cpu_pct_one_core=100*cpu_elapsed/wall_elapsed,
                    recording_peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    events = {r['event']:r for r in data['events']}
    export_raw(directory,data)
    distance = []
    results = analyze(data,events,.75,distance)
    csv_rows(directory,'distance',TIMES+('cumulative_distance_m',),distance)
    original_events = {row['event'] for row in data['events']}
    csv_rows(directory,'derived_events',('event',)+TIMES,
             (row for name,row in events.items() if name not in original_events))
    aligned = aligned_odometry(data,events)
    if aligned:
        csv_rows(directory,'odometry_comparison',tuple(aligned[0]),aligned)
        results.update(odometry_matched_samples=len(aligned),
                       peak_position_error_m=max(r['position_error_m'] for r in aligned),
                       peak_absolute_yaw_error_rad=max(abs(r['yaw_error_rad']) for r in aligned),
                       final_position_error_m=aligned[-1]['position_error_m'],
                       final_yaw_error_rad=aligned[-1]['yaw_error_rad'])
    unhealthy = [r['status'] for r in data['status'] if r['status']['latch']
                 or r['status']['reason'] in ('timeout','stop_timeout','feedback_fault')]
    confirmed = results.get('standing_confirmed')
    passed = (confirmed and 'physical_movement_start' in events and not unhealthy and not failure
              and events.get('cancellation_response',{}).get('success'))
    verdict = 'PASS' if passed else ('FAIL' if failure or unhealthy or confirmed is False else 'INCONCLUSIVE')
    summary = dict(configuration=dict(motion=options.motion, duration_sim_s=options.duration,
                recorded_utc=datetime.now(timezone.utc).isoformat(),
                command=dict(zip(VELOCITY,vector)), thresholds=thresholds, models=world,
                ros_master=os.environ['ROS_MASTER_URI'],topics=TOPICS,command_topic=MANUAL,
                node=rospy.get_name(),plot_interpreter=options.plot_python),
                verdict=verdict, failure=failure, results=results, events=events,
                faults=unhealthy, overhead=overhead)
    report = directory/'report.json'
    report.write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
    plot_start = time.monotonic()
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    try:
        subprocess.run([options.plot_python,str(Path(__file__).with_name('experiment_plots.py')),
                        str(directory)],check=True,timeout=90)
    except (OSError, subprocess.SubprocessError) as error:
        summary['plot_error'] = str(error)
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    overhead.update(plot_wall_s=time.monotonic()-plot_start,
                    plot_cpu_s=(after.ru_utime+after.ru_stime)-(before.ru_utime+before.ru_stime),
                    child_peak_rss_kib=after.ru_maxrss)
    report.write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
    print('{} | {}'.format(verdict,directory))
    for key, label in (('total_distance_m','Distance (m)'),('response_sim_s','Response (sim s)'),
                       ('stop_sim_s','Stop (sim s)'),('stop_path_m','Stop distance (m)'),
                       ('peak_position_error_m','Peak odometry position error (m)')):
        value = results.get(key)
        print('{}  {}'.format(label,'unavailable' if value is None else '{:.4f}'.format(value)))
    if failure or summary.get('plot_error'):
        print(failure or summary['plot_error'])
    return 0 if passed and not summary.get('plot_error') else 1


if __name__=='__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, KeyError, OSError, subprocess.SubprocessError, rospy.ROSException) as error:
        print('Experiment not started: {}'.format(error))
        raise SystemExit(2)
