#!/usr/bin/env python3
"""Read-only integration health and a loopback synthetic demonstration console."""
from collections import Counter, deque
import csv
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import math
import os
from pathlib import Path
import socket
import threading
import time
import uuid
import xmlrpc.client

from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseActionGoal
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import rospy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header, String
from toddler_sim.msg import (CaregiverEvent, CaregiverSnapshot, InteractionRequest, MonitoringEvent,
                             RecognizedSpeech, SpeechFile, SpeechPlayback, TargetObservation)


REFERENCE = ('virtual', 'cv', 'stationary')
VALIDATED = '/phase6/reference/validated_cmd_vel'
ACTUAL = ('/motion/manual/cmd_vel', '/motion/navigation/cmd_vel', '/motion/following/cmd_vel')
AUDIO_NODES = {'/hri_asr', '/hri_tts', '/hri_manager', '/hri_recorder'}


def finite_xy(point):
    return [point.x, point.y] if math.isfinite(point.x) and math.isfinite(point.y) else None


def pose_data(message):
    covariance = message.pose.covariance
    sigmas = [float(v) if math.isfinite(v) else None
              for v in (covariance[0], covariance[7], covariance[35])]
    return dict(xy=finite_xy(message.pose.pose.position), frame=message.header.frame_id, covariance_diagonal=sigmas)


def target_data(message):
    confidence = message.confidence if math.isfinite(message.confidence) else None
    return dict(id=message.target_id, visible=message.visible, synthetic=message.synthetic,
                confidence=confidence, has_metric_position=message.has_metric_position,
                xy=finite_xy(message.metric_position.point) if message.has_metric_position else None)


def ros_json(message):
    return json.loads(message.data)


class Console:
    def __init__(self):
        self.mode = rospy.get_param('/phase9a/mode')
        self.out = Path(rospy.get_param('~output'))
        self.out.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.data, self.stamps, self.resources = {}, {}, {}
        self.counters = Counter()
        self.timeline = deque(maxlen=25)
        self.ready = self.isolated = False
        self.health = {}
        self.last_cpu = {}
        self.clock_ticks = os.sysconf('SC_CLK_TCK')
        self.snapshot = rospy.Publisher('/phase9a/status', String, queue_size=2, latch=True)
        self.delivery = rospy.Publisher('/phase9a/caregiver', CaregiverSnapshot, queue_size=30)
        self.controls = {
            'target': 'target', 'move': 'target', 'hide': 'target', 'hazard': 'hazard',
            'clear': 'hazard', 'risk': 'event', 'hello': 'audio', 'song': 'speech',
        }
        if self.mode not in ('virtual', 'stationary'):
            self.controls = {name: kind for name, kind in self.controls.items() if name in ('risk', 'hello', 'song')}
        self.inputs = {
            'target': rospy.Publisher('/phase7/synthetic/target_control', String, queue_size=2),
            'hazard': rospy.Publisher('/phase6/synthetic/hazard_inhibit', Bool, queue_size=2),
            'event': rospy.Publisher('/phase9a/perception/event', MonitoringEvent, queue_size=4),
            'audio': rospy.Publisher('/hri/audio_file', SpeechFile, queue_size=2),
            'speech': rospy.Publisher('/hri/speech', RecognizedSpeech, queue_size=2),
        }
        sources = [
            ('/phase7/status', String, 'following', ros_json),
            ('/phase6/validation/status', String, 'guard', ros_json),
            ('/phase9a/perception/status', String, 'adapter', ros_json),
            ('/phase7/target', TargetObservation, 'target', target_data),
            ('/phase6/reference/pose' if self.mode in REFERENCE else '/amcl_pose',
             PoseWithCovarianceStamped, 'pose', pose_data),
            ('/phase6/obstacle_scan', LaserScan, 'scan', lambda m: dict(rays=len(m.ranges))),
            ('/map', OccupancyGrid, 'map', lambda m: dict(resolution=m.info.resolution)),
            ('/motion/status', String, 'motion', ros_json),
            ('/move_base/NavfnROS/plan', NavPath, 'path',
             lambda m: [p for p in (finite_xy(v.pose.position) for v in m.poses[::max(1, len(m.poses)//120)]) if p]),
            ('/move_base/goal', MoveBaseActionGoal, 'goal',
             lambda m: dict(id=m.goal_id.id, xy=finite_xy(m.goal.target_pose.pose.position))),
            ('/hri/asr/status', String, 'asr', ros_json),
            ('/hri/speech', RecognizedSpeech, 'speech', lambda m: dict(text=m.text, confidence=m.confidence)),
            ('/hri/request', InteractionRequest, 'response', lambda m: dict(key=m.response_key, text=m.text)),
            ('/hri/playback', SpeechPlayback, 'playback', lambda m: dict(outcome=m.outcome, mode=m.mode, file=m.wav_path)),
            ('/phase6/synthetic/hazard_inhibit', Bool, 'hazard', lambda m: m.data),
        ]
        self.subs = [rospy.Subscriber(topic, cls, self.observe, (key, convert), queue_size=2)
                     for topic, cls, key, convert in sources]
        self.subs.append(rospy.Subscriber('/hri/caregiver', CaregiverEvent, self.caregiver, queue_size=30))
        if rospy.get_param('~dashboard'):
            page = Path(rospy.get_param('~package_root')) / 'dashboard/index.html'
            self.http = HTTPServer(('127.0.0.1', int(rospy.get_param('~port'))), Handler)
            self.http.console = self
            self.http.page = page.read_bytes()
            threading.Thread(target=self.http.serve_forever, daemon=True).start()
            rospy.on_shutdown(self.http.shutdown)

    def observe(self, message, args):
        key, convert = args
        try:
            value = convert(message)
            json.dumps(value, allow_nan=False)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.counters[key] += 1
            self.stamps[key] = time.monotonic()
            if key in ('adapter', 'speech', 'response', 'playback', 'hazard'):
                self.add_event(key, value)
            self.data[key] = value

    def add_event(self, key, value):
        self.timeline.append(dict(time=round(rospy.get_time(), 3), event=key, value=value))

    def caregiver(self, msg):
        with self.lock:
            following = self.data.get('following', {})
            guard = self.data.get('guard', {})
            record = CaregiverSnapshot(header=Header(stamp=rospy.Time.now()), event=msg,
                operating_mode=self.mode, target_status=following.get('state', 'unknown'),
                hazard_status='inhibited' if self.data.get('hazard', False) else 'clear_or_unobserved',
                navigation_status=guard.get('reason', 'unobserved'),
                integration_ready=self.ready, lifecycle='received_by_local_monitor')
            value = dict(id=msg.id, event=msg.event_type, severity=msg.severity,
                         confidence=msg.confidence, response=msg.response_key, outcome=msg.playback_outcome,
                         synthetic=msg.synthetic, acknowledged=msg.acknowledged,
                         lifecycle=record.lifecycle, target_status=record.target_status,
                         hazard_status=record.hazard_status, navigation_status=record.navigation_status,
                         integration_ready=record.integration_ready, stamp=record.header.stamp.to_sec())
            self.data['caregiver'] = value
            self.add_event('caregiver', value)
            self.delivery.publish(record)
        with (self.out / 'caregiver-phase9a.jsonl').open('a') as stream:
            stream.write(json.dumps(value) + '\n')

    def inject(self, action):
        kind = self.controls.get(action)
        if not kind:
            raise ValueError('Control is unavailable in this mode')
        header = Header(stamp=rospy.Time.now())
        ident = 'phase9a-demo-' + uuid.uuid4().hex
        if kind == 'target':
            pose = self.data.get('pose', {}).get('xy')
            if not pose:
                raise ValueError('Wait for reference localization')
            if action == 'hide':
                value = dict(visible=False, vx=0., vy=0.)
            elif action == 'move':
                value = dict(vx=.14, vy=0., visible=True)
            else:
                value = dict(x=pose[0]+1., y=pose[1], vx=0., vy=0., visible=True)
            message = String(data=json.dumps(value))
        elif kind == 'hazard':
            message = Bool(data=action == 'hazard')
        elif kind == 'event':
            message = MonitoringEvent(header=header, id=ident, event_type='risky_action',
                                      severity=2, confidence=.99, synthetic=True)
        elif kind == 'audio':
            message = SpeechFile(header=header, id=ident, filename='demo-hello.wav', synthetic=True)
        else:
            message = RecognizedSpeech(header=header, id=ident, source='phase9a_synthetic_text',
                                       text='sing a song', confidence=.99, synthetic=True)
        publisher = self.inputs[kind]
        if not publisher.get_num_connections():
            raise ValueError('No consumer is ready for this control')
        publisher.publish(message)

    def inspect(self):
        pub, sub, services = rospy.get_master().getSystemState()[2]
        pub, sub = dict(pub), dict(sub)
        nodes = {name for topic in (pub, sub) for names in topic.values() for name in names}
        expected = set(AUDIO_NODES) | {'/phase9a_adapter'}
        if self.mode in REFERENCE:
            expected.update(('/map_server', '/move_base', '/navigation_guard', '/following', '/navigation_reference'))
        if self.mode == 'visualization':
            expected.update(('/gazebo', '/amcl', '/jethexa_controller'))
        missing = sorted(expected - nodes)
        validated = set(sub.get(VALIDATED, []))
        authorized_publishers = {node for channel in ACTUAL for node in pub.get(channel, [])}
        audited = validated - {'/phase9a_trial', '/hri_trial'}
        mode_isolated = (audited == {'/navigation_reference'} and '/jethexa_controller' not in nodes
                         if self.mode in REFERENCE else not audited)
        resources = {}
        sample_time = time.monotonic()
        for node in sorted((expected | {'/phase9a_console'}) & nodes):
            try:
                uri = rospy.get_master().lookupNode(node)[2]
                pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())[2]
                base = Path('/proc') / str(pid)
                stat = (base/'stat').read_text().rsplit(')', 1)[1].split()
                cpu = (int(stat[11]) + int(stat[12])) / self.clock_ticks
                previous = self.last_cpu.get(node)
                rss = next(int(line.split()[1]) for line in (base/'status').read_text().splitlines()
                           if line.startswith('VmRSS:'))
                usage = (100 * (cpu-previous[1]) / (sample_time-previous[0])
                         if previous and previous[2] == pid else None)
                self.last_cpu[node] = (sample_time, cpu, pid)
                resources[node] = dict(cpu_percent_one_core=usage, rss_kib=rss)
            except (OSError, ValueError, StopIteration, xmlrpc.client.Error):
                continue
        with self.lock:
            self.isolated = mode_isolated and not authorized_publishers
            now = time.monotonic()
            ages = {key: round(now - stamp, 3) for key, stamp in self.stamps.items()}
            required = ('pose', 'scan', 'following', 'guard') if self.mode in REFERENCE else ()
            if self.mode == 'visualization':
                required = ('pose', 'scan')
            stand = self.data.get('motion', {})
            idle = self.mode != 'visualization' or (stand.get('phase') == 'idle'
                                                     and not stand.get('source') and not stand.get('latch'))
            self.ready = self.isolated and idle and not missing and all(
                ages.get(key, float('inf')) < 1.0 for key in required)
            self.health = dict(missing_nodes=missing, age_wall_s=ages, samples=dict(self.counters),
                               resources=resources, validated_subscribers=sorted(validated),
                               actual_command_publishers=sorted(authorized_publishers), motion=stand,
                               hazard=self.data.get('hazard', False), asr=self.data.get('asr'),
                               last_playback=self.data.get('playback'))

    def state(self):
        with self.lock:
            return dict(mode=self.mode, ready=self.ready, isolated=self.isolated,
                        synthetic=True, controls=sorted(self.controls), data=dict(self.data),
                        health=self.health, timeline=list(self.timeline))

    def run(self):
        with (self.out / 'system-resources.csv').open('x') as stream:
            csv_out = csv.writer(stream, lineterminator='\n')
            csv_out.writerow(('wall_monotonic_s', 'ros_s', 'node', 'cpu_percent_one_core', 'rss_kib'))
            while not rospy.is_shutdown():
                try:
                    self.inspect()
                except (OSError, xmlrpc.client.Error):
                    with self.lock:
                        self.ready = self.isolated = False
                        self.health = dict(error='ros_graph_unavailable')
                state = self.state()
                wall, sim = time.monotonic(), rospy.get_time()
                for node, measurement in state['health'].get('resources', {}).items():
                    csv_out.writerow((wall, sim, node, measurement['cpu_percent_one_core'], measurement['rss_kib']))
                stream.flush()
                self.snapshot.publish(String(data=json.dumps(state)))
                time.sleep(1.)


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(2.)

    def respond(self, code, kind, content):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(content)

    def log_message(self, *_):
        pass

    def do_GET(self):
        if self.path == '/':
            initial = json.dumps(self.server.console.state()).replace('<', '\\u003c').encode()
            self.respond(200, 'text/html; charset=utf-8',
                         self.server.page.replace(b'__PHASE9A_INITIAL__', initial))
        elif self.path == '/state':
            self.respond(200, 'application/json', json.dumps(self.server.console.state()).encode())
        else:
            self.respond(404, 'text/plain', b'Not found')

    def do_POST(self):
        origin = self.headers.get('Origin', '')
        allowed = 'http://127.0.0.1:{}'.format(self.server.server_port)
        if self.path != '/inject' or origin != allowed or self.headers.get('Host') != allowed[7:]:
            self.respond(403, 'text/plain', b'Use the local dashboard origin')
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 256 or self.headers.get('Content-Type') != 'application/json':
                raise ValueError('Invalid request')
            value = json.loads(self.rfile.read(length))
            if not isinstance(value, dict) or set(value) != {'action'} or not isinstance(value['action'], str):
                raise ValueError('Expected a synthetic control name')
            self.server.console.inject(value['action'])
        except (ValueError, OSError) as exc:
            self.respond(400, 'text/plain', str(exc).encode())
            return
        self.respond(200, 'text/plain', b'Synthetic input submitted')


if __name__ == '__main__':
    socket.setdefaulttimeout(2.)
    rospy.init_node('phase9a_console')
    Console().run()
