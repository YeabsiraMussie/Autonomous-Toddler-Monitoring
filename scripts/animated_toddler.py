#!/usr/bin/env python3
"""Seeded, simulation-time visual actor controller for the disarmed demo."""
import json
import math
from pathlib import Path
import random
import threading
import time
from xml.etree import ElementTree as ET

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse
from toddler_sim.msg import ActorFrame

ACTOR = 'phase9a3_animated_child'
RADIUS = .32  # Covers the seated forward shoe and clothing, in any heading.


def validate_route(points, edges, room):
    """Conservatively sample complete edges against expanded furniture AABBs."""
    furniture = []
    for link in ET.parse(room).findall('./model/link'):
        for collision in link.findall('collision'):
            if collision.get('name') in ('slab', 'landing', 'ceiling'):
                continue
            x, y, z, roll, pitch, yaw = map(float, collision.findtext('pose').split())
            if roll or pitch or yaw:
                raise ValueError('Clearance audit expects axis-aligned room proxies')
            geometry = collision.find('geometry')
            if geometry.find('box') is not None:
                w, d, h = map(float, geometry.findtext('box/size').split())
                dx, dy, dz = w / 2, d / 2, h / 2
            elif geometry.find('cylinder') is not None:
                dx = dy = float(geometry.findtext('cylinder/radius'))
                dz = float(geometry.findtext('cylinder/length')) / 2
            elif geometry.find('sphere') is not None:
                dx = dy = dz = float(geometry.findtext('sphere/radius'))
            else:
                raise ValueError('Unknown room collision geometry: ' + collision.get('name'))
            if z - dz < .95:
                furniture.append((collision.get('name'), x, y, dx, dy))

    for a, b in edges:
        p, q = points[a], points[b]
        steps = math.ceil(math.hypot(q[0] - p[0], q[1] - p[1]) / .01)
        margin = RADIUS + .005
        for i in range(steps + 1):
            x, y = (u + (v - u) * i / steps for u, v in zip(p, q))
            if abs(x) > 2.5 - margin or abs(y) > 2.0 - margin:
                raise ValueError('Actor route crosses wall inset')
            for name, ox, oy, dx, dy in furniture:
                gap = math.hypot(max(0, abs(x - ox) - dx), max(0, abs(y - oy) - dy))
                if gap < margin:
                    raise ValueError('Actor route %d–%d is too close to %s (%.3f m)' % (a, b, name, gap))


class Behaviour:
    def __init__(self, manifest, seed, standing, sitting, probability):
        if not (0 <= probability <= 1 and 0 < standing[0] <= standing[1] <= 120
                and 0 < sitting[0] <= sitting[1] <= 120):
            raise ValueError('Invalid actor dwell ranges or sit probability')
        route = manifest['routes']
        self.points = route['waypoints']
        self.initial = route['initial']
        self.neighbors = [[] for _ in self.points]
        for a, b in route['connections']:
            self.neighbors[a].append(b)
            self.neighbors[b].append(a)
        self.clips = manifest['clips']
        self.seed = seed
        self.standing = standing
        self.sitting = sitting
        self.probability = probability
        self.reset()

    def reset(self):
        self.rng = random.Random(self.seed)
        self.at = self.goal = self.initial
        self.x, self.y = self.points[self.at]
        self.yaw = self.turn = 0.
        self.can_sit = False
        self.stand()

    def enter(self, state, clip, duration=None):
        self.state, self.clip, self.elapsed = state, clip, 0.
        self.duration = self.clips[clip][1] if duration is None else duration

    def stand(self):
        self.enter('STANDING_IDLE', 'idle', self.rng.uniform(*self.standing))

    def finish_state(self):
        if self.state == 'STANDING_IDLE':
            if self.can_sit and self.rng.random() < self.probability:
                self.can_sit = False
                self.enter('SITTING_DOWN', 'sit_down')
                return
            self.goal = self.rng.choice(sorted(self.neighbors[self.at]))
            x, y = self.points[self.goal]
            self.from_yaw = self.yaw
            delta = math.atan2(y - self.y, x - self.x) - self.yaw
            self.turn = math.atan2(math.sin(delta), math.cos(delta))
            if abs(self.turn) >= math.radians(7.5):
                deg = int(math.copysign(15 * round(abs(math.degrees(self.turn)) / 15), self.turn))
                self.enter('TURNING', 'turn_%d' % deg)
                return
            self.walk()
        elif self.state == 'TURNING':
            self.walk()
        elif self.state == 'WALKING':
            self.at = self.goal
            self.can_sit = True
            self.stand()
        elif self.state == 'SITTING_DOWN':
            self.enter('SITTING_IDLE', 'sit_idle', self.rng.uniform(*self.sitting))
        elif self.state == 'SITTING_IDLE':
            self.enter('STANDING_UP', 'stand_up')
        else:
            self.stand()

    def walk(self):
        self.yaw = self.from_yaw + self.turn
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        self.enter('WALKING', 'walk_%d_%d' % tuple(sorted((self.at, self.goal))))

    def advance(self, dt):
        self.elapsed = min(self.elapsed + dt, self.duration)
        u = self.elapsed / self.duration
        # Must match the baked root trajectory or planted feet will slide.
        progress = u - .035 * math.sin(2 * math.pi * u)
        if self.state == 'TURNING':
            self.yaw = self.from_yaw + progress * self.turn
        elif self.state == 'WALKING':
            a, b = self.points[self.at], self.points[self.goal]
            self.x, self.y = (start + (end - start) * progress for start, end in zip(a, b))
        if self.elapsed >= self.duration:
            self.finish_state()

    def frame(self):
        start, length = self.clips[self.clip]
        # Scale idle to finish at the same neutral pose used by the walk and turn.
        return ActorFrame(self.x, self.y, self.yaw, start + length * self.elapsed / self.duration)


def spawn_actor(asset, behaviour):
    sdf = ET.Element('sdf', version='1.6')
    actor = ET.SubElement(sdf, 'actor', name=ACTOR)
    ET.SubElement(actor, 'pose').text = '%f %f 0 0 0 0' % (behaviour.x, behaviour.y)
    skin = ET.SubElement(actor, 'skin')
    anim = ET.SubElement(actor, 'animation', name='toddler')
    for element in (skin, anim):
        ET.SubElement(element, 'filename').text = str(asset / 'mina.dae')
        ET.SubElement(element, 'scale').text = '1'
    ET.SubElement(anim, 'interpolate_x').text = 'false'
    ET.SubElement(ET.SubElement(actor, 'script'), 'auto_start').text = 'false'
    pose = Pose()
    pose.orientation.w = 1
    rospy.wait_for_service('/gazebo/spawn_sdf_model', timeout=45)
    spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
    response = spawn(ACTOR, ET.tostring(sdf, encoding='unicode'), '', pose, 'world')
    if not response.success:
        raise RuntimeError(response.status_message)


def main():
    rospy.init_node('animated_toddler')
    if not rospy.get_param('/phase9a/jethexa_disarmed', False):
        raise RuntimeError('Animated toddler requires disarmed visual mode')
    asset = Path(rospy.get_param('~asset_dir'))
    manifest = json.loads((asset / 'clips.json').read_text())
    route = manifest['routes']
    validate_route(route['waypoints'], route['connections'], rospy.get_param('~room'))
    behaviour = Behaviour(manifest, rospy.get_param('~seed'),
                          (rospy.get_param('~standing_min'), rospy.get_param('~standing_max')),
                          (rospy.get_param('~sitting_min'), rospy.get_param('~sitting_max')),
                          rospy.get_param('~sit_probability'))
    stream = rospy.Publisher('/phase9a3/internal/actor_frame', ActorFrame, queue_size=1, latch=True)
    status = rospy.Publisher('/phase9a3/toddler_state', String, queue_size=4, latch=True)
    deadline = time.monotonic() + 15.
    while not stream.get_num_connections():
        if time.monotonic() >= deadline or rospy.is_shutdown():
            raise RuntimeError('Gazebo actor animation driver did not subscribe')
        time.sleep(.05)
    # Let the baseline robot and its controllers finish factory insertion first.
    rospy.wait_for_message('/jethexa/joint_states', JointState, timeout=45)
    spawn_actor(asset, behaviour)
    lock = threading.Lock()
    enabled, reset_pending = rospy.get_param('~automatic'), False

    def movement(request):
        nonlocal enabled
        with lock:
            enabled = request.data
        return SetBoolResponse(True, 'Visual actor ' + ('resumed' if enabled else 'paused'))

    def reset(_request):
        nonlocal reset_pending
        with lock:
            reset_pending = True
        return TriggerResponse(True, 'Seeded actor reset queued')

    movement_service = rospy.Service('/phase9a2/toddler_movement', SetBool, movement)
    reset_service = rospy.Service('/phase9a3/reset_toddler', Trigger, reset)
    previous = rospy.get_time()
    last_state = None
    last_frame = None
    while not rospy.is_shutdown():
        time.sleep(.01)
        now = rospy.get_time()
        dt = now - previous
        if dt >= 0 and dt < 1 / 31 and last_frame is not None and not reset_pending:
            continue
        previous = now
        with lock:
            if dt < 0 or reset_pending:
                behaviour.reset()
                reset_pending = False
                last_frame = None
            elif enabled and 0 < dt <= .25:
                behaviour.advance(dt)
            state = (behaviour.state, enabled, behaviour.at, behaviour.goal)
        frame = behaviour.frame()
        if frame != last_frame:
            stream.publish(frame)
            last_frame = frame
        if state != last_state:
            status.publish(json.dumps(dict(state=state[0], enabled=state[1], waypoint=state[2],
                                           goal=state[3], sim_time=now)))
            last_state = state


if __name__ == '__main__':
    main()
