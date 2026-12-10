#!/usr/bin/env python3
"""Stationary navigation presentation. Only the visual proxy receives model states."""
import json
import math
import threading
import time

import rospy
import yaml
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav_msgs.srv import GetPlan
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, SetBoolResponse, Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from interactive_visuals import CHILD, child_model, pose
from navigation_guard import planar
from qualification_metrics import compose_pose
from swept_path import Grid, validate

# Simulation seconds, world coordinates. Linear segments preserve the room
# and stay in the central open area, clear of the southern doorway.
KEYFRAMES = ((0., .25, .30), (8., .25, .30), (17., .38, .72),
             (32., .38, .72), (40., -.02, .64), (47., -.02, .64))
PLAN_TIMES = (18., 41.)
SEPARATION = 1.0


def stamped(x, y, yaw):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.header.stamp = rospy.Time.now()
    message.pose = pose(x, y, yaw)
    return message


def sample(elapsed):
    for a, b in zip(KEYFRAMES, KEYFRAMES[1:]):
        if elapsed <= b[0]:
            f = (elapsed - a[0]) / (b[0] - a[0])
            yaw = math.atan2(b[2]-a[2], b[1]-a[1]) if a[1:] != b[1:] else None
            return a[1]+f*(b[1]-a[1]), a[2]+f*(b[2]-a[2]), yaw
    return KEYFRAMES[-1][1], KEYFRAMES[-1][2], None


class Demo:
    def __init__(self):
        if not rospy.get_param('/phase9a/jethexa_disarmed', False):
            raise RuntimeError('Presentation requires disarmed JetHexa')
        self.lock = threading.RLock()
        self.data = {}
        topics = (('pose', '/amcl_pose', PoseWithCovarianceStamped),
                  ('map', '/map', OccupancyGrid),
                  ('global', '/move_base/global_costmap/costmap', OccupancyGrid),
                  ('local', '/move_base/local_costmap/costmap', OccupancyGrid),
                  ('motion', '/motion/status', String),
                  ('models', '/gazebo/model_states', ModelStates))
        self.subscriptions = [rospy.Subscriber(topic, cls, self.receive, key, queue_size=1)
                              for key, topic, cls in topics]
        self.model = rospy.Publisher('/gazebo/set_model_state', ModelState, queue_size=1)
        self.path = rospy.Publisher('/presentation/candidate_path', Path, queue_size=1, latch=True)
        self.markers = rospy.Publisher('/presentation/markers', MarkerArray, queue_size=1, latch=True)
        self.state = rospy.Publisher('/presentation/state', String, queue_size=1, latch=True)
        self.running = False
        self.elapsed = 0.
        self.yaw = 0.
        self.next_plan = 0
        self.results = []
        self.registration = None

    def receive(self, message, key):
        self.data[key] = message

    def initialize(self):
        for service in ('/gazebo/spawn_sdf_model', '/request_nomotion_update', '/move_base/make_plan'):
            rospy.wait_for_service(service, 60)
        spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        result = spawn(CHILD, child_model().xml(), '', pose(*KEYFRAMES[0][1:]), 'world')
        if not result.success:
            raise RuntimeError(result.status_message)
        with open(rospy.get_param('/phase5/registration')) as stream:
            self.registration = yaml.safe_load(stream)['realistic']['nominal_world_to_map']
        x, y, yaw = compose_pose(self.registration, [float(v) for v in rospy.get_param('/phase5/spawn')])
        initial = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
        deadline = time.monotonic() + 60.
        while not (initial.get_num_connections() and self.healthy()):
            if rospy.is_shutdown() or time.monotonic() > deadline:
                raise RuntimeError('Timed out waiting for healthy standing and AMCL seed subscription')
            time.sleep(.1)
        seed = PoseWithCovarianceStamped()
        p = stamped(x, y, yaw)
        seed.header, seed.pose.pose = p.header, p.pose
        for i, std in ((0, .25), (7, .25), (35, .35)):
            seed.pose.covariance[i] = std**2
        initial.publish(seed)
        update = rospy.ServiceProxy('/request_nomotion_update', Empty)
        for _ in range(12):
            time.sleep(.25)
            update()
        initial.unregister()
        while not all(key in self.data for key in ('map', 'global', 'local', 'pose', 'models')):
            if rospy.is_shutdown() or time.monotonic() > deadline:
                raise RuntimeError('Timed out waiting for AMCL and both costmaps')
            time.sleep(.1)
        self.plan = rospy.ServiceProxy('/move_base/make_plan', GetPlan)
        self.services = [
            rospy.Service('/presentation/play', SetBool, self.play),
            rospy.Service('/presentation/reset', Trigger, self.reset),
        ]
        self.reset(None)
        rospy.loginfo('Presentation ready. JetHexa gait disabled.')

    def healthy(self):
        if 'motion' not in self.data:
            return False
        status = json.loads(self.data['motion'].data)
        return status['phase'] == 'idle' and not status['latch'] and not status['source']

    def play(self, request):
        with self.lock:
            if request.data and (not self.healthy() or self.elapsed >= KEYFRAMES[-1][0]):
                return SetBoolResponse(False, 'Requires idle supervisor and reset after completion')
            self.running = request.data
            self.publish_state()
            return SetBoolResponse(True, 'playing' if self.running else 'paused')

    def clear_path(self):
        path = Path()
        path.header.frame_id = 'map'
        self.path.publish(path)

    def reset(self, _request):
        with self.lock:
            self.running = False
            self.elapsed = self.yaw = 0.
            self.next_plan = 0
            self.results = []
            self.clear_path()
            self.place()
            self.publish_state()
        return TriggerResponse(True, 'Visual proxy reset. JetHexa remains disarmed.')

    def target(self):
        # Transform the observed Gazebo proxy pose through the same nominal
        # registration used for the approximate AMCL seed.
        models = self.data['models']
        index = models.name.index(CHILD)
        return compose_pose(self.registration, planar(models.pose[index]))

    def publish_state(self):
        self.state.publish(json.dumps(dict(elapsed_sim_s=round(self.elapsed, 2),
            playing=self.running, healthy_idle=self.healthy(), plans=self.results)))

    def place(self):
        x, y, yaw = sample(self.elapsed)
        if yaw is not None:
            self.yaw = yaw
        self.model.publish(ModelState(model_name=CHILD, pose=pose(x, y, self.yaw),
                                      reference_frame='world'))

    def annotate(self, target, start, goal=None):
        items = []
        for i, (label, xy, color) in enumerate([
                ('Synthetic target (Gazebo truth)', target[:2], (.65, .26, .025)),
                ('Observation goal', None if goal is None else goal[:2], (.02, .33, .42))]):
            for shape in (Marker.SPHERE, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id = 'map'
                m.id = i*10 + shape
                m.ns = 'presentation'
                if xy is None:
                    m.action = Marker.DELETE
                else:
                    m.type = shape
                    text = shape == Marker.TEXT_VIEW_FACING
                    m.pose.position = Point(xy[0], xy[1] + (.15 if text else 0), .32 if text else .12)
                    m.pose.orientation.w = 1.
                    m.color.r, m.color.g, m.color.b = color
                    m.color.a = 1.
                    m.scale.x = m.scale.y = .11
                    m.scale.z = .11 if shape == Marker.SPHERE else .10
                    m.text = label
                items.append(m)
        arrow = Marker()
        arrow.header.frame_id = 'map'
        arrow.ns, arrow.id, arrow.type = 'presentation', 30, Marker.ARROW
        arrow.pose.orientation.w = 1.
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .023, .075, .10
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1., .67, .19, .95
        dx, dy = target[0]-start[0], target[1]-start[1]
        distance = math.hypot(dx, dy)
        if distance > 0:
            arrow.points = [Point(start[0], start[1], .12),
                            Point(start[0]+.35*dx/distance, start[1]+.35*dy/distance, .12)]
        items.append(arrow)
        self.markers.publish(MarkerArray(items))

    def candidate(self, start, target):
        bearing = math.atan2(target[1]-start[1], target[0]-start[0])
        goal = [target[0]-SEPARATION*math.cos(bearing), target[1]-SEPARATION*math.sin(bearing), bearing]
        grids = []
        for key in ('map', 'global'):
            msg = self.data[key]
            cells = [n != 0 if key == 'map' else n < 0 or n >= 100 for n in msg.data]
            grids.append(Grid(cells, msg.info.width, msg.info.height, msg.info.resolution,
                              planar(msg.info.origin)[:2]))
        plan = self.plan(stamped(*start), stamped(*goal), 0.).plan
        route = [planar(p.pose) for p in plan.poses]
        clearance = validate([start] + route, grids) if route else None
        valid = bool(route and math.hypot(route[-1][0]-goal[0], route[-1][1]-goal[1]) < .08
                     and clearance is not None and clearance >= 0.
                     and min(math.hypot(q[0]-target[0], q[1]-target[1]) for q in route) >= .95)
        # Melodic move_base fills poses but leaves the enclosing Path
        # header empty. RViz transforms the enclosing header.
        if valid:
            plan.header.frame_id = 'map'
            plan.header.stamp = rospy.Time.now()
            self.path.publish(plan)
        else:
            self.clear_path()
        result = dict(sim_s=self.elapsed, start=start, target=target, proposed=goal,
                      points=len(route), clearance_m=clearance, displayed=valid)
        self.results.append(result)
        rospy.loginfo('Candidate plan: %s', json.dumps(result))

    def run(self):
        previous = rospy.get_time()
        while not rospy.is_shutdown():
            time.sleep(.05)
            now = rospy.get_time()
            dt, previous = now-previous, now
            with self.lock:
                if dt < 0:
                    self.reset(None)
                if not self.healthy():
                    self.running = False
                    self.clear_path()
                if self.running and 0 < dt < .5:
                    self.elapsed = min(KEYFRAMES[-1][0], self.elapsed+dt)
                    self.place()
                    self.running = self.elapsed < KEYFRAMES[-1][0]
                target = self.target()
                start = planar(self.data['pose'].pose.pose)
                if self.next_plan < len(PLAN_TIMES) and self.elapsed >= PLAN_TIMES[self.next_plan]:
                    try:
                        self.candidate(start, target)
                    except rospy.ServiceException as error:
                        self.clear_path()
                        rospy.logwarn('Candidate unavailable: %s', error)
                    self.next_plan += 1
                result = self.results[-1] if self.results else None
                self.annotate(target, start, result['proposed'] if result and result['displayed'] else None)
                self.publish_state()


if __name__ == '__main__':
    rospy.init_node('presentation')
    demo = Demo()
    demo.initialize()
    demo.run()
