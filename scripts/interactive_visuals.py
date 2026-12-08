#!/usr/bin/env python3
"""Gazebo-only decorative geometry and seeded visual waypoint movement."""
import math
import random
import time
from xml.etree import ElementTree as ET

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose
from std_srvs.srv import SetBool, SetBoolResponse


CHILD = 'phase9a2_visual_child'
TOYS = 'phase9a2_visual_toys'
SKIN = '0.72 0.46 0.29 1'
TEAL = '0.06 0.62 0.55 1'
BLUE = '0.16 0.28 0.78 1'
RED = '0.87 0.19 0.18 1'
YELLOW = '0.96 0.67 0.09 1'
INK = '0.08 0.07 0.10 1'
WHITE = '0.96 0.94 0.86 1'
BROWN = '0.56 0.32 0.17 1'


class VisualModel:
    def __init__(self, name):
        self.root = ET.Element('sdf', version='1.6')
        model = ET.SubElement(self.root, 'model', name=name)
        ET.SubElement(model, 'static').text = 'true'
        self.link = ET.SubElement(model, 'link', name='visuals')

    def add(self, shape, dimensions, position, color, rpy=(0, 0, 0)):
        visual = ET.SubElement(self.link, 'visual', name='part_{}'.format(len(self.link)))
        ET.SubElement(visual, 'pose').text = ' '.join(map(str, position + rpy))
        primitive = ET.SubElement(ET.SubElement(visual, 'geometry'), shape)
        for key, value in zip({'box': ('size',), 'sphere': ('radius',),
                               'cylinder': ('radius', 'length')}[shape], dimensions):
            ET.SubElement(primitive, key).text = str(value)
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'ambient').text = color
        ET.SubElement(material, 'diffuse').text = color

    def box(self, size, position, color, rpy=(0, 0, 0)):
        self.add('box', (' '.join(map(str, size)),), position, color, rpy)

    def sphere(self, radius, position, color):
        self.add('sphere', (radius,), position, color)

    def cylinder(self, radius, length, position, color, rpy=(0, 0, 0)):
        self.add('cylinder', (radius, length), position, color, rpy)

    def xml(self):
        return ET.tostring(self.root, encoding='unicode')


def child_model():
    model = VisualModel(CHILD)
    model.sphere(.117, (0, 0, .72), SKIN)
    model.sphere(.103, (-.024, 0, .748), BROWN)
    model.cylinder(.046, .09, (0, 0, .61), SKIN)
    model.box((.153, .212, .239), (0, 0, .484), TEAL)
    for side in (-1, 1):
        model.sphere(.012, (.106, .040 * side, .733), INK)
        model.sphere(.028, (0, .108 * side, .710), SKIN)
        model.cylinder(.045, .26, (0, .130 * side, .455), SKIN, (.20 * side, 0, 0))
        model.cylinder(.055, .108, (0, .115 * side, .536), TEAL)
        model.cylinder(.055, .32, (0, .061 * side, .198), BLUE)
        model.box((.142, .105, .043), (.025, .061 * side, .022), WHITE)
    return model


def toy_model():
    model = VisualModel(TOYS)
    for x, y, color in ((.40, -.34, RED), (.48, -.29, YELLOW), (.34, -.23, BLUE),
                        (.88, .22, TEAL), (.96, .18, RED)):
        model.box((.055, .055, .055), (x, y, .031), color, (0, 0, x))
    for x, y, color in ((.93, -.23, YELLOW), (1.04, .14, RED), (-.87, .74, BLUE)):
        model.sphere(.042, (x, y, .044), color)
    for x, y, z, color in ((.79, -.19, .018, BLUE), (-1.91, 1.82, .667, TEAL)):
        model.box((.122, .067, .032), (x, y, z), color)
        model.box((.050, .060, .032), (x - .011, y, z + .023), WHITE)
        for dx in (-.043, .043):
            for dy in (-.035, .035):
                model.cylinder(.017, .011, (x + dx, y + dy, z), INK, (math.pi / 2, 0, 0))
    for i, (radius, color) in enumerate(zip((.062, .051, .042, .032), (BLUE, TEAL, YELLOW, RED))):
        model.cylinder(radius, .024, (-.70, .68, .016 + i * .024), color)
    for x, y, z, color in ((-1.70, 1.81, .658, RED), (-1.67, 1.83, .675, YELLOW)):
        model.box((.115, .091, .016), (x, y, z), color, (0, 0, .24))
    x, y = -.68, .84
    model.sphere(.071, (x, y, .086), BROWN)
    model.sphere(.060, (x, y, .181), BROWN)
    for side in (-1, 1):
        model.sphere(.024, (x, y + side * .044, .226), BROWN)
        model.sphere(.033, (x + .029, y + side * .052, .033), BROWN)
        model.sphere(.007, (x + .053, y + side * .021, .193), INK)
    model.sphere(.029, (x + .050, y, .169), SKIN)
    return model


class Route:
    def __init__(self, points, edges, initial, speed, low, high, seed):
        # The interior rectangle is convex, so the complete straight edge stays
        # within the inset whenever both endpoints are within it.
        if not 4 <= len(points) <= 6 or not 0 <= initial < len(points):
            raise ValueError('Expected four to six waypoints and a valid initial index')
        if any(len(p) != 2 or not (-2.29 <= p[0] <= 2.29 and -1.79 <= p[1] <= 1.79)
               for p in points):
            raise ValueError('Waypoint violates the indoor wall and doorway inset')
        if not 0 < speed <= .6 or not 0 <= low <= high <= 30:
            raise ValueError('Invalid movement speed or pause range')
        self.neighbors = [set() for _ in points]
        for a, b in edges:
            if not (0 <= a < len(points) and 0 <= b < len(points)) or points[a] == points[b]:
                raise ValueError('Invalid edge')
            self.neighbors[a].add(b)
            self.neighbors[b].add(a)
        if not all(self.neighbors):
            raise ValueError('Every waypoint needs a connection')
        self.points, self.initial, self.speed = points, initial, speed
        self.low, self.high, self.seed = low, high, seed
        self.reset()

    def reset(self):
        self.random = random.Random(self.seed)
        self.at = self.goal = self.initial
        self.x, self.y = self.points[self.initial]
        self.yaw = 0.
        self.pause = self.random.uniform(self.low, self.high)

    def advance(self, dt):
        if self.at == self.goal:
            self.pause -= dt
            if self.pause > 0:
                return False
            self.goal = self.random.choice(sorted(self.neighbors[self.at]))
        x, y = self.points[self.goal]
        dx, dy = x - self.x, y - self.y
        self.yaw = math.atan2(dy, dx)
        length = math.hypot(dx, dy)
        distance = min(length, dt * self.speed)
        self.x += distance * math.cos(self.yaw)
        self.y += distance * math.sin(self.yaw)
        if distance == length:
            self.x, self.y = x, y
            self.at = self.goal
            self.pause = self.random.uniform(self.low, self.high)
        return True


def pose(x=0., y=0., yaw=0.):
    result = Pose()
    result.position.x, result.position.y = x, y
    result.orientation.z, result.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return result


def main():
    rospy.init_node('interactive_visuals')
    rospy.wait_for_service('/gazebo/spawn_sdf_model', timeout=30)
    spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)

    def add(name, model, initial_pose):
        result = spawn(name, model.xml(), '', initial_pose, 'world')
        if not result.success:
            raise RuntimeError(result.status_message)

    if rospy.get_param('~toys'):
        add(TOYS, toy_model(), pose())
    if not rospy.get_param('~child'):
        rospy.spin()
        return
    if not rospy.get_param('/phase9a/jethexa_disarmed', False):
        raise RuntimeError('Child model requires the disarmed visual session')
    values = [rospy.get_param('~' + key) for key in (
        'waypoints', 'connections', 'initial', 'speed_m_s', 'pause_min_s', 'pause_max_s', 'seed')]
    route = Route(*values)
    add(CHILD, child_model(), pose(route.x, route.y))
    stream = rospy.Publisher('/gazebo/set_model_state', ModelState, queue_size=1)
    enabled = rospy.get_param('~automatic')

    def movement(request):
        nonlocal enabled
        enabled = request.data
        return SetBoolResponse(True, 'Visual waypoint movement ' + ('enabled' if enabled else 'paused'))

    service = rospy.Service('/phase9a2/toddler_movement', SetBool, movement)
    previous = rospy.get_time()
    while not rospy.is_shutdown():
        time.sleep(.05)
        now = rospy.get_time()
        dt, previous = now - previous, now
        changed = False
        if dt < 0:
            # Gazebo resets spawned models to their spawn pose on reset.
            route.reset()
            changed = True
        elif enabled and 0 < dt <= .25:
            before = route.goal
            changed = route.advance(dt)
            if before != route.goal:
                rospy.loginfo('Visual waypoint %s -> %s', route.at, route.goal)
        if changed:
            stream.publish(ModelState(model_name=CHILD, pose=pose(route.x, route.y, route.yaw),
                                      reference_frame='world'))


if __name__ == '__main__':
    main()
