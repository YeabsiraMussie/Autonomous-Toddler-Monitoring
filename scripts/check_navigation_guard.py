#!/usr/bin/env python3
"""Deterministic synthetic checks of the command decision and swept envelope."""
import unittest

from geometry_msgs.msg import Twist
from navigation_guard import Guard
from swept_path import Grid, validate


class Validation(unittest.TestCase):
    def setUp(self):
        self.guard=Guard.__new__(Guard)
        g=self.guard
        g.hazard=False
        g.scan_forward_ok=True
        g.goal=('goal',[.2,0,0],None)
        g.active=True
        g.scan=(10.,20.)
        g.pose=([0.,0.,0.],10.,20.)
        free=Grid([0]*1600,40,40,.05,[-1.,-1.])
        g.static=(None,free,10.,20.)
        g.dynamic=g.static
        g.route=([[0.,0.,0.],[.2,0.,0.]],10.,20.)
        g.cached=None
        g.forward_cone=False
        g.command=(Twist(),10.)
        g.command[0].linear.x=.02

    def current(self):
        return self.guard.decision(10.1,20.1)[0]

    def test_valid(self):
        self.assertEqual(self.current(),'accepted')

    def test_expired_and_invalid_freshness(self):
        self.guard.command=(self.guard.command[0],9.5)
        self.assertEqual(self.current(),'command_stale')
        self.guard.scan=(10.1,19.)
        self.assertEqual(self.current(),'scan_stale')
        self.guard.scan=(10.1,20.5)
        self.assertEqual(self.current(),'scan_stale')

    def test_exact_bounds_and_nonfinite(self):
        u=self.guard.command[0]
        for x,y,yaw,reason in [(.025,0.,.12,'accepted'),(.02507029,0.,0.,'velocity_limit'),
                               (.020,.020,0.,'velocity_limit'),(0.,0.,.1200001,'velocity_limit'),
                               (-.001,0.,0.,'velocity_limit'),(float('nan'),0.,0.,'nonfinite_command'),
                               (0.,float('inf'),0.,'nonfinite_command')]:
            with self.subTest(x=x,y=y,yaw=yaw):
                u.linear.x,u.linear.y,u.angular.z=x,y,yaw
                self.assertEqual(self.current(),reason)

    def test_goal_hazard_and_direction(self):
        self.guard.forward_cone=True
        self.guard.command[0].linear.x=0.
        self.guard.command[0].linear.y=.01
        self.assertEqual(self.current(),'direction_incompatible')
        self.guard.hazard=True
        self.assertEqual(self.current(),'synthetic_hazard')
        self.guard.hazard=False
        self.guard.reset()
        self.assertEqual(self.current(),'no_active_goal')

    def test_swept_obstacle_between_clear_endpoints(self):
        blocked=[0]*1600
        blocked[20*40+20]=1
        occupied=Grid(blocked,40,40,.05,[-1.,-1.])
        self.assertGreater(validate([[-.65,0,0]], [occupied]),0)
        self.assertGreater(validate([[.65,0,0]], [occupied]),0)
        self.assertLess(validate([[-.65,0,0],[.65,0,2.5]], [occupied]),0)
        self.guard.dynamic=(None,occupied,10.,20.)
        self.assertEqual(self.current(),'swept_path_blocked')

    def test_rotation_and_map_edge(self):
        floor=self.guard.static[1]
        self.assertLess(validate([[.76,0,0],[.76,0,3.14]], [floor]),0)
        self.assertGreater(validate([[.20,0,0],[.20,0,3.14]], [floor]),0)

    def test_path_and_pose_validity(self):
        self.guard.pose=None
        self.assertEqual(self.current(),'localization_invalid_or_stale')
        self.guard.pose=([0.,0.,0.],10.,20.)
        self.guard.route=None
        self.assertEqual(self.current(),'path_missing_or_stale')


if __name__=='__main__':
    unittest.main(verbosity=2)
