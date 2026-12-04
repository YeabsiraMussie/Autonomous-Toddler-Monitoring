#!/usr/bin/env python3
"""Run the vendor gait generator without ROS transport or Gazebo physics."""
from jethexa_controller import build_in_pose
from jethexa_controller.moving_controller import CmdVelGenerator, CmdVelParams


def probe(velocity_x):
    origin = build_in_pose.DEFAULT_POSE
    generator = CmdVelGenerator(CmdVelParams(
        gait=1, velocity_x=velocity_x, velocity_y=0, angular_z=0, height=40,
        relative_h=False, period=2.0, linear_factor=1.0, rotate_factor=1.0))
    next(generator)
    peak_lift = 0.0
    boundaries = []
    for phase in range(1, 201):
        pose, boundary, _ = generator.send(origin)
        peak_lift = max(peak_lift, max(foot[2] - initial[2] for foot, initial in zip(pose, origin)))
        if boundary:
            boundaries.append(phase)
    print('vx={} mm/s boundaries={} max_foot_lift={:.3f} mm'.format(
        velocity_x, boundaries, peak_lift))


if __name__ == '__main__':
    probe(40)
    probe(0)
