#!/usr/bin/env python3
"""Derive animation and motion-isolation checks from the Gazebo pose sample."""
import argparse
import csv
import itertools
import json
import math
import statistics


def spread(rows, x, y):
    start = rows[0]
    return max(math.hypot(float(row[x]) - float(start[x]), float(row[y]) - float(start[y]))
               for row in rows)


def summarize(rows):
    support = []
    stationary = []
    transitions = []
    for state, samples in itertools.groupby(rows, lambda row: row['state']):
        samples = list(samples)
        if state in ('STANDING_IDLE', 'SITTING_DOWN', 'SITTING_IDLE', 'STANDING_UP', 'TURNING'):
            # Discard the transition interval because ROS state and Gazebo
            # pose topics arrive independently.
            first = float(samples[0]['sim_s'])
            settled = [sample for sample in samples if float(sample['sim_s']) >= first + .15]
            if settled:
                stationary.append(spread(settled, 'actor_x', 'actor_y'))
        if state in ('SITTING_DOWN', 'STANDING_UP') and len(samples) > 5:
            transitions.append([state, float(samples[0]['hips_z']), float(samples[-1]['hips_z'])])
        if state == 'WALKING':
            for left, right in zip(samples, samples[1:]):
                for foot in ('l_foot', 'r_foot'):
                    # 9.0 reports the bones rotated about the actor origin but
                    # omits actor x,y in custom-trajectory link poses.
                    if any(abs(float(row[foot + '_z']) - .043) > .001 for row in (left, right)):
                        continue
                    def world(row, axis):
                        return float(row[foot + '_' + axis]) + float(row['actor_' + axis])
                    support.append(math.hypot(*(world(right, axis) - world(left, axis)
                                                for axis in 'xy')))
    support.sort()
    return {'pose_samples': len(rows),
            'robot_max_x_y_displacement_m': spread(rows, 'robot_x', 'robot_y'),
            'stationary_and_turning_max_actor_x_y_displacement_m': max(stationary),
            'support_ankle_pair_count': len(support),
            'support_ankle_motion_median_m': statistics.median(support),
            'support_ankle_motion_p95_m': support[math.ceil(len(support) * .95)-1],
            'support_ankle_motion_max_m': support[-1],
            'hip_transition_samples': transitions,
            'min_ankle_z_m': min(float(row[foot + '_z']) for foot in ('l_foot', 'r_foot') for row in rows),
            'max_ankle_z_m': max(float(row[foot + '_z']) for foot in ('l_foot', 'r_foot') for row in rows)}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('poses')
    args = parser.parse_args()
    with open(args.poses) as stream:
        print(json.dumps(summarize(list(csv.DictReader(stream))), indent=2))
