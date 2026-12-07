#!/usr/bin/env python3
"""Summarize the durable Phase 3R attempt manifests and measured stop results."""
import argparse
import csv
import json
from pathlib import Path

from evaluate_qualification import graph


def collect(root):
    for suite in sorted(root.iterdir()):
        if not suite.is_dir():
            continue
        manifest = suite / 'attempts.txt'
        exits = {}
        if manifest.exists():
            exits = dict(line.split(maxsplit=1) for line in manifest.read_text().splitlines())
        attempts = set(exits) | {plan.parent.name for plan in suite.glob('*/plan.txt')}
        for name in sorted(attempts):
            folder = suite / name
            capture = folder / 'capture.json'
            row = dict(suite=suite.name, attempt=name, status=exits.get(name, 'exit-not-captured'))
            if capture.exists() and capture.stat().st_size:
                result = json.loads(capture.read_text())
                fields = ('mode', 'completed', 'confirmed', 'stop_sim_s', 'stop_wall_s',
                          'stop_path_m', 'motion_applied', 'stable', 'command_rtf',
                          'residual_yaw_rad', 'residual_leg_excursion_rad',
                          'actual_planar_mean_m_s', 'clock_reset_latched',
                          'fresh_joint_samples_after_reset', 'authorization_latched',
                          'reset_rejected', 'error')
                row.update({key: result[key] for key in fields if key in result})
                odom = result.get('odometry', {})
                for key in ('linear_error_m', 'angular_error_rad'):
                    row[key] = odom.get(key)
                body = result.get('body_displacement_while_commanded')
                if body:
                    row.update(command_longitudinal_m=body[0], command_lateral_m=body[1],
                               command_yaw_rad=body[2])
                if row.get('confirmed') and row.get('stop_path_m') is not None:
                    row['explicit_gate'] = (row['stop_sim_s'] <= 1.3 and
                                            row['stop_path_m'] <= .030)
            yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    rows = list(collect(args.root))
    keys = ['suite', 'attempt', 'status']
    keys += sorted(set().union(*(row.keys() for row in rows)) - set(keys))
    with (args.root / 'attempt-summary.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    motion = [r for r in rows if r.get('stop_path_m') is not None]
    if motion:
        graph(args.root / 'measured-stops.svg', 'Stop time (simulation s) and path distance (m)', [
            ('Measured attempts', '#b14435', [(r['stop_sim_s'], r['stop_path_m']) for r in motion]),
            ('Explicit limits', '#315d94', [(0, .030), (1.3, .030), (1.3, 0)]),
        ])


if __name__ == '__main__':
    main()
