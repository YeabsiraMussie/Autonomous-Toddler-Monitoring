#!/usr/bin/env python3
"""Aggregate Phase 3 attempts and evaluate an offline, held-out odometry fit."""
import argparse
import gzip
import json
import math
import statistics
from pathlib import Path


MOTION = ('forward', 'backward', 'lateral', 'rotate', 'combined')
METRICS = ('stop_request_latency_wall_s', 'stop_request_latency_sim_s', 'stop_sim_s',
           'stop_wall_s', 'stop_path_m', 'observed_path_m', 'residual_yaw_rad',
           'residual_leg_excursion_rad', 'body_onset_sim_s')


def stats(values):
    finite = [value for value in values if value is not None]
    if not finite:
        return dict(n=0)
    return dict(n=len(finite), min=min(finite), median=statistics.median(finite),
                max=max(finite), mean=statistics.mean(finite),
                sd=statistics.stdev(finite) if len(finite) > 1 else None)


def summarize_stopping(rows):
    return dict(
        attempts=len(rows),
        completed=sum(row.get('completed', False) for row in rows),
        applied=sum(row.get('motion_applied', False) for row in rows),
        body_and_legs_confirmed=sum(row.get('confirmed', False) and row.get('motion_applied', False)
                                    for row in rows),
        scenario_confirmed=sum(row.get('scenario_confirmed', False) for row in rows),
        stable_applied=sum(row.get('stable', False) and row.get('motion_applied', False)
                           for row in rows),
        checks={key: dict(passed=sum(bool(row.get(key)) for row in rows), attempts=len(rows))
                for key in sorted({key for row in rows for key, value in row.items()
                                   if type(value) is bool and key not in
                                   ('completed', 'motion_applied', 'confirmed', 'stable', 'scenario_confirmed')})},
        **{key: stats(row.get(key) for row in rows if row.get('motion_applied'))
           for key in METRICS}
    )


def summarize_odom(rows, gains=None):
    result = {}
    for mode in MOTION:
        group = [row for row in rows if row['mode'] == mode]
        estimates = [row['odometry'] for row in group if row.get('odom_profile_complete')]
        result[mode] = dict(
            attempts=len(group), usable=len(estimates),
            truth=[stats(est['gazebo'][axis] for est in estimates) for axis in range(3)],
            raw=[stats(est['raw'][axis] for est in estimates) for axis in range(3)],
            **{key: stats(est[key] for est in estimates)
               for key in ('linear_error_m', 'angular_error_rad', 'relative_linear',
                           'relative_angular', 'peak_linear_drift_m', 'peak_angular_drift_rad')}
        )
        if gains is not None:
            errors = [[actual - gain * raw for actual, raw, gain
                       in zip(est['gazebo'], est['raw'], gains)] for est in estimates]
            result[mode]['fit_linear_error_m'] = stats(math.hypot(*err[:2]) for err in errors)
            result[mode]['fit_angular_error_rad'] = stats(abs(err[2]) for err in errors)
    return result


def load_attempt(directory, case):
    report = directory / (case + '.json')
    try:
        row = json.loads(report.read_text())
    except (OSError, ValueError):
        row = dict(mode=case.replace('validation-', '').rsplit('-', 1)[0], completed=False)
    row['case'] = case
    row['file'] = str(report)
    mode = row['mode']
    expected = {
        'disconnect': 'timeout', 'stale_limits': 'timeout', 'estop': 'estop',
        'pause': 'timeout', 'clock_reset': 'clock_reset', 'controller_fault': 'feedback_fault',
    }.get(mode, 'cancel')
    reasons = []
    raw = directory / (case + '.jsonl.gz')
    if raw.exists():
        started = requested = ended = False
        input_stamp = before_input = None
        try:
            with gzip.open(str(raw), 'rt') as source:
                for line in source:
                    event = json.loads(line)
                    kind = event['kind']
                    if kind == 'trial_start':
                        started = True
                    if kind == 'input' and started and not requested and input_stamp is None:
                        if event['values']['topic'] == '/motion/manual/cmd_vel':
                            input_stamp = event['sim']
                    if kind == 'body' and input_stamp is None:
                        before_input = event['values']
                    if (kind == 'body' and before_input and input_stamp is not None
                            and not ended and 'body_onset_sim_s' not in row):
                        x, y, _, yaw, *_ = event['values']
                        angle = yaw - before_input[3]
                        if (math.hypot(x-before_input[0], y-before_input[1]) >= 0.005
                                or abs(math.atan2(math.sin(angle), math.cos(angle))) >= 0.02):
                            row['body_onset_sim_s'] = event['sim'] - input_stamp
                    if kind == 'stop_request':
                        requested = True
                    if event['kind'] == 'observation_end':
                        ended = True
                    if (requested and not ended and event['kind'] == 'status'
                            and event['values']['phase'] == 'draining'):
                        reasons.append(event['values']['reason'])
        except (EOFError, OSError, ValueError):
            pass
    row['stop_reason_verified'] = bool(reasons) and reasons[0] == expected
    row['odom_profile_complete'] = all(row.get(key) for key in
                                       ('completed', 'motion_applied', 'stop_reason_verified',
                                        'odometry'))
    row['scenario_confirmed'] = all(row.get(key) for key in
                                    ('confirmed', 'completed', 'motion_applied',
                                     'stop_reason_verified'))
    if mode == 'conflict':
        row['scenario_confirmed'] &= (row.get('legacy_connections') == [0, 0]
                                      and row.get('navigation_rejected', False)
                                      and row.get('following_rejected', False)
                                      and row.get('duplicate_authorization_rejected', False)
                                      and not row.get('opposing_command_applied', True))
    if mode == 'clock_reset':
        # The request and stop samples belong to different simulation time epochs.
        row['stop_sim_s'] = row['stop_request_latency_sim_s'] = None
        if row.get('body_onset_sim_s', 0) < 0:
            row['body_onset_sim_s'] = None
    if mode == 'stale_limits':
        row['scenario_confirmed'] &= (row.get('limits_applied', False)
                                      and row.get('stale_replay_expired', False))
    if mode == 'estop':
        row['scenario_confirmed'] &= all(row.get(key) for key in (
            'estop_accepted', 'authorization_latched', 'latched_command_rejected',
            'reset_accepted', 'unarmed_command_rejected', 'reauthorized',
            'reauthorized_motion',
        ))
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    args = parser.parse_args()
    trials = [load_attempt(directory, attempt.name.replace('.preflight.txt', ''))
              for directory in args.directories
              for attempt in sorted(directory.glob('*.preflight.txt'))]
    primary = [row for row in trials if not row['case'].startswith(('validation-', 'playroom-'))]
    training = [row for row in primary if row.get('mode') in MOTION]
    validation = [row for row in trials if row['case'].startswith('validation-')]
    estimates = [row['odometry'] for row in training if row.get('odom_profile_complete')]
    gains = []
    for axis in range(3):
        power = sum(est['raw'][axis]**2 for est in estimates)
        if not power:
            gains = None
            break
        gains.append(sum(est['raw'][axis]*est['gazebo'][axis] for est in estimates) / power)
    result = dict(
        attempts=len(trials),
        incomplete_or_no_motion=[row['file'] for row in trials
                                 if not row.get('completed') or not row.get('motion_applied')],
        scenario_unconfirmed=[row['file'] for row in trials if not row['scenario_confirmed']],
        odom_profile_incomplete=[row['file'] for row in training + validation
                                 if not row['odom_profile_complete']],
        stopping={mode: summarize_stopping([row for row in primary if row.get('mode') == mode])
                  for mode in sorted({row.get('mode') for row in primary})},
        other_stopping={name: summarize_stopping(rows) for name, rows in (
            ('validation', validation),
            ('playroom', [row for row in trials if row['case'] == 'playroom-forward']),
        )},
        training=summarize_odom(training, gains), diagonal_gains=gains,
        validation=summarize_odom(validation, gains),
    )
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
