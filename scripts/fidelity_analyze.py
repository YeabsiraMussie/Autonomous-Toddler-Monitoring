#!/usr/bin/env python3
"""Put commanded and measured joint and contact samples on the stop timeline."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
import json
import math
from pathlib import Path
from statistics import median

from evaluate_qualification import graph


def save_csv(path, fields, rows):
    with path.open('w') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(fields)
        writer.writerows(rows)


def analyze(folder):
    path = folder / 'capture.jsonl.gz'
    if not path.is_file():
        return dict(attempt=folder.name, analysis='No raw capture')
    with gzip.open(str(path), 'rt') as stream:
        events = [json.loads(line) for line in stream]
    request = next((e for e in events if e['kind'] == 'stop_request'), None)
    if request is None:
        failures = {}
        for event in events:
            values = event['values']
            if event['kind'] == 'body' and not all(map(math.isfinite, values)):
                failures.setdefault('first_nonfinite_body_sim_s', event['sim'])
            elif event['kind'] == 'joints' and not all(map(math.isfinite, values['velocity'])):
                failures.setdefault('first_nonfinite_joint_stamp_s', values['stamp'])
            elif event['kind'] == 'status' and values.get('latch'):
                failures.setdefault('first_latch', values['latch'])
        return dict(attempt=folder.name, analysis='No stop marker', **failures)
    t0 = request['sim']
    states = {key: next((event['sim'] for event in events if event['kind'] == 'status'
                         and event['wall'] >= request['wall']
                         and event['values']['phase'] == key), None)
              for key in ('draining', 'standing', 'idle')}
    result = json.loads((folder / 'capture.json').read_text())
    latest, previous = {}, {}
    last_gait, initial_stand, last_fast = {}, {}, {}
    errors, rows, body = [], [], []
    contacts = Counter()
    active_odom = [row for row in events if row['kind'] == 'odom'
                   and row['wall'] < request['wall'] and any(row['values']['twist'])]
    for event in events:
        t = event['sim']
        value = event['values']
        if event['kind'] == 'target':
            name = value['name']
            latest[name] = value['position']
            if states['standing'] is not None:
                if t < states['standing']:
                    last_gait[name] = (t, latest[name])
                elif name not in initial_stand:
                    initial_stand[name] = (t, latest[name])
        if event['kind'] == 'body':
            body.append([t-t0] + value)
        if event['kind'] == 'contacts' and value['collisions']:
            contacts[value['leg']] += 1
        if event['kind'] != 'joints':
            continue
        stamp = value['stamp']
        for name, p, v in zip(value['names'], value['position'], value['velocity']):
            if t >= t0 and abs(v) >= .10:
                last_fast[name] = t-t0
            acceleration = None
            if name in previous and stamp > previous[name][0]:
                old_time, old_speed = previous[name]
                acceleration = (v-old_speed)/(stamp-old_time)
            previous[name] = stamp, v
            target = latest.get(name)
            error = None if target is None else p-target
            if error is not None and t >= t0:
                errors.append(abs(error))
            rows.append((t-t0, stamp-t0, name, target, p, v, acceleration, error))
    jumps = [(name, last_gait[name][0]-t0, new[0]-t0,
              last_gait[name][1], new[1], new[1]-last_gait[name][1], last_fast.get(name))
             for name, new in sorted(initial_stand.items()) if name in last_gait]
    body_rows = [row for row in body if row[0] <= 0]
    start = next((row for row in events if row['kind'] == 'trial_start'), None)
    if start is not None:
        body_rows = [row for row in body_rows if row[0] >= start['sim'] - t0]
    progress = lateral = tilt = None
    if len(body_rows) >= 2:
        a, b = body_rows[0], body_rows[-1]
        dx, dy = b[1]-a[1], b[2]-a[2]
        progress = math.cos(a[4])*dx + math.sin(a[4])*dy
        lateral = -math.sin(a[4])*dx + math.cos(a[4])*dy
        tilt = max(max(abs(row[5]), abs(row[6])) for row in body if row[0] >= a[0])
    save_csv(folder / 'joint-response.csv',
             ('receipt_sim_rel_s', 'measurement_sim_rel_s', 'joint', 'target_rad',
              'actual_rad', 'velocity_rad_s', 'finite_difference_rad_s2', 'error_rad'), rows)
    save_csv(folder / 'standing-jump.csv',
             ('joint', 'before_t_s', 'after_t_s', 'before_rad', 'after_rad',
              'jump_rad', 'last_fast_t_s'), jumps)
    save_csv(folder / 'body-response.csv',
             ('sim_rel_s', 'x', 'y', 'z', 'yaw', 'roll', 'pitch', 'speed', 'angular_speed',
              'vx', 'vy', 'wz'), body)
    if jumps:
        name = max(jumps, key=lambda row: abs(row[5]))[0]
        graph(folder / 'joint-response.svg', 'Joint response around cancellation (sim s, radians)', [
            ('Target', '#235783', [(r[0], r[3]) for r in rows if r[2] == name and r[3] is not None]),
            ('Measured', '#bb3f36', [(r[0], r[4]) for r in rows if r[2] == name]),
        ])
    return dict(attempt=folder.name, confirmed=result.get('confirmed'),
                stop_sim_s=result.get('stop_sim_s'), stop_wall_s=result.get('stop_wall_s'),
                stop_m=result.get('stop_path_m'), motion_applied=result.get('motion_applied'),
                post_request_median_tracking_error_rad=median(errors) if errors else None,
                peak_target_jump_rad=max((abs(r[5]) for r in jumps), default=None),
                last_fast_joints=sorted(last_fast.items(), key=lambda i: -i[1])[:3],
                phase_proxy_active_odom_samples=len(active_odom),
                gait_drain_sim_s=states['standing']-states['draining']
                if states['draining'] is not None and states['standing'] is not None else None,
                stationarity_after_standing_sim_s=t0 + result['stop_sim_s'] - states['standing']
                if result.get('stop_sim_s') is not None and states['standing'] is not None else None,
                command_progress_m=progress, command_lateral_m=lateral, peak_body_tilt_rad=tilt,
                contact_messages=dict(contacts))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    reports = []
    for folder in sorted(p.parent for p in args.root.glob('*/plan.csv')):
        try:
            row = analyze(folder)
        except (OSError, EOFError, ValueError) as exc:
            row = dict(attempt=folder.name, analysis=repr(exc))
        row['exit'] = (folder / 'exit.txt').read_text().strip() if (folder / 'exit.txt').exists() else None
        reports.append(row)
    startup = []
    for name, color in (('A-real', '#285786'), ('B-real', '#b34432'),
                        ('A-simple', '#2c8055'), ('B-simple-retry', '#825394')):
        path = args.root / name / 'capture.jsonl.gz'
        if not path.is_file():
            continue
        with gzip.open(str(path), 'rt') as stream:
            samples = [json.loads(line) for line in stream]
        clock = next((r['sim'] for r in samples if r['kind'] == 'body'), None)
        points = []
        for row in samples:
            if clock is None or row['kind'] != 'joints' or row['sim'] - clock > 4:
                continue
            velocities = row['values']['velocity']
            if velocities and all(map(math.isfinite, velocities)):
                points.append((row['sim'] - clock, math.log10(1 + max(map(abs, velocities)))))
        if points:
            startup.append((name, color, points))
    if startup:
        graph(args.root / 'startup-speeds.svg',
              'Startup joint speed, log10(1 + peak rad/s), by elapsed simulation time', startup)
    comparison = []
    for name, dark, light in (('A-real', '#1f4f83', '#6d99be'), ('C-real', '#9e302b', '#d08778')):
        path = args.root / name / 'joint-response.csv'
        if not path.is_file():
            continue
        with path.open() as stream:
            rows = [row for row in csv.DictReader(stream) if row['joint'] == 'femur_joint_LF'
                    and -.2 <= float(row['receipt_sim_rel_s']) <= 1.8]
        for field, title, color in (('target_rad', 'target', dark), ('actual_rad', 'actual', light)):
            comparison.append((name + ' ' + title, color, [
                (float(row['receipt_sim_rel_s']), float(row[field])) for row in rows if row[field]]))
    if comparison:
        graph(args.root / 'standing-response.svg',
              'Left front femur around cancel, C-real uses stock fallback (sim s and rad)', comparison)
    (args.root / 'summary.json').write_text(json.dumps(reports, indent=2, sort_keys=True)+'\n')
    print(json.dumps(reports, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
