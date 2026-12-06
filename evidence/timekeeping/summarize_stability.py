#!/usr/bin/env python3
"""Summarize observed disarmed windows and enforce the movement-test gate."""
import argparse
import csv
import json
import os
from pathlib import Path

DURATIONS = dict([
    ('basic-headless', 300), ('realistic-headless', 300),
    ('realistic-gazebo', 300), ('realistic-both', 300), ('realistic-both-long', 900),
])
GAPS = {
    'joint_gap_s': 'joint_accepted_gap', 'body_gap_s': 'body_accepted_gap',
    'clock_gap_s': 'clock_raw_gap', 'controller_gap_s': 'controllers_accepted_gap',
    'max_joint_age_s': 'feedback_age_at_tick', 'max_body_age_s': 'body_age_at_tick',
    'max_clock_age_s': 'clock_age_at_tick', 'max_controller_age_s': 'controllers_age_at_tick',
}


def rows(path, marker=''):
    output = []
    for line in path.read_text(errors='replace').splitlines():
        if marker and marker not in line:
            continue
        value = line.split(marker,1)[-1] if marker else line
        if value.startswith('{'):
            output.append(json.loads(value))
    return output


def host_usage(first, last):
    def counters(row):
        array = list(map(int,row['host_cpu'].split()[1:9]))
        return sum(array), sum(array[3:5])
    total_a, idle_a = counters(first)
    total_b, idle_b = counters(last)
    return 100*(1-(idle_b-idle_a)/(total_b-total_a))


def process_usage(first,last,name):
    common = set(first['sched']) & set(last['sched'])
    matches = [key for key in common if first['sched'][key]['name']==name
               and first['sched'][key]['rss_pages'] > 5000]
    if not matches:
        return None
    ticks = sum(last['sched'][key]['ticks']-first['sched'][key]['ticks'] for key in matches)
    return 100*ticks/os.sysconf('SC_CLK_TCK')/(last['wall']-first['wall'])


def summarize(directory, target):
    start = float((directory/'start').read_text())
    end = float((directory/'end').read_text())
    supervisor = rows(directory/'launch.log','PHASE2R_DIAG ')
    settled = next(row for row in supervisor if row['kind']=='settled')
    interval = [row for row in supervisor if start <= row['wall'] <= end]
    samples = [row for row in interval if row['kind']=='sample']
    if len(samples) < 2:
        raise ValueError('Insufficient supervisor sampling in '+str(directory))
    first, last = samples[0],samples[-1]
    failures = [r for r in supervisor if settled['wall'] <= r['wall'] <= end
                and (r.get('kind')=='fault' or r.get('latch') or r.get('source'))]
    clock_samples = rows(directory/'clock.jsonl')
    clock_interval = [r for r in clock_samples if start <= r['monotonic'] <= end]
    discontinuities = [r for r in clock_samples if r['monotonic'] <= end
                       and r.get('kind')=='anomaly'
                       and abs(r['realtime_minus_monotonic_delta'])>.025]
    observer = [r for r in rows(directory/'observer.jsonl')
                if r.get('kind')=='sample' and start <= r['wall'] <= end]
    if len(observer) < 2 or len(clock_interval)<2:
        raise ValueError('Insufficient external sampling in '+str(directory))
    a,b=observer[0],observer[-1]
    output = dict(
        run=directory.name, target_s=target, wall_window_s=end-start,
        rtf_sample_s=last['wall']-first['wall'],
        rtf=(last['sim']-first['sim'])/(last['wall']-first['wall']),
        realtime_steps=len(discontinuities),
        max_realtime_step_s=max((abs(r['realtime_minus_monotonic_delta'])
                                 for r in discontinuities),default=0),
        fault_transitions=sum(r.get('kind')=='fault' for r in failures),
        health_or_motion_incidents=len(failures),
        host_cpu_pct=host_usage(a,b),
        gzserver_cpu_pct=process_usage(a,b,'gzserver'),
        gzclient_cpu_pct=process_usage(a,b,'gzclient'),
        rviz_cpu_pct=process_usage(a,b,'rviz'))
    for field, source in GAPS.items():
        output[field] = last['maxima'][source][0]
    thresholds = settled['params']
    gui_expected = directory.name.endswith(('-gazebo','-both','-long'))
    rviz_expected = directory.name.endswith(('-both','-long'))
    output['passed'] = (
        end-start>=target and last['wall']-first['wall']>=target-10
        and clock_interval[-1]['monotonic']-clock_interval[0]['monotonic']>=target-10
        and observer[-1]['wall']-observer[0]['wall']>=target-10
        and not failures and not discontinuities
        and thresholds['feedback_timeout_wall']==.75 and thresholds['command_timeout']==.5
        and thresholds['controller_timeout_wall']==1.5
        and max(output[k] for k in ('max_joint_age_s','max_body_age_s','max_clock_age_s'))<.75
        and output['max_controller_age_s']<1.5
        and output['gzserver_cpu_pct'] is not None
        and (output['gzclient_cpu_pct'] is not None)==gui_expected
        and (output['rviz_cpu_pct'] is not None)==rviz_expected
    )
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',type=Path)
    parser.add_argument('output',type=Path)
    options=parser.parse_args()
    results = [summarize(options.runs/name,target) for name,target in DURATIONS.items()]
    with options.output.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=results[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(results)
    return 0 if all(row['passed'] for row in results) else 1


if __name__=='__main__':
    raise SystemExit(main())
