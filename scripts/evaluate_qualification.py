#!/usr/bin/env python3
"""Export Phase 3 capture streams, held-out trajectory errors and SVG plots."""
import argparse
import csv
import gzip
import json
import math
import statistics
from pathlib import Path
from collections import defaultdict

from qualification_metrics import interpolate_pose, local_xy, wrap


def read_rows(path):
    with gzip.open(str(path), 'rt') as source:
        return [json.loads(line) for line in source]


def write_csv(path, keys, rows):
    with path.open('w', newline='') as target:
        writer = csv.DictWriter(target, keys)
        writer.writeheader()
        writer.writerows(rows)


def relative(pose, start):
    x, y = local_xy(pose[0]-start[0], pose[1]-start[1], start[2])
    return x, y, wrap(pose[2]-start[2])


def body_pose(row):
    x, y, _, yaw = row['values'][:4]
    return x, y, yaw


def pose_stream(rows, kind, start):
    data = {r['values']['stamp']: tuple(r['values']['pose'][i] for i in (0, 1, 3))
            for r in rows if r['kind'] == kind}
    ticks = sorted(data)
    values = [data[t] for t in ticks]
    anchor = interpolate_pose(ticks, values, start)
    return ticks, values, anchor


def evaluate(path, out):
    rows = read_rows(path)
    events = {r['kind']: r for r in rows if r['kind'] in
              ('trial_start', 'stop_request', 'observation_end')}
    key = path.name.split('.')[0]
    report_path = path.parent / (key+'.json')
    result = json.loads(report_path.read_text()) if report_path.exists() else {}
    result['trial'] = path.parent.name + '/' + key
    base = out / (path.parent.name+'-'+key)
    for kind, fields in (
        ('target', ['name', 'position']),
        ('joints', ['stamp', 'names', 'position', 'velocity']),
        ('tibia_links', ['poses']),
        ('contacts', ['leg', 'stamp', 'frame', 'collisions', 'positions']),
        ('imu', ['stamp', 'frame', 'wx', 'wy', 'wz']),
        ('candidate_quality', ['stamp', 'valid', 'support', 'cpu_s', 'reason'])
    ):
        selected = [dict(sim=r['sim'], wall=r['wall'], **(
            {'poses': r['values']} if kind == 'tibia_links' else r['values']))
                    for r in rows if r['kind'] == kind]
        if selected:
            write_csv(base.with_suffix('.'+kind+'.csv'), ['sim', 'wall']+fields, selected)
    if len(events) != 3:
        return result, []
    begin, cancel, end = (events[k] for k in ('trial_start', 'stop_request', 'observation_end'))
    if result.get('mode') == 'clock_reset' or end['sim'] < begin['sim']:
        return result, []
    body = [r for r in rows if r['kind']=='body' and begin['wall'] <= r['wall'] <= end['wall']]
    if not body:
        return result, []
    anchor = body_pose(body[0])
    t0 = body[0]['sim']
    streams = {kind: pose_stream(rows, kind, t0) for kind in ('odom', 'candidate')}
    turnaround = next((r for r in rows if r['kind']=='turnaround'), None)
    first_stop = next(r for r in rows if r['kind']=='stop_request') if turnaround else None
    gains = (.5493668044383848, .885404071875796, .16610440152356887)
    onset = None
    passed = 0.
    prior = (0., 0., 0.)
    data = []
    for r in body:
        actual = relative(body_pose(r), anchor)
        passed += math.hypot(actual[0]-prior[0], actual[1]-prior[1])
        prior = actual
        if onset is None and (math.hypot(*actual[:2]) >= .005 or abs(actual[2]) >= .02):
            onset = r['sim']-begin['sim']
        values = dict(t=r['sim']-begin['sim'], x=actual[0], y=actual[1], yaw=actual[2],
                      cumulative_m=passed, speed=r['values'][6],
                      phase=('stop' if r['wall'] >= cancel['wall'] else
                             'turnaround_stop' if first_stop and
                             first_stop['wall'] <= r['wall'] < turnaround['wall'] else
                             'startup' if onset is None else 'movement'))
        if len(r['values']) >= 11:
            values['vx'], values['vy'] = local_xy(*r['values'][8:10], body_pose(r)[2])
            values['wz'] = r['values'][10]
        for kind, (ticks, poses, origin) in streams.items():
            match = interpolate_pose(ticks, poses, r['sim']) if origin is not None else None
            if match is None:
                continue
            estimate = relative(match, origin)
            comparisons = [(kind, estimate)]
            if kind == 'odom':
                comparisons.append(('gain', tuple(v*g for v, g in zip(estimate, gains))))
            for k, e in comparisons:
                values.update({k+'_x':e[0], k+'_y':e[1], k+'_yaw':e[2],
                               k+'_error':math.hypot(e[0]-actual[0],e[1]-actual[1]),
                               k+'_yaw_error':abs(wrap(e[2]-actual[2]))})
        data.append(values)
    keys = list(dict.fromkeys(k for r in data for k in r))
    write_csv(base.with_suffix('.trajectory.csv'), keys, data)
    final = data[-1]
    direction = {'backward':math.pi, 'lateral':math.pi/2,
                 'combined':math.pi/4}.get(result.get('mode'),0.)
    if result.get('mode') != 'rotate':
        result['peak_direction_cross_track_m'] = max(abs(local_xy(r['x'],r['y'],direction)[1])
                                                     for r in data)
    targets = {}
    tracking = []
    for r in rows:
        if r['kind']=='target':
            targets[r['values']['name']] = r['values']['position'],r['wall']
        elif r['kind']=='joints' and begin['wall']<=r['wall']<=cancel['wall']:
            for name, position in zip(r['values']['names'],r['values']['position']):
                if name in targets and 0 <= r['wall']-targets[name][1] <= .05:
                    tracking.append(abs(position-targets[name][0]))
    if tracking:
        result['joint_tracking_samples'] = len(tracking)
        result['joint_tracking_median_rad'] = statistics.median(tracking)
        result['joint_tracking_p95_rad'] = sorted(tracking)[math.ceil(.95*len(tracking))-1]
    for phase in ('startup','movement','turnaround_stop','stop'):
        speeds = [r['speed'] for r in data if r['phase']==phase]
        if speeds:
            result[phase+'_median_planar_speed_m_s'] = statistics.median(speeds)
    result.update(forward_m=final['x'], lateral_m=final['y'],
                  net_m=math.hypot(final['x'], final['y']), yaw_rad=final['yaw'],
                  path_m=passed, peak_cross_track_m=max(abs(r['y']) for r in data),
                  peak_yaw_rad=max(abs(r['yaw']) for r in data), response_sim_s=onset)
    confirmation = next((r for r in rows if r['kind']=='status' and r['wall']>=cancel['wall']
                         and r['values']['phase']=='idle' and not r['values']['latch']), None)
    if confirmation is not None:
        result['standing_confirmation_sim_s'] = confirmation['sim']-cancel['sim']
    for kind in ('odom', 'gain', 'candidate'):
        metric = kind+'_error'
        samples = [r for r in data if metric in r]
        if not samples:
            continue
        result[kind+'_coverage'] = len(samples)/len(data)
        result[kind+'_endpoint_m'] = samples[-1][metric]
        result[kind+'_endpoint_yaw_rad'] = samples[-1][kind+'_yaw_error']
        result[kind+'_peak_m'] = max(r[metric] for r in samples)
        result[kind+'_integrated_m_s'] = sum(
            (r[metric]+s[metric])*.5*(s['t']-r['t']) for r,s in zip(samples,samples[1:]))
    quality = [r['values'] for r in rows if r['kind']=='candidate_quality'
               and begin['wall']<=r['wall']<=end['wall']]
    if quality:
        result['candidate_valid_fraction'] = sum(r['valid'] for r in quality)/len(quality)
        cpu = [r['cpu_s'] for r in quality if 'cpu_s' in r]
        if cpu:
            result['candidate_cpu_median_ms'] = 1000*statistics.median(cpu)
            result['candidate_cpu_max_ms'] = 1000*max(cpu)
    return result, data


def graph(path, title, series):
    points = [(x,y) for _,_,pairs in series for x,y in pairs]
    if not points:
        return
    xx, yy = zip(*points)
    lo_x, lo_y = min(xx), min(yy)
    w, h = max(.001,max(xx)-lo_x), max(.001,max(yy)-lo_y)
    content = ['<svg xmlns="http://www.w3.org/2000/svg" width="760" height="450">',
               '<rect width="760" height="450" fill="white"/>',
               '<path d="M 70 50 V 365 H 720" stroke="black" fill="none"/>',
               '<text x="70" y="30" font-size="17">'+title+'</text>']
    for i in range(6):
        x,y=70+i*650/5,365-i*315/5
        content.append('<text x="%g" y="385" font-size="11">%.3f</text>'%(x,lo_x+i*w/5))
        content.append('<text x="5" y="%g" font-size="11">%.3f</text>'%(y,lo_y+i*h/5))
    for i,(label,color,pairs) in enumerate(series):
        chart = ' '.join('%.2f,%.2f'%(70+650*(x-lo_x)/w,365-315*(y-lo_y)/h) for x,y in pairs)
        content.append('<polyline fill="none" stroke="%s" points="%s"/>'%(color,chart))
        content.append('<text x="%d" y="%d" fill="%s" font-size="12">%s</text>'%
                       (70+150*(i%4),411+18*(i//4),color,label))
    path.write_text('\n'.join(content+['</svg>']))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('directories',type=Path,nargs='+')
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True)
    reports=[]
    for directory in args.directories:
        captured = set()
        for path in sorted(directory.glob('*.jsonl.gz')):
            captured.add(path.name.split('.')[0])
            try:
                report,data=evaluate(path,args.output)
            except (EOFError, OSError, ValueError) as error:
                report,data=dict(trial=str(path),error=str(error)),[]
            reports.append(report)
            if data:
                graph(args.output/(directory.name+'-'+path.name.split('.')[0]+'.svg'),
                      'Elapsed simulation time (s) and planar error (m)',
                      [(label,color,[(r['t'],r[key]) for r in data if key in r])
                       for label,color,key in [('Raw','#b33','odom_error'),('Offline gain','#458','gain_error'),
                                               ('Stance candidate','#284','candidate_error')]])
                graph(args.output/(directory.name+'-'+path.name.split('.')[0]+'-body.svg'),
                      'Elapsed simulation time (s) and body velocity (m/s)',
                      [(label,color,[(r['t'],r[key]) for r in data if key in r])
                       for label,color,key in [('Forward','#b33','vx'),('Lateral','#458','vy'),
                                               ('Planar speed','#284','speed')]])
        for path in sorted(directory.glob('*.preflight.txt')):
            case = path.name.split('.')[0]
            if case not in captured:
                reports.append(dict(trial=directory.name+'/'+case, completed=False,
                                    error='No raw capture. See preflight or launch/client logs.'))
    groups = defaultdict(list)
    for report in reports:
        groups[(report['trial'].split('/')[0],report.get('mode','unclassified'))].append(report)
    aggregate = []
    fields = ('forward_m','lateral_m','path_m','peak_direction_cross_track_m','peak_yaw_rad',
              'response_sim_s','stop_sim_s','stop_path_m','standing_confirmation_sim_s',
              'movement_median_planar_speed_m_s','joint_tracking_median_rad',
              'odom_endpoint_m','gain_endpoint_m','candidate_endpoint_m',
              'odom_endpoint_yaw_rad','gain_endpoint_yaw_rad','candidate_endpoint_yaw_rad',
              'odom_integrated_m_s','gain_integrated_m_s','candidate_integrated_m_s')
    for (group,mode), cases in sorted(groups.items()):
        for key in fields:
            measured = [r[key] for r in cases if r.get(key) is not None and r.get('completed')
                        and r.get('motion_applied')]
            if measured:
                aggregate.append(dict(group=group,mode=mode,metric=key,attempted=len(cases),
                                      n=len(measured),median=statistics.median(measured),
                                      sd=statistics.stdev(measured) if len(measured)>1 else '',
                                      min=min(measured),max=max(measured)))
    write_csv(args.output/'group-statistics.csv',
              ['group','mode','metric','attempted','n','median','sd','min','max'],aggregate)
    (args.output/'metrics.json').write_text(json.dumps(reports,indent=2,sort_keys=True)+'\n')


if __name__ == '__main__':
    main()
