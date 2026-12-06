#!/usr/bin/env python3
"""Compare stop windows, phase proxies and workload across qualified attempts."""
import argparse
import json
import math
from pathlib import Path

from evaluate_qualification import body_pose, graph, read_rows, relative, write_csv
from qualification_metrics import wrap


def summarize(path):
    result = json.loads(path.with_name(path.name.split('.')[0]+'.json').read_text())
    row = dict(case=path.stem.split('.')[0], group=path.parent.name, **{
        k:result.get(k) for k in ('mode','duration','completed','confirmed','motion_applied',
                                  'stop_sim_s','stop_path_m','stop_request_latency_wall_s',
                                  'guest_load_start','guest_load_end','target_gait_ticks_reached','ticks_at_cancel_proxy','error')})
    source = read_rows(path)
    start = next((r for r in source if r['kind']=='trial_start'), None)
    stop = next((r for r in source if r['kind']=='stop_request'), None)
    end = next((r for r in reversed(source) if r['kind']=='observation_end'), None)
    if start is None or stop is None:
        return row
    first = next((r for r in source if r['kind']=='input' and
                  start['wall']<=r['wall']<=stop['wall'] and
                  r['values']['topic']=='/motion/manual/cmd_vel'),None)
    if first:
        vx,vy,yaw = first['values']['vector']
        row.update(linear_m_s=math.hypot(vx,vy),angular_rad_s=yaw)
    epoch_ok = row['mode']!='clock_reset'
    body = [r for r in source if r['kind']=='body']
    anchor = next((r for r in reversed(body) if r['wall']<=start['wall']),None)
    if anchor and body and end and epoch_ok:
        initial = body_pose(anchor)
        trajectory = [relative(body_pose(r),initial) for r in body
                      if anchor['wall']<=r['wall']<=end['wall']]
        if trajectory:
            x,y,angle = trajectory[-1]
            row.update(initial_heading_rad=initial[2], forward_m=x,lateral_m=y,yaw_rad=angle,
                       net_m=math.hypot(x,y),peak_cross_m=max(abs(p[1]) for p in trajectory),
                       cumulative_m=sum(math.hypot(a[0]-b[0],a[1]-b[1])
                                        for a,b in zip(trajectory,trajectory[1:])))
            onset = next((r['sim']-start['sim'] for r in body if
                          start['wall']<=r['wall']<=end['wall'] and
                          (math.hypot(*relative(body_pose(r),initial)[:2])>=.005 or
                           abs(relative(body_pose(r),initial)[2])>=.02)), None)
            row['response_sim_s'] = onset
    standing = next((r for r in source if r['kind']=='status' and r['wall']>=stop['wall']
                     and r['values']['phase']=='standing'),None)
    if end and epoch_ok:
        last_body = max((r['wall'] for r in body
                         if stop['wall']<=r['wall']<=end['wall'] and
                         (r['values'][6]>=.02 or r['values'][7]>=.10)), default=stop['wall'])
        last_leg = max((r['wall'] for r in source if r['kind']=='joints'
                        and stop['wall']<=r['wall']<=end['wall']
                        and any(abs(v)>=.10 for v in r['values']['velocity'])),
                       default=stop['wall'])
        row['last_speed_violation'] = ('leg' if last_leg>last_body else
                                       'body' if last_body>last_leg else 'neither')
    if standing and epoch_ok:
        row['cancel_to_standing_target_sim_s'] = standing['sim']-stop['sim']
        if row['stop_sim_s'] is not None:
            row['post_standing_target_settle_sim_s'] = (
                row['stop_sim_s']-row['cancel_to_standing_target_sim_s'])
    row['command_rtf'] = (stop['sim']-start['sim'])/max(.001,stop['wall']-start['wall'])
    odom = [r for r in source if r['kind']=='odom' and start['wall']<=r['wall']<=stop['wall']]
    moving = [r for r in odom if any(r['values']['twist'])]
    if moving and first:
        # The vendor applies one nominal 20 ms increment per generated gait point.
        # Use its integrated displacement as a phase proxy, not ROS elapsed time.
        a,b = odom[0]['values']['pose'],moving[-1]['values']['pose']
        speed = row['linear_m_s']
        radians = abs(row['angular_rad_s'])
        if radians:
            effective = abs(wrap(b[3]-a[3]))/radians
        elif speed:
            effective = math.hypot(b[0]-a[0],b[1]-a[1])/speed
        else:
            effective = None
        if effective is not None:
            ticks = round(effective/.02)+(1 if any(odom[0]['values']['twist']) else 0)
            row['gait_ticks_before_cancel'] = ticks
            row['phase_proxy_tick_mod40'] = ticks%40
        row['post_first_applied_sim_s'] = stop['sim']-moving[0]['sim']
    contacts = [r for r in source if r['kind']=='contacts' and
                start['wall']<=r['wall']<=stop['wall']]
    if contacts:
        row['contact_messages'] = len(contacts)
        row['contact_fraction'] = sum(bool(r['values']['collisions']) for r in contacts)/len(contacts)
    dispatch = next((r for r in source if r['kind']=='status' and r['wall']>=stop['wall']
                     and r['values']['phase']=='draining'),None)
    if dispatch:
        row['dispatch_reason'] = dispatch['values']['reason']
    if 'forward_m' in row:
        x,y,yaw = row['forward_m'],row['lateral_m'],row['yaw_rad']
        progress = {'forward':x, 'backward':-x, 'lateral':y,
                    'combined':(x+y)/math.sqrt(2)}.get(row['mode'])
        row['adequate_motion'] = yaw >= .02 if row['mode']=='rotate' else (
            progress is not None and progress >= .005 and (row['mode']!='combined' or yaw>=.02))
    row['limits_pass'] = bool(row['confirmed'] and row.get('motion_applied') and
                              row['stop_sim_s'] is not None and row['stop_sim_s']<=1.30 and
                              row['stop_path_m']<=.030)
    row['explicit_pass'] = bool(row['limits_pass'] and row.get('dispatch_reason')=='cancel'
                                and row.get('adequate_motion')
                                and row['target_gait_ticks_reached'] is not False)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('directories', type=Path, nargs='+')
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    rows = []
    for folder in args.directories:
        for plan in sorted(folder.glob('*.preflight.txt')):
            case = plan.name.split('.')[0]
            path = folder/(case+'.jsonl.gz')
            try:
                rows.append(summarize(path))
            except (EOFError,ValueError,OSError) as error:
                rows.append(dict(case=case,group=folder.name,error=str(error),completed=False))
    keys = list(dict.fromkeys(k for row in rows for k in row))
    write_csv(args.output/'envelope.csv',keys,rows)
    (args.output/'envelope.json').write_text(json.dumps(rows,indent=2)+'\n')
    screened = [r for r in rows if r['group']=='screen' and r.get('stop_sim_s') is not None]
    for mode,xkey in (('forward','linear_m_s'),('rotate','angular_rad_s')):
        selected = sorted((r for r in screened if r['mode']==mode),key=lambda r:r.get(xkey,0))
        for metric,units in (('stop_sim_s','simulation seconds'),('stop_path_m','metres')):
            bound = 1.3 if metric=='stop_sim_s' else .03
            points = [(r[xkey],r[metric]) for r in selected if xkey in r]
            if len(points)>1:
                graph(args.output/(mode+'-'+metric+'.svg'),
                      mode+' command magnitude and stop ('+units+')',
                      [('Screen','#284',points),
                       ('Proposed limit','#a55',[(points[0][0],bound),(points[-1][0],bound)])])


if __name__=='__main__':
    main()
