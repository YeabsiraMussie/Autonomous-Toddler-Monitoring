#!/usr/bin/env python3
"""Score AMCL observations against independently registered simulator truth."""
import argparse
import csv
import json
import math
from pathlib import Path

from evaluate_mapping import series
from evaluate_qualification import graph, read_rows
from qualification_metrics import compose_pose, interpolate_pose, wrap



def quantile(values, fraction):
    return sorted(values)[math.ceil(fraction*len(values))-1] if values else None


def score(folder):
    report = json.loads((folder/'report.json').read_text())
    raw = folder/'capture.jsonl.gz'
    if not raw.exists():
        return report, []
    events = read_rows(raw)
    truth = {r['values']['stamp']:r['values']['pose'] for r in events if r['kind']=='truth'}
    ticks = sorted(truth)
    truth_poses = [truth[t] for t in ticks]
    init = next((r for r in events if r['kind']=='initialization'),None)
    reseed = next((r for r in events if r['kind']=='reseed'),None)
    if not init or not ticks:
        return report, []
    end = next((r['sim'] for r in events if r['kind']=='stationary_end'),float('inf'))
    authorities, static = {}, {}
    scans = {}
    for event in events:
        v = event['values']
        if event['kind']=='tf':
            edge = '{} -> {}'.format(v['parent'],v['child'])
            authorities.setdefault(edge,set()).add(v['caller'])
            if v['static']:
                static[v['child']] = v['parent']
        elif event['kind']=='scan':
            scans[v['stamp']] = v
    dynamic = [series(events,'tf',lambda r:r['values']['parent']==frame)
               for frame in ('map','odom')]
    report['tf_authorities'] = {k:sorted(v) for k,v in authorities.items()}
    expected_odom = '/mapping_odometry' if report['odometry']!='raw' else '/jethexa_controller/jethexa_tf'
    report['map_tf_unique'] = authorities.get('map -> odom')=={'/amcl'}
    report['odom_tf_unique'] = authorities.get('odom -> base_link')=={expected_odom}
    pulses, active = [], None
    for event in events:
        if event['kind']=='pulse_start':
            active = {'start':event['sim'],'cancel':None,'end':float('inf')}
            pulses.append(active)
        elif active and event['kind']=='pulse_cancel':
            active['cancel'] = event['sim']
        elif active and event['kind']=='pulse_observation_end':
            active['end'] = event['sim']
    report['started_pulses'] = len(pulses)
    masks = [r['values']['missing'] for r in events if r['kind']=='masked_scan']
    report['masked_scan_count'] = len(masks)
    if masks:
        report['max_missing_rays'] = max(masks)
    rows = []
    particles = None
    block = []
    by_phase = {}
    for event in events:
        v = event['values']
        if event['kind']=='particles':
            particles = v['count']
        if event['kind']!='amcl_pose' or event['wall']<init['wall'] or v['stamp']<init['sim']:
            continue
        t = v['stamp']
        ref = interpolate_pose(ticks,truth_poses,t,max_gap=.15)
        if ref is None:
            continue
        ref = compose_pose(report['world_to_map'],ref)
        estimate = v['pose']
        dx,dy = estimate[0]-ref[0],estimate[1]-ref[1]
        dt = t-init['sim']
        phase = 'passive' if dt<1. else 'stationary' if t<end else 'movement_and_hold'
        if reseed and t>=reseed['sim']:
            phase = 'reseed'
        segment = phase
        for pulse in pulses:
            if pulse['start']<=t<=pulse['end']:
                segment = 'command' if pulse['cancel'] is None or t<pulse['cancel'] else 'stop_observation'
                break
        scan = scans.get(t)
        frame = scan['frame'] if scan else ''
        chain = frame
        for _ in range(len(static)):
            if chain not in static:
                break
            chain = static[chain]
        tf_ok = chain=='base_link' and all(interpolate_pose(*p,t,max_gap=.25) is not None for p in dynamic)
        row = dict(stamp=t, elapsed_sim_s=dt, phase=phase, segment=segment, pub_wall_s=event['wall']-init['wall'],
                   position_error_m=math.hypot(dx,dy), yaw_error_rad=abs(wrap(estimate[2]-ref[2])),
                   x=estimate[0],y=estimate[1],yaw=estimate[2],ref_x=ref[0],ref_y=ref[1],ref_yaw=ref[2],
                   var_x=v['covariance'][0],var_y=v['covariance'][7],var_yaw=v['covariance'][35],
                   particles=particles, scan_frame=frame, ray_count=len(scan['ranges']) if scan else None,
                   pose_frame=v['frame'], scan_tf_resolved=tf_ok)
        rows.append(row)
        by_phase.setdefault(phase,[]).append(row)
        good = row['position_error_m']<=.15 and row['yaw_error_rad']<=.15
        if not good or (block and t-block[-1]['stamp']>.60):
            block = []
        if block and (block[-1]['phase']=='reseed')!=(phase=='reseed'):
            block = []
        if good and (t<end or phase=='reseed'):
            block.append(row)
            epoch = reseed if phase=='reseed' else init
            if len(block)>=4 and t-block[0]['stamp']>=1. and t-epoch['sim']<=8.:
                prefix = 'reseed_' if phase=='reseed' else ''
                report.setdefault(prefix+'convergence_sim_s',t-epoch['sim'])
                report.setdefault(prefix+'convergence_wall_s',event['wall']-epoch['wall'])
    report['scored_poses'] = len(rows)
    report['scored_command_poses'] = sum(r['segment']=='command' for r in rows)
    report['scored_stop_observation_poses'] = sum(r['segment']=='stop_observation' for r in rows)
    report['first_estimate_sim_s'] = rows[0]['elapsed_sim_s'] if rows else None
    report['scored_pose_scan_tf_resolved'] = sum(r['scan_tf_resolved'] for r in rows)
    for phase, observations in by_phase.items():
        anchor = observations[0]
        report[phase] = dict(count=len(observations),
            peak_pose_excursion_m=max(math.hypot(r['x']-anchor['x'],r['y']-anchor['y']) for r in observations),
            peak_pose_excursion_rad=max(abs(wrap(r['yaw']-anchor['yaw'])) for r in observations),
            median_particles=quantile([r['particles'] for r in observations if r['particles'] is not None],.50),
            final_variances=[observations[-1][key] for key in ('var_x','var_y','var_yaw')])
        for key in ('position_error_m','yaw_error_rad'):
            for label, q in [('median',.50),('p95',.95),('worst',1.)]:
                report[phase][label+'_'+key] = quantile([r[key] for r in observations],q)
    if 'convergence_sim_s' in report:
        settled = [r for r in rows if r['stamp']<end and r['elapsed_sim_s']>=report['convergence_sim_s']]
        anchor = settled[0]
        report['settled_stationary'] = dict(count=len(settled),
            peak_position_change_m=max(math.hypot(r['x']-anchor['x'],r['y']-anchor['y']) for r in settled),
            peak_yaw_change_rad=max(abs(wrap(r['yaw']-anchor['yaw'])) for r in settled))
    propagated = []
    if pulses:
        tolerance = report.get('transform_tolerance_s',.20)
        for t in sorted(scans):
            pulse = next((p for p in pulses if p['start']<=t<=p['end']),None)
            if pulse is None:
                continue
            # Upstream AMCL dates map -> odom at scan stamp + transform tolerance.
            mapped = interpolate_pose(*dynamic[0],t+tolerance,max_gap=.22)
            odom = interpolate_pose(*dynamic[1],t,max_gap=.15)
            ref = interpolate_pose(ticks,truth_poses,t,max_gap=.15)
            if any(p is None for p in (mapped,odom,ref)):
                continue
            ref = compose_pose(report['world_to_map'],ref)
            estimate = compose_pose(mapped,odom)
            propagated.append(dict(stamp=t,elapsed_sim_s=t-init['sim'],x=estimate[0],
                y=estimate[1],yaw=estimate[2],ref_x=ref[0],ref_y=ref[1],ref_yaw=ref[2],
                segment='command' if pulse['cancel'] is None or t<pulse['cancel'] else 'stop_observation',
                position_error_m=math.hypot(estimate[0]-ref[0],estimate[1]-ref[1]),
                yaw_error_rad=abs(wrap(estimate[2]-ref[2]))))
    if propagated:
        with (folder/'propagated_tf.csv').open('w') as out:
            writer = csv.DictWriter(out,fieldnames=list(propagated[0]))
            writer.writeheader()
            writer.writerows(propagated)
        for segment in ('command','stop_observation'):
            selected = [r for r in propagated if r['segment']==segment]
            summary = {'count':len(selected)}
            for key in ('position_error_m','yaw_error_rad'):
                summary['p95_'+key] = quantile([r[key] for r in selected],.95)
                summary['worst_'+key] = quantile([r[key] for r in selected],1.)
            report['tf_'+segment] = summary
    report['stationary_gate'] = (report['complete'] and report['map_tf_unique']
                                 and report['odom_tf_unique'] and 'convergence_sim_s' in report)
    if report['requested_pulses']:
        report['phase3_pulses_within_targets'] = sum(p['confirmed'] and p['stop_sim_s']<=1.3
            and p['stop_path_m']<=.03 for p in report['pulses'])
        moving = by_phase.get('movement_and_hold',[])
        report['movement_gate'] = bool(report['complete'] and not report['faults']
            and len(report['pulses'])==report['requested_pulses'] and report['scored_command_poses']
            and all(quantile([r[key] for r in moving],.95)<=.2 and
                    quantile([r[key] for r in moving],1.)<=.3
                    for key in ('position_error_m','yaw_error_rad')))
    return report, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    summary, plotted = {}, {}
    for folder in sorted({p.parent for name in ('plan.txt','report.json') for p in args.root.glob('*/'+name)}):
        if not (folder/'report.json').is_file():
            summary[folder.name] = dict(complete=False,error='Runner did not produce a report')
            continue
        try:
            result, rows = score(folder)
        except (OSError, EOFError, ValueError) as error:
            summary[folder.name] = dict(complete=False,error='Could not score recorded data: '+repr(error))
            continue
        summary[folder.name] = result
        if not rows:
            continue
        plotted[folder.name] = rows
        with (folder/'poses.csv').open('w') as out:
            writer = csv.DictWriter(out,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    (args.root/'summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
    colors = ('#17599a','#a61c27','#19774d','#a14b08','#6a49a5','#007887','#555555')
    for group in ('simple-local','realistic-local','motion','simple-robustness','realistic-robustness'):
        if group=='motion':
            names = [n for n in plotted if n.replace('-retry','').replace('-final','').endswith(('-motion','-motion-repeat','-gyro')) or n=='pilot-live']
        elif group.endswith('-robustness'):
            room = group.split('-')[0]
            names = [n for n in plotted if n.startswith(room+'-') and
                     n.replace('-retry','').replace('-final','').endswith(('-wrong','-global','-mask','-changed','-reseed'))]
        else:
            names = [n for n in plotted if n.startswith(group)]
        for metric, unit in [('position_error_m','m'),('yaw_error_rad','rad')]:
            lines = [(n,colors[i % len(colors)],[(r['elapsed_sim_s'],r[metric]) for r in plotted[n]])
                     for i,n in enumerate(names)]
            if lines:
                finish = max(pairs[-1][0] for _,_,pairs in lines)
                lines.append(('Stationary gate','#111111',[(0,.15),(finish,.15)]))
                graph(args.root/('{}.{}.svg'.format(group,metric)),
                      '{} · {} error ({}) vs simulation seconds'.format(group,metric.split('_')[0],unit),lines)


if __name__=='__main__':
    main()
