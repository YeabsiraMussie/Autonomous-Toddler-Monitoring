#!/usr/bin/env python3
"""Offline incremental planar scan registration. Truth enters only scoring."""
import argparse
import json
import math
import statistics
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from evaluate_qualification import body_pose, graph, pose_stream, read_rows, relative, write_csv
from qualification_metrics import interpolate_pose, wrap


GAINS = (.5493668044383848, .885404071875796, .16610440152356887)
LIDAR_X_M = -.023  # Checked-in fixed lidar_joint, aligned with base planar axes.


def rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray(points).dot(((c, s), (-s, c)))


def scan_points(scan):
    ranges = np.array([value if value is not None else np.nan for value in scan['ranges']])
    angles = scan['angle_min'] + np.arange(len(ranges))*scan['angle_increment']
    points = np.column_stack((ranges*np.cos(angles)+LIDAR_X_M, ranges*np.sin(angles)))
    points[(ranges < scan['range_min']) | (ranges >= scan['range_max'])] = np.nan
    return points


def match(previous, current, yaw_hint=None):
    """Solve for the new base in the previous base frame."""
    tangent = previous[2:] - previous[:-2]
    width = np.linalg.norm(tangent, axis=1)
    valid = ((width > .002) & (width < .16) & np.isfinite(previous[1:-1]).all(axis=1))
    reference = previous[1:-1][valid]
    current = current[np.isfinite(current).all(axis=1)]
    if min(len(reference), len(current)) < 45:
        return None
    normals = tangent[valid][:, ::-1]*[-1, 1]/width[valid, None]
    tree = cKDTree(reference)
    angle = 0. if yaw_hint is None else yaw_hint
    shift = np.zeros(2)
    for _ in range(12):
        rotated = rotate(current, angle)
        query = rotated+shift
        distance, indices = tree.query(query)
        keep = distance < .12
        if np.count_nonzero(keep) < max(45, .35*len(current)):
            return None
        n = normals[indices[keep]]
        errors = np.sum(n*(reference[indices[keep]]-query[keep]), axis=1)
        matrix = n
        if yaw_hint is None:
            jacobian = rotated[keep][:, ::-1]*[-1, 1]
            matrix = np.column_stack((n, np.sum(n*jacobian, axis=1)))
        weight = np.sqrt(np.minimum(1., .02/np.maximum(abs(errors), .00001)))
        delta, _, rank, singular = np.linalg.lstsq(matrix*weight[:, None], errors*weight, rcond=None)
        if rank < matrix.shape[1] or singular[-1]/singular[0] < .04:
            return None
        shift += delta[:2]
        if yaw_hint is None:
            angle += delta[2]
        if np.linalg.norm(delta) < .0001:
            break
    if np.linalg.norm(shift) > .10 or abs(angle) > .20 or np.median(abs(errors)) > .045:
        return None
    return shift, angle


def integrate_gyro(rows, start, stop):
    # Interpolate both edges and refuse to bridge a missing gyro interval.
    stamps = np.array([row['stamp'] for row in rows])
    if not len(stamps) or stamps[0] > start or stamps[-1] < stop:
        return None
    lo, hi = np.searchsorted(stamps, (start, stop))
    window = stamps[max(0, lo-1):hi+1]
    if len(window) < 2 or max(np.diff(window)) > .05:
        return None
    rates = np.array([row['wz'] for row in rows])
    times = np.r_[start, stamps[lo:hi], stop]
    return float(np.trapz(np.interp(times, stamps, rates), times))


def replay(scans, gyro, source):
    estimates = {k: np.zeros(3) for k in ('scan', 'scan_gyro', 'raw_gyro')}
    first = scans[0]
    previous = scan_points(first)
    last_stamp = first['stamp']
    last_raw = interpolate_pose(*source[:2], last_stamp)
    records = [(last_stamp, {k: tuple(v) for k,v in estimates.items()}, {}, {})]
    for scan in scans[1:]:
        stamp = scan['stamp']
        points = scan_points(scan)
        interval_ok = 0 < stamp-last_stamp <= .25
        dyaw = integrate_gyro(gyro, last_stamp, stamp) if interval_ok else None
        valid, cpu = {}, {}
        for name, hint in (('scan', None), ('scan_gyro', dyaw)):
            begin = time.process_time()
            step = match(previous, points, hint) if interval_ok and (
                name == 'scan' or hint is not None) else None
            cpu[name] = time.process_time()-begin
            valid[name] = step is not None
            if step is not None:
                shift, da = step
                estimates[name][:2] += rotate(shift, estimates[name][2])
                estimates[name][2] += da
            elif hint is not None:
                estimates[name][2] += hint
        raw = interpolate_pose(*source[:2], stamp)
        valid['raw_gyro'] = dyaw is not None and raw is not None and last_raw is not None
        if valid['raw_gyro']:
            shift = relative(raw,last_raw)[:2]
            estimates['raw_gyro'][:2] += rotate(shift, estimates['raw_gyro'][2])
            estimates['raw_gyro'][2] += dyaw
        records.append((stamp, {k: tuple(v) for k,v in estimates.items()}, valid, cpu))
        previous, last_stamp, last_raw = points, stamp, raw
    return records


def evaluate(path, dest):
    rows = read_rows(path)
    scans = {r['values']['stamp']:r['values'] for r in rows if r['kind']=='scan'
             and r['values']['frame']=='lidar_visual_link'}
    start = next((r['sim'] for r in rows if r['kind']=='trial_start'),None)
    end = next((r['sim'] for r in reversed(rows) if r['kind']=='observation_end'),None)
    if start is None or end is None or end <= start:
        raise ValueError('No complete motion observation in one simulation epoch')
    scans = [scans[t] for t in sorted(scans) if start <= t <= end]
    if len(scans)<3:
        raise ValueError('insufficient scans')
    anchor = scans[0]['stamp']
    raw = pose_stream(rows,'odom',anchor)
    stance = pose_stream(rows,'candidate',anchor)
    gyro = sorted((r['values'] for r in rows if r['kind']=='imu' and
                   r['values']['frame']=='base_link'), key=lambda r:r['stamp'])
    predictions = replay(scans,gyro,raw)
    truth = {r['sim']:body_pose(r) for r in rows if r['kind']=='body'}
    ticks = sorted(truth)
    values = [truth[t] for t in ticks]
    origin = interpolate_pose(ticks,values,anchor)
    if origin is None:
        raise ValueError('no truth at evaluation anchor')
    data = []
    last_stance = last_scan = None
    guarded = np.zeros(2)
    for stamp, estimates, valid, cpu in predictions:
        g = interpolate_pose(ticks,values,stamp)
        if g is None:
            continue
        x,y,yaw = relative(g,origin)
        for key,source in (('raw',raw),('stance',stance)):
            current = interpolate_pose(*source[:2],stamp)
            if current is not None and source[2] is not None:
                estimates[key] = relative(current,source[2])
        if 'raw' in estimates:
            estimates['gain'] = tuple(x*f for x,f in zip(estimates['raw'],GAINS))
        sample = dict(t=stamp-anchor, truth_x=x, truth_y=y, truth_yaw=yaw)
        for key,(ex,ey,ea) in estimates.items():
            sample.update({key+'_x':ex,key+'_y':ey,key+'_yaw':ea,
                           key+'_m':math.hypot(ex-x,ey-y),key+'_rad':abs(wrap(ea-yaw))})
        # Cross-check support increments using an independent registration.
        current_stance = estimates.get('stance')
        current_scan = estimates['scan_gyro']
        if valid.get('scan_gyro') and last_stance is not None and current_stance is not None:
            difference = np.subtract(current_stance[:2],last_stance[:2])-np.subtract(
                current_scan[:2],last_scan[:2])
            sample['stance_scan_disagreement_m'] = float(np.linalg.norm(difference))
            sample['stance_scan_flag'] = sample['stance_scan_disagreement_m']>.015
            use_scan = sample['stance_scan_flag']
            guarded += np.subtract(current_scan[:2],last_scan[:2]) if use_scan else np.subtract(
                current_stance[:2],last_stance[:2])
        elif valid.get('scan_gyro') and last_scan is not None:
            guarded += np.subtract(current_scan[:2],last_scan[:2])
        if current_stance is not None:
            sample.update(guarded_x=guarded[0],guarded_y=guarded[1],guarded_yaw=current_scan[2],
                          guarded_m=math.hypot(guarded[0]-x,guarded[1]-y),
                          guarded_rad=abs(wrap(current_scan[2]-yaw)))
        last_stance,last_scan = current_stance,current_scan
        sample.update({k+'_ok':v for k,v in valid.items()})
        sample.update({k+'_cpu_ms':1000*v for k,v in cpu.items()})
        data.append(sample)
    if not data:
        raise ValueError('no truth matches')
    name = path.parent.name+'-'+path.name.split('.')[0]
    write_csv(dest/(name+'.csv'),list(dict.fromkeys(k for row in data for k in row)),data)
    methods = (
        ('raw','Raw','#b33'),('gain','Gain','#458'),('stance','Stance','#795'),
        ('raw_gyro','Raw + gyro','#878'),('scan','Scan','#e83'),('scan_gyro','Scan + gyro','#284'),
        ('guarded','Stance checked by scan','#369'))
    graph(dest/(name+'.svg'),'Time (s) and planar position error (m)',
          [(label,color,[(r['t'],r[key+'_m']) for r in data if key+'_m' in r])
           for key,label,color in methods])
    summary = {}
    for key,_,_ in methods:
        metric = key+'_m'
        matched = [r for r in data if metric in r]
        if matched:
            cpu = [r[key+'_cpu_ms'] for r in matched if key+'_cpu_ms' in r]
            flags = [r[key+'_ok'] for r in matched if key+'_ok' in r]
            summary[key] = dict(
                endpoint_m=matched[-1][metric], endpoint_yaw_rad=matched[-1][key+'_rad'],
                max_m=max(r[metric] for r in matched),
                integral_m_s=sum((a[metric]+b[metric])*.5*(b['t']-a['t'])
                                 for a,b in zip(matched,matched[1:])),
                sample_coverage=len(matched)/len(data),
                valid_updates=sum(flags)/len(flags) if flags else None,
                median_cpu_ms=statistics.median(cpu) if cpu else None)
    flags = [r['stance_scan_flag'] for r in data if 'stance_scan_flag' in r]
    return dict(trial=name, methods=summary, scan_samples=len(data),
                support_cross_check=dict(compared=len(flags), flagged=sum(flags)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('captures',type=Path,nargs='+')
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    results=[]
    for path in args.captures:
        try:
            results.append(evaluate(path,args.output))
        except (ValueError,StopIteration,EOFError,OSError) as error:
            results.append(dict(trial=str(path),error=str(error) or type(error).__name__))
    (args.output/'scan-summary.json').write_text(json.dumps(results,indent=2)+'\n')


if __name__=='__main__':
    main()
