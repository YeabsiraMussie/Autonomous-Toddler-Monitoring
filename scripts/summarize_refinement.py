#!/usr/bin/env python3
"""Summarize recorded refinement decisions and draw measured velocity traces."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

from evaluate_qualification import graph


def rows(path):
    if not path.exists():
        return []
    with path.open() as stream:
        return list(csv.DictReader(stream))


def nonzero(row):
    return any(float(row[k]) for k in ('x','y','yaw'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    result={}
    direction=[]
    for folder in sorted(p.parent for p in args.output.glob('*/plan.txt')):
        path=folder/'report.json'
        run=json.loads(path.read_text()) if path.exists() else dict(complete=False,error='Missing runtime report')
        guard=rows(folder/'guard.csv')
        validated=rows(folder/'validated.csv')
        raw=rows(folder/'velocity.csv')
        global_plans=rows(folder/'global.csv')
        events=json.loads((folder/'events.json').read_text()) if (folder/'events.json').exists() else []
        goals=rows(folder/'goals.csv')
        counts=Counter(r['reason'] for r in guard)
        interventions={}
        for event in rows(folder/'interventions.csv'):
            case=event['case']
            start=float(event['stamp'])
            cut=next((e['sim'] for e in events if e['event']=='cancel_goal' and e['data']==case
                      and e['sim']>=start),start)
            during=[v for v in validated if start<=float(v['sim'])<=cut]
            first=next((float(v['sim'])-start for v in during if not nonzero(v)),None)
            last=max((float(v['sim'])-start for v in during if nonzero(v)),default=None)
            interventions[case]=dict(first_zero_s=first,last_nonzero_s=last,after_800ms=sum(
                nonzero(v) for v in during if float(v['sim'])>=start+.8))
        raw_excess=sum(math.hypot(float(v['x']),float(v['y']))>.025 or abs(float(v['yaw']))>.12 for v in raw)
        valid_excess=sum(math.hypot(float(v['x']),float(v['y']))>.025 or abs(float(v['yaw']))>.12 for v in validated)
        clear=[float(v['clearance_m']) for v in guard if v['clearance_m'] and v['reason']=='accepted']
        result[folder.name]=dict(runtime=run,guard_reasons=counts,raw_samples=len(raw),
            raw_limit_excess=raw_excess,validated_samples=len(validated),validated_limit_excess=valid_excess,
            minimum_accepted_clearance_m=min(clear) if clear else None,interventions=interventions,
            goals=goals,global_returned=sum(v['navfn_returned']=='True' for v in global_plans),
            global_attempts=len(global_plans),max_plan_ms=max([1000*float(v['wall_s']) for v in global_plans]+[0]))
        if folder.name.startswith(('simple-heldout','realistic-route-replay')) and raw and validated:
            start=float(validated[0]['sim'])
            curves=[]
            for name,color,samples in [('Raw speed','#97433e',raw),('Validated speed','#255b86',validated)]:
                curves.append((name,color,[(float(v['sim'])-start,math.hypot(float(v['x']),float(v['y'])))
                                           for v in samples]))
            graph(folder/'command-trace.svg','Planar speed (m/s) vs elapsed reference time (s)',curves)
        if folder.name.endswith(('restricted','holonomic','directional')) and goals:
            direction.append((folder.name,goals[0]))
    if direction:
        series=[]
        for field,label,color in [('validated_peak_x','Forward','#255b86'),
                                 ('validated_peak_abs_y','Lateral magnitude','#97433e')]:
            series.append((label,color,[(i+1,1000*float(g[field])) for i,(_,g) in enumerate(direction)]))
        graph(args.output/'directional-probes.svg','Peak validated component (mm/s) by probe index',series)
    (args.output/'summary.json').write_text(json.dumps(dict(runs=result,
        directional_probe_order=[k for k,_ in direction]),indent=2,sort_keys=True)+'\n')


if __name__=='__main__':
    main()
