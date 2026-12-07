#!/usr/bin/env python3
"""Plot and summarize the archived following runs with primitive CSV inputs."""
import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
import math
from pathlib import Path

from evaluate_qualification import graph
from navigation_trial import write_csv


def read(path):
    if not path.exists():
        return []
    with path.open() as file:
        return list(csv.DictReader(file))


def nearest(rows,stamps,t):
    index=bisect_left(stamps,t)
    if not rows:
        return None
    return min(rows[max(index-1,0):index+1],key=lambda row:abs(float(row['stamp'])-t))


def speed(r):
    return math.hypot(float(r['x']),float(r['y']))


FAULTS={'temporary-occlusion','hazard-active','hazard-stationary','confidence-drop','confidence-intermittent',
        'delayed-observation','image-only','conflicting-id','localization-uncertain','sensor-loss',
        'hazard-planning','hazard-replacement-window','publisher-silence','departed','hazard-reacquire',
        'target-restored-under-hazard','furniture-occlusion','invalid-coordinate'}


def summarize(folder):
    report=folder/'report.json'
    outcome=json.loads(report.read_text()) if report.exists() else dict(complete=False,error='No runtime report')
    states=read(folder/'states.csv')
    events=read(folder/'events.csv')
    commands=read(folder/'commands.csv')
    pose=read(folder/'pose.csv')
    target=read(folder/'reference-target.csv')
    if not states:
        return dict(runtime=outcome)
    pose_ts=[float(r['stamp']) for r in pose]
    truth_ts=[float(r['stamp']) for r in target]
    goals=[r for r in events if r['event']=='goal']
    finals={r['id']:r for r in events if r['event']=='result'}
    controls=[r for r in events if r['event'] in ('control','intervention')]
    timings=[]
    for k,event in enumerate(controls):
        name=event['case']
        if name not in FAULTS and name!='reacquisition':
            continue
        start=float(event['stamp'])
        end=float(controls[k+1]['stamp']) if k+1<len(controls) else math.inf
        window=[r for r in commands if start<=float(r['stamp'])<end]
        before=[r for r in states if float(r['stamp'])<start]
        active=before[-1]['goal_id'] if before else ''
        sent=[r for r in goals if r['case']==name and start<=float(r['stamp'])<end]
        cancel=next((float(r['stamp'])-start for r in events if r['event']=='cancel' and
                     r['id']==active and start<=float(r['stamp'])<end),None)
        loss=next((float(r['stamp'])-start for r in states if r['state']=='target_lost' and
                    start<=float(r['stamp'])<end),None)
        nonzero=[float(r['stamp'])-start for r in window if speed(r)>0 or float(r['yaw'])]
        timings.append(dict(case=name,active_before=bool(active),cancel_s=cancel,target_lost_s=loss,
            new_goals=len(sent),first_goal_s=float(sent[0]['stamp'])-start if sent else None,
            last_nonzero_s=max(nonzero,default=None),nonzero_after_650ms=sum(t>=.65 for t in nonzero)))
    completion=[]
    for g in goals:
        result=finals.get(g['id'])
        if not result or result['code']!='3':
            continue
        t=float(result['stamp'])
        p=nearest(pose,pose_ts,t)
        ref=nearest(target,truth_ts,t)
        actual=math.hypot(float(p['x'])-float(ref['x']),float(p['y'])-float(ref['y'])) if p and ref else None
        pos_error=math.hypot(float(p['x'])-float(g['x']),float(p['y'])-float(g['y'])) if p else None
        completion.append(dict(case=g['case'],observation_position_error_m=pos_error,target_distance_m=actual,
                               target_distance_error_m=abs(actual-1.) if actual is not None else None))
    paired=[]
    for p in pose:
        t=float(p['stamp'])
        r=nearest(target,truth_ts,t)
        if r and p['case']==r['case'] and abs(float(r['stamp'])-t)<=.15 and p['case']!='startup':
            paired.append((t,math.hypot(float(p['x'])-float(r['x']),float(p['y'])-float(r['y']))))
    if commands:
        start=float(commands[0]['stamp'])
        graph(folder/'validated-speed.svg','Validated linear speed (m/s) against elapsed reference seconds',[
            ('Validated speed','#255984',[(float(r['stamp'])-start,speed(r)) for r in commands])])
    if paired:
        graph(folder/'target-range.svg','Reference-center separation (m) against elapsed seconds',[
            ('Synthetic truth separation','#255984',[(t-paired[0][0],d) for t,d in paired]),
            ('Desired range','#964a42',[(0,1.),(paired[-1][0]-paired[0][0],1.)])])
    write_csv(folder/'fault-timings.csv',timings)
    counts=Counter(r['state'] for r in states)
    transitions=Counter(b['state'] for a,b in zip(states,states[1:]) if a['state']!=b['state'])
    return dict(runtime=outcome,states=counts,state_entries=transitions,goal_count=len(goals),
        goals_per_minute=60*len(goals)/outcome['wall_s'] if outcome.get('wall_s') else None,
        minimum_goal_interval_s=min((float(b['stamp'])-float(a['stamp']) for a,b in zip(goals,goals[1:])),default=None),
        replacement_transitions=sum(b['reason']=='replacing_goal' and a['reason']!=b['reason']
                                    for a,b in zip(states,states[1:])),
        planner_events=Counter(r['event'] for r in events if r['event'].startswith(('planning_window','replacement_'))),
        action_results=Counter(r['code'] for r in finals.values()),completion=completion,faults=timings,
        validated_over_limit=sum(speed(r)>.025 or abs(float(r['yaw']))>.12 for r in commands),
        validated_reverse_or_pure_spin=sum(float(r['x'])<0 or
            speed(r)==0 and float(r['yaw'])!=0 for r in commands),
        minimum_target_separation_m=min((d for _,d in paired),default=None))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root',type=Path)
    args=cli.parse_args()
    summary={p.parent.name:summarize(p.parent) for p in sorted(args.root.glob('*/plan.txt'))}
    (args.root/'summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')


if __name__=='__main__':
    main()
