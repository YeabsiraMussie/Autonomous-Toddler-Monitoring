#!/usr/bin/env python3
"""Report physical movement and post-stop hold durations from Gazebo trial traces."""
import argparse
import csv
import gzip
import json
import math
from pathlib import Path

FIELDS=('mode','confirmed','motion_applied','primary_response','stop_sim_s','stop_path_m',
        'max_directed_motion','directed_unit','stationary_observed_sim_s','loss_to_timeout_wall_s')


def read_trial(path):
    result=json.loads((path/'trial.json').read_text())
    with gzip.open(str(path/'trial.jsonl.gz'),'rt') as file:
        events=[json.loads(line) for line in file]
    start=next(r for r in events if r['kind']=='trial_start')
    request=next(r for r in events if r['kind']=='stop_request')
    end=next(r for r in events if r['kind']=='observation_end')
    body=[r for r in events if r['kind']=='body' and start['wall']<=r['wall']<=request['wall']]
    origin=body[0]['values']
    mode=result['mode']
    def displacement(point):
        dx,dy=point[0]-origin[0],point[1]-origin[1]
        heading=origin[3]
        if mode=='rotate':
            return math.atan2(math.sin(point[3]-heading),math.cos(point[3]-heading))
        if mode=='lateral':
            return -dx*math.sin(heading)+dy*math.cos(heading)
        return (dx*math.cos(heading)+dy*math.sin(heading))*(-1 if mode=='backward' else 1)
    stopped=result['stop_sim_s']
    relevant_status=[r for r in events if r['kind']=='status'
                     and request['wall']<=r['wall']<=end['wall']]
    response=next((r['values']['reason'] for r in relevant_status
                   if r['values']['phase']=='draining'),None)
    post_stop_rows=[r for r in events if r['kind']=='body' and request['wall']<=r['wall']<=end['wall']]
    post_stop_joints=[r for r in events if r['kind']=='joints' and request['wall']<=r['wall']<=end['wall']]
    latest_feedback=min(post_stop_rows[-1]['sim'],post_stop_joints[-1]['sim'])
    out=dict(mode=path.name,confirmed=result['confirmed'],motion_applied=result['motion_applied'],
             primary_response=response,stop_sim_s=stopped,stop_path_m=result['stop_path_m'],
             max_directed_motion=max(displacement(r['values']) for r in body),
             directed_unit='rad' if mode=='rotate' else 'm',
             stationary_observed_sim_s=latest_feedback-(request['sim']+stopped)
             if stopped is not None else None)
    if mode=='disconnect':
        timeout = next((r for r in relevant_status if r['values']['reason']=='timeout'),None)
        if timeout:
            last_input=max(r['wall'] for r in events if r['kind']=='input'
                           and start['wall']<=r['wall']<=timeout['wall'])
            out['loss_to_timeout_wall_s']=timeout['wall']-last_input
    return out


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    order=('forward','backward','lateral','rotate','estop','disconnect','gui-forward')
    with args.output.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=FIELDS,lineterminator='\n')
        writer.writeheader()
        for name in order:
            row=read_trial(args.runs/name)
            writer.writerow({k:round(v,6) if isinstance(v,float) else v for k,v in row.items()})


if __name__=='__main__':
    main()
