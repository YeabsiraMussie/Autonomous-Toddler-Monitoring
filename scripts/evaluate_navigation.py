#!/usr/bin/env python3
"""Summarize measured navigation runs and plot actual planner output."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree
import yaml

from evaluate_qualification import graph
from navigation_geometry import RADIUS, clearance, dense, survey


STATIC={'short','short-repeat','long','around-furniture','near-obstacle','southeast',
        'narrow-or-occluded','outside','outside-grid','occupied','unknown','independent-start-a',
        'independent-start-b','independent-heading'}
COLORS=['#195697','#973046','#147159','#9b5908','#613f91','#356b77','#535353']


def csv_rows(path):
    if not path.exists():
        return []
    with path.open() as stream:
        return list(csv.DictReader(stream))


def quantile(values, q):
    return sorted(values)[math.ceil(q*len(values))-1] if values else None


def path_image(out, points, source):
    meta=yaml.safe_load(source.read_text())
    image=Image.open(str(source.parent/meta['image'])).convert('RGB')
    image=image.resize((image.width*3,image.height*3),Image.NEAREST)
    draw=ImageDraw.Draw(image)
    ox,oy,_=meta['origin']
    for i,(name,path) in enumerate(points.items()):
        if name=='short-repeat':
            continue
        pix=[((x-ox)/meta['resolution']*3,image.height-(y-oy)/meta['resolution']*3) for x,y in path]
        color=COLORS[i%len(COLORS)]
        if len(pix)>1:
            draw.line(pix,fill=color,width=3)
        x,y=pix[-1]
        draw.ellipse((x-4,y-4,x+4,y+4),fill=color)
        draw.text((x+6,y),name,fill=color)
    image.save(str(out))


def raster_audit(points, source):
    """Compare the swept diagnostic disk to known raster cells."""
    meta=yaml.safe_load(source.read_text())
    data=np.flipud(np.asarray(Image.open(str(source.parent/meta['image'])).convert('L')))
    step=meta['resolution']
    ox,oy=meta['origin'][:2]
    rows,cols=np.where(data<250)
    centers=np.c_[ox+(cols+.5)*step,oy+(rows+.5)*step]
    tree=cKDTree(centers)
    audit={}
    for name,samples in points.items():
        overlap=0
        for p in samples:
            near=tree.query_ball_point(p,RADIUS+step/math.sqrt(2))
            delta=np.maximum(np.abs(centers[near]-p)-step/2,0.)
            overlap+=int(np.any(np.linalg.norm(delta,axis=1)<RADIUS))
        audit[name]=overlap
    return audit


def run(folder, package):
    file=folder/'report.json'
    report=json.loads(file.read_text()) if file.is_file() else dict(complete=False,error='No final runtime report')
    scans=csv_rows(folder/'scan_timing.csv')
    stats=dict(runtime=report,forwarded_scan_count=len(scans),
               max_nan_rays=max((int(r['nan']) for r in scans),default=0))
    rows=csv_rows(folder/'global.csv')
    goals=csv_rows(folder/'goals.csv')
    paths={}
    for r in csv_rows(folder/'path_points.csv'):
        paths.setdefault(r['case'],[]).append((float(r['x']),float(r['y'])))
    if not rows:
        return stats, []
    static=[r for r in rows if r['case'] in STATIC]
    accepted=[r for r in static if r['navfn_returned']=='True']
    free=[r for r in static if int(r['goal_cell'])==0]
    invalid=[r for r in static if int(r['goal_cell'])!=0]
    maps=yaml.safe_load((package/'config/localization_maps.yaml').read_text())
    registration=maps[report['world']]
    alignment=registration['world_to_map']
    boxes=survey(package,report['world'])
    samples={k:dense(np.asarray(v)) for k,v in paths.items()}
    audited={k:clearance(v,boxes,alignment) for k,v in samples.items()}
    stats['surveyed_clearance_by_case_m']=audited
    raster=raster_audit(samples,package/registration['map'])
    stats['raster_disk_overlap_samples_by_case']=raster
    stats['static_paths_with_raster_disk_overlap']=sum(raster[r['case']]>0 for r in accepted)
    accepted_clearances=[audited[r['case']] for r in accepted]
    stats.update(global_static_attempts=len(static),
        global_free_attempts=len(free),
        global_free_returned=sum(r['navfn_returned']=='True' for r in free),
        global_invalid_attempts=len(invalid),
        global_invalid_returned=sum(r['navfn_returned']=='True' for r in invalid),
        p95_plan_wall_s=quantile([float(r['wall_s']) for r in static],.95),
        min_clearance_m=min(accepted_clearances,default=None),
        clearance_at_least_80mm=sum(v>=.08 for v in accepted_clearances),
        surveyed_collision_paths=sum(v<0 for v in accepted_clearances),
        surveyed_paths_touching_unknown_or_occupied=sum(int(r['touches_unknown_or_occupied'])>0 for r in accepted),
        worst_endpoint_m=max((float(r['endpoint_error_m']) for r in accepted),default=None),
        repeat_identical=bool(paths.get('short')) and paths.get('short')==paths.get('short-repeat'),
        goals=goals)
    events=folder/'events.json'
    if events.is_file():
        records=json.loads(events.read_text())
        stats['costmap_responses']=[r['data'] for r in records if r['event']=='costmap_response']
        artificial={}
        for event in records:
            if event['event']!='spawn':
                continue
            block=event['data']
            name=block['case']
            points=paths.get(name)
            if not points:
                continue
            x,y=block['world_xy']
            size,z=block['size'],block['height']
            shape=(name,'obstacle',np.array([x,y,z/2,0.]),np.array([size/2,size/2,z/2]))
            artificial[name]=clearance(dense(np.asarray(points)),[shape],alignment)
        stats['inserted_obstacle_clearance_by_case_m']=artificial
        paths_log=json.loads((folder/'paths.json').read_text())
        replan={}
        for origin in records:
            if origin['event']!='intervention':
                continue
            t=origin['sim']
            case=origin['data']
            prior=[p for p in paths_log if p['kind']=='global' and p['points'] and p['sim']<t]
            cancel=next((r['sim'] for r in records if r['event']=='cancel_goal' and
                         r['data']==case and r['sim']>=t),None)
            if prior and cancel is not None:
                changed=next((p['sim']-t for p in paths_log if t<=p['sim']<cancel and
                              p['kind']=='global' and p['points'] and p['points']!=prior[-1]['points']),None)
                replan[case]=changed
        stats['first_changed_plan_after_intervention_sim_s']=replan
    costmaps=csv_rows(folder/'costmap_timing.csv')
    rates={}
    for layer in ('global_grid','local_grid'):
        t=[float(r['stamp']) for r in costmaps if r['layer']==layer]
        intervals=[b-a for a,b in zip(t,t[1:]) if b>a]
        if intervals:
            rates[layer]=1/statistics.median(intervals)
    stats['median_costmap_publish_hz_sim']=rates
    selected={k:v for k,v in paths.items() if k in STATIC}
    if selected:
        path_image(folder/'global-paths.png',selected,package/registration['map'])
    return stats, static


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    args=parser.parse_args()
    package=Path(__file__).resolve().parents[1]
    scores={}
    latency, clearance=[],[]
    for i,folder in enumerate(sorted(p.parent for p in args.root.glob('*/plan.txt'))):
        stats, rows=run(folder,package)
        scores[folder.name]=stats
        color=COLORS[i%len(COLORS)]
        if rows:
            latency.append((folder.name,color,[(j+1,1000*float(r['wall_s'])) for j,r in enumerate(rows)]))
            audited=stats['surveyed_clearance_by_case_m']
            clear=[(j+1,audited[r['case']]) for j,r in enumerate(rows) if r['case'] in audited]
            if clear:
                clearance.append((folder.name,color,clear))
        velocity=csv_rows(folder/'velocity.csv')
        if velocity:
            start=float(velocity[0]['sim'])
            plots=[]
            for label,key,col in [('planar speed','x',COLORS[0]),('lateral','y',COLORS[1]),('yaw','yaw',COLORS[2])]:
                vals=[(float(r['sim'])-start,math.hypot(float(r['x']),float(r['y'])) if key=='x' else
                       float(r[key])) for r in velocity]
                plots.append((label,col,vals))
            graph(folder/'diagnostic-velocity.svg','Diagnostic output across goals · time (s), linear (m/s), yaw (rad/s)',plots)
    if latency:
        graph(args.root/'planning-latency.svg','NavFn wall latency (ms) by attempt index',latency)
    if clearance:
        graph(args.root/'surveyed-clearance.svg','Conservative disk clearance (m) by attempt index',clearance)
    (args.root/'summary.json').write_text(json.dumps(scores,indent=2,sort_keys=True)+'\n')


if __name__=='__main__':
    main()
