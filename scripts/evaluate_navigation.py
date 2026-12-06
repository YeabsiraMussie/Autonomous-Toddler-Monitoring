#!/usr/bin/env python3
"""Summarize measured navigation runs and plot actual planner output."""
import argparse
import csv
import json
import math

from pathlib import Path

from PIL import Image, ImageDraw
import yaml

from evaluate_qualification import graph


STATIC={'short','short-repeat','long','around-furniture','near-obstacle','southeast',
        'narrow-or-occluded','outside','occupied','unknown','independent-start-a',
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


def run(folder, package):
    file=folder/'report.json'
    report=json.loads(file.read_text()) if file.is_file() else dict(complete=False,error='No final runtime report')
    stats=dict(runtime=report)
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
    stats.update(global_static_attempts=len(static),
        global_free_attempts=len(free),
        global_free_returned=sum(r['navfn_returned']=='True' for r in free),
        global_invalid_attempts=len(invalid),
        global_invalid_returned=sum(r['navfn_returned']=='True' for r in invalid),
        p95_plan_wall_s=quantile([float(r['wall_s']) for r in static],.95),
        min_clearance_m=min((float(r['clearance_m']) for r in accepted),default=None),
        clearance_at_least_80mm=sum(float(r['clearance_m'])>=.08 for r in accepted),
        surveyed_collision_paths=sum(float(r['clearance_m'])<0 for r in accepted),
        surveyed_paths_touching_unknown_or_occupied=sum(int(r['touches_unknown_or_occupied'])>0 for r in accepted),
        worst_endpoint_m=max((float(r['endpoint_error_m']) for r in accepted),default=None),
        repeat_identical=bool(paths.get('short')) and paths.get('short')==paths.get('short-repeat'),
        goals=goals)
    events=folder/'events.json'
    if events.is_file():
        stats['costmap_responses']=[r['data'] for r in json.loads(events.read_text())
                                    if r['event']=='costmap_response']
    maps=yaml.safe_load((package/'config/localization_maps.yaml').read_text())
    selected={k:v for k,v in paths.items() if k in STATIC}
    if selected:
        path_image(folder/'global-paths.png',selected,package/maps[report['world']]['map'])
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
            clear=[(j+1,float(r['clearance_m'])) for j,r in enumerate(rows) if r['clearance_m']]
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
