#!/usr/bin/env python3
"""Re-evaluate archived NavFn routes without supplying geometry to the guard."""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image
import yaml

from evaluate_qualification import graph
from navigation_geometry import clearance, dense, survey
from swept_path import Grid, validate


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def occupancy(package, registration):
    meta=package/registration['map']
    desc=yaml.safe_load(meta.read_text())
    image=np.flipud(np.asarray(Image.open(str(meta.parent/desc['image'])).convert('L')))
    return Grid(image<250,image.shape[1],image.shape[0],desc['resolution'],desc['origin'][:2])


def run(package,data,output,registrations):
    rows=[]
    for case in sorted(data.iterdir()):
        if not (case/'global.csv').is_file():
            continue
        report=json.loads((case/'report.json').read_text())
        if report.get('mode')=='virtual':
            continue
        room=report['world']
        registration=registrations[room]
        alignment=registration['world_to_map']
        boxes=survey(package,room)
        grid=occupancy(package,registration)
        paths={}
        for r in read(case/'path_points.csv'):
            paths.setdefault(r['case'],[]).append([float(r['x']),float(r['y'])])
        for record in read(case/'global.csv'):
            name=record['case']
            if name not in paths or name in ('tall','low','close-block','after-obstacle-move'):
                continue
            p=np.array(paths[name])
            samples=dense(p)
            start=time.monotonic()
            route=np.c_[p,np.zeros(len(p))]
            clear=validate(route,[grid])
            ms=(time.monotonic()-start)*1000
            nearby=min(boxes,key=lambda box:clearance(samples,[box],alignment))
            surveyed=clearance(samples,[nearby],alignment)
            perturb=[clearance(samples,boxes,(alignment[0]+dx,alignment[1]+dy,alignment[2]+yaw))
                     for dx,dy,yaw in ((.02,0,0),(-.02,0,0),(0,.02,0),(0,-.02,0),(0,0,.02),(0,0,-.02))]
            rows.append(dict(run=case.name,case=name,room=room,accepted=clear>0,
                swept_raster_lower_bound_m=clear,survey_clearance_m=surveyed,
                nearest_geometry=nearby[0],endpoint_inflated_cost=record['goal_cost'],
                survey_registration_probe_min_m=min(perturb),survey_registration_probe_max_m=max(perturb),
                path_m=record['path_m'],validation_wall_ms=ms))
    if not rows:
        raise ValueError('No archived plans')
    with (output/'archived-route-audit.csv').open('w') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    graph(output/'archived-clearance.svg','Archived routes · conservative clearance (m) by route index',[
        ('Saved raster','#245890',[(i+1,r['swept_raster_lower_bound_m']) for i,r in enumerate(rows)]),
        ('World survey','#ac483d',[(i+1,r['survey_clearance_m']) for i,r in enumerate(rows)]),
        ('Rejection boundary','#333333',[(1,0.),(len(rows),0.)])])


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source',type=Path)
    cli.add_argument('output',type=Path)
    args=cli.parse_args()
    package=Path(__file__).resolve().parents[1]
    maps=yaml.safe_load((package/'config/localization_maps.yaml').read_text())
    run(package,args.source,args.output,maps)


if __name__=='__main__':
    main()
