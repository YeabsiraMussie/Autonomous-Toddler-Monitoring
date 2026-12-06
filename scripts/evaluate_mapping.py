#!/usr/bin/env python3
"""Score saved occupancy grids against visible collision geometry and logged truth."""
import argparse
from collections import Counter
import json
import math
import statistics
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
import yaml

from evaluate_qualification import body_pose, graph, read_rows, relative, write_csv
from qualification_metrics import interpolate_pose, wrap


def turn(points, yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.asarray(points).dot(((c,s),(-s,c)))


def compose(a,b):
    x,y=turn(b[:2],a[2])+a[:2]
    return x,y,wrap(a[2]+b[2])


def pose4(node):
    value=[float(x) for x in node.findtext('pose','0 0 0 0 0 0').split()]
    return np.array([value[0],value[1],value[2],value[5]])


def chain(a,b):
    return np.r_[turn(b[:2],a[3])+a[:2],a[2]+b[2],a[3]+b[3]]


def geometry(package, world):
    path=(package/'worlds/playroom.world' if world=='simple' else
          package/'models/realistic_playroom/model.sdf')
    boxes=[]
    envelope=('east','west','north','south','north_west','north_east','south_west',
              'south_east','sill_wall','left_jamb','right_jamb')
    for model in ET.parse(str(path)).getroot().iter('model'):
        for link in model.findall('link'):
            parent=chain(pose4(model),pose4(link))
            for c in link.findall('collision'):
                size=c.findtext('geometry/box/size')
                if not size:
                    continue
                name=c.get('name')
                box=chain(parent,pose4(c))
                label=model.get('name')+'/'+link.get('name')+'/'+name
                boxes.append((label,'wall' if name in envelope else 'obstacle',
                              box,np.array([float(v)*.5 for v in size.split()])))
    return boxes


def cast(origin,angles,boxes):
    rays=np.c_[np.cos(angles),np.sin(angles)]
    distance=np.full(len(rays),np.inf)
    labels=np.full(len(rays),'',dtype=object)
    names=np.full(len(rays),'',dtype=object)
    for name,kind,box,half in boxes:
        if abs(origin[2]-box[2])>half[2]:
            continue
        p=turn(origin[:2]-box[:2],-box[3])
        d=turn(rays,-box[3])
        guard=np.where(abs(d)>1e-10,d,1e-10)
        near=(-half[:2]-p)/guard
        far=(half[:2]-p)/guard
        lo=np.max(np.minimum(near,far),axis=1)
        hi=np.min(np.maximum(near,far),axis=1)
        use=(lo>=.12)&(hi>=lo)&(lo<distance)&(lo<=7.5)
        distance[use]=lo[use]
        labels[use]=kind
        names[use]=name
    return origin[:2]+rays*np.where(np.isfinite(distance),distance,0)[:,None],labels,names


def series(rows, kind, selector=lambda r:True):
    data={}
    for r in rows:
        if r['kind']!=kind or not selector(r):
            continue
        if kind=='body':
            data[r['sim']]=body_pose(r)
        else:
            v=r['values']
            data[v['stamp']]=(v['x'],v['y'],v['yaw'])
    stamps=sorted(data)
    return stamps,[data[t] for t in stamps]


def load_run(folder,package):
    report=json.loads((folder/'report.json').read_text())
    prefix='final' if (folder/'final.yaml').exists() else 'aborted'
    meta=yaml.safe_load((folder/(prefix+'.yaml')).read_text())
    pixels=np.asarray(Image.open(str(folder/meta['image'])).convert('L'))
    resolution=meta['resolution']
    rows=read_rows(folder/'capture.jsonl.gz')
    gt=series(rows,'body')
    odom=series(rows,'tf',lambda r:r['values']['parent']=='odom')
    gm=series(rows,'tf',lambda r:r['values']['parent']=='map')
    body={r['sim']:r['values'] for r in rows if r['kind']=='body'}
    scans=[r['values'] for r in rows if r['kind']=='scan']
    paired=[]
    for scan in scans:
        t=scan['stamp']
        poses=[interpolate_pose(*s,t,max_gap=.2) for s in (gt,gm,odom)]
        if all(p is not None for p in poses):
            paired.append((scan,poses[0],compose(poses[1],poses[2])))
    if len(paired)<2:
        raise ValueError('Insufficient timestamp-aligned scan, truth and TF samples')
    t0=paired[0][0]['stamp']
    ref0,map0=paired[0][1:]
    points=np.column_stack(np.where(pixels<50))
    xy=np.c_[points[:,1]+.5,pixels.shape[0]-points[:,0]-.5]*resolution
    xy=turn(xy,meta['origin'][2])+meta['origin'][:2]
    # Rigid alignment from the first paired pose only. Do not fit the walls.
    occupied=turn(xy-map0[:2],ref0[2]-map0[2])+ref0[:2]
    rr,cc=np.indices(pixels.shape)
    all_xy=np.c_[cc.ravel()+.5,pixels.shape[0]-rr.ravel()-.5]*resolution
    all_xy=turn(all_xy,meta['origin'][2])+meta['origin'][:2]
    all_world=turn(all_xy-map0[:2],ref0[2]-map0[2])+ref0[:2]
    interior=(abs(all_world[:,0])<2.5)&(abs(all_world[:,1])<2.)
    known=(pixels.ravel()<50)|(pixels.ravel()>245)
    tree=cKDTree(occupied)
    expected=geometry(package,report['world'])
    scores=[]
    exposed,represented=Counter(),Counter()
    for scan,truth,mapped in paired:
        t=scan['stamp']
        feedback=body[min(body,key=lambda stamp:abs(stamp-t))]
        z=feedback[2]+.25
        center=compose(truth,(-.023,0.,0.))
        angles=center[2]+scan['angle_min']+np.arange(len(scan['ranges']))*scan['angle_increment']
        hits,kinds,names=cast(np.array([*center[:2],z]),angles,expected)
        delta=relative(mapped,map0)
        actual=relative(truth,ref0)
        entry=dict(sim=t,elapsed=t-t0,truth_x=actual[0],truth_y=actual[1],
                   map_x=delta[0],map_y=delta[1],
                   error_m=math.hypot(delta[0]-actual[0],delta[1]-actual[1]),
                   yaw_error_rad=abs(wrap(delta[2]-actual[2])),approx_scan_z=z,
                   roll=feedback[4],pitch=feedback[5],
                   nonreturn_rays=sum(r is None for r in scan['ranges']))
        valid=names!=''
        close=tree.query(hits[valid])[0]<=.12 if any(valid) else []
        exposed.update(names[valid])
        represented.update(names[valid][close])
        for group in ('wall','obstacle'):
            hit=hits[kinds==group]
            distance=tree.query(hit)[0] if len(hit) else []
            entry[group+'_rays']=len(hit)
            entry[group+'_near_occupied']=int(np.count_nonzero(np.asarray(distance)<=.12))
        scores.append(entry)
    write_csv(folder/'mapping-metrics.csv',list(scores[0]),scores)
    graph(folder/'trajectory-error.svg','Elapsed simulation time (s) and planar error (m)',
          [('Gmapping to Gazebo','#284',[(r['elapsed'],r['error_m']) for r in scores])])
    write_csv(folder/'visible-surfaces.csv',['surface','visible_rays','near_occupied_rays'],
              [dict(surface=name,visible_rays=exposed[name],near_occupied_rays=represented[name])
               for name in sorted(exposed)])
    face={}
    for name,axis,target in [('west',0,-2.5),('east',0,2.5),('south',1,-2.),('north',1,2.)]:
        coordinates=occupied[:,axis]
        keep=(abs(coordinates-target)<.16)&(abs(occupied[:,1-axis])<(1.85 if axis==0 else 2.3))
        if sum(keep)>3:
            face[name]=float(np.median(coordinates[keep]))
    width=face['east']-face['west'] if {'east','west'}<=face.keys() else None
    height=face['north']-face['south'] if {'north','south'}<=face.keys() else None
    counts=report['final_grid']['values']
    grid_events=[r for r in rows if r['kind']=='grid']
    ranges=[]
    for r in rows:
        if r['kind']=='pulse_start':
            ranges.append([r['wall'],None])
        elif r['kind']=='pulse_observation_end' and ranges:
            ranges[-1][1]=r['wall']
    scan_stamps=sorted(set(scan['stamp'] for scan in scans))
    intervals=[b-a for a,b in zip(scan_stamps,scan_stamps[1:])]
    result=dict(complete=report['complete'],world=report['world'],odometry=report['odometry'],
        paired_scans=len(scores),captured_scans=len(scans),
        scan_frames=sorted({scan['frame'] for scan in scans}),
        scan_median_hz=1/statistics.median(intervals) if intervals else None,
        scan_max_gap_sim_s=max(intervals) if intervals else None,
        distinct_grid_contents=len({r['values']['sha256'] for r in grid_events}),
        peak_abs_tilt_rad=max(max(abs(r['roll']),abs(r['pitch'])) for r in scores),
        mean_scan_nonreturn_rays=sum(r['nonreturn_rays'] for r in scores)/len(scores),
        updates_in_pulse_windows=sum(any(start <= r['wall'] <= end
                                         for start,end in ranges if end is not None)
                                     for r in grid_events),
        interior_known_fraction=float(np.count_nonzero(known&interior)/np.count_nonzero(interior)),
        trajectory_endpoint_error_m=scores[-1]['error_m'],
        trajectory_peak_error_m=max(row['error_m'] for row in scores),
        endpoint_yaw_error_rad=scores[-1]['yaw_error_rad'],width_m=width,height_m=height,
        wall_face_m=face, known_cells=counts['known'],occupied_cells=counts['occupied'],
        rtf=report.get('rtf'),cpu_pct=report.get('gmapping_cpu_percent_one_core'))
    for group in ('wall','obstacle'):
        n=sum(r[group+'_rays'] for r in scores)
        result[group+'_visible_match']=sum(r[group+'_near_occupied'] for r in scores)/n if n else None
    x=0. if report['world']=='simple' else -1.5
    points=np.array([[x+i,-2.+j] for i in (-.15,0,.15) for j in (-.15,0,.15)])
    mapped=turn(points-ref0[:2],map0[2]-ref0[2])+map0[:2]
    local=turn(mapped-meta['origin'][:2],-meta['origin'][2])/resolution
    ij=np.floor(local).astype(int)
    values=[int(pixels[pixels.shape[0]-1-y,x]) for x,y in ij
            if 0<=x<pixels.shape[1] and 0<=y<pixels.shape[0]]
    result['doorway_cells']=dict(free=sum(v>245 for v in values),
                                 unknown=sum(50<=v<=245 for v in values),
                                 occupied=sum(v<50 for v in values))
    return result,occupied


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('runs',nargs='+',type=Path)
    args=parser.parse_args()
    out={}
    grids={}
    for folder in args.runs:
        try:
            out[folder.name],grids[folder.name]=load_run(folder,Path(__file__).resolve().parent.parent)
        except (OSError,ValueError,KeyError) as error:
            out[folder.name]=dict(error=str(error))
    for a in grids:
        for b in grids:
            if a<b and out[a]['world']==out[b]['world'] and len(grids[a]) and len(grids[b]):
                near=np.r_[cKDTree(grids[a]).query(grids[b])[0],cKDTree(grids[b]).query(grids[a])[0]]
                out[a].setdefault('occupied_agreement_with',{})[b]=float(np.mean(near<=.12))
    args.output.write_text(json.dumps(out,indent=2,sort_keys=True)+'\n')


if __name__=='__main__':
    main()
