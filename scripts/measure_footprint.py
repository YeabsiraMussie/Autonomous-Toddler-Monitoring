#!/usr/bin/env python3
"""Measure collision-mesh extents in historical simulated leg trajectories."""
import argparse
import bisect
import gzip
import json
from pathlib import Path
import struct

import numpy as np


def vertices(path,scale):
    data=path.read_bytes()
    count=struct.unpack_from('<I',data,80)[0]
    triangles=np.frombuffer(data,dtype=np.dtype([('normal','<f4',(3,)),
                                               ('vertices','<f4',(3,3)),('attrs','<u2')]),
                            count=count,offset=84)
    return np.unique(triangles['vertices'].reshape((-1,3)),axis=0)*scale


def rotation(yaw,roll,pitch):
    y,r,p=np.cos([yaw,roll,pitch])
    sy,sr,sp=np.sin([yaw,roll,pitch])
    return np.array([[y,-sy,0],[sy,y,0],[0,0,1]]).dot(
        [[p,0,sp],[0,1,0],[-sp,0,p]]).dot([[1,0,0],[0,r,-sr],[0,sr,r]])


def run(capture, meshes):
    with gzip.open(str(capture),'rt') as data:
        rows=[json.loads(line) for line in data]
    bodies=[r for r in rows if r['kind']=='body']
    ticks=[r['wall'] for r in bodies]
    status='startup'
    stats={}
    for row in rows:
        if row['kind']=='status':
            status=row['values']['phase']
        if row['kind']!='tibia_links' or status=='startup':
            continue
        index=bisect.bisect_left(ticks,row['wall'])
        nearby=bodies[max(0,index-1):index+1]
        body=min(nearby,key=lambda r:abs(r['wall']-row['wall']))
        if abs(body['wall']-row['wall'])>.06:
            continue
        sample=stats.setdefault(status,dict(count=0,max_radius_m=0.,min_x=0.,max_x=0.,min_y=0.,max_y=0.))
        base=body['values']
        origin=np.asarray(base[:3])
        frame=rotation(base[3],0.,0.)
        for name,p in row['values'].items():
            side=name.split('_')[-1][0]
            leg=meshes[side].dot(rotation(*p[3:6]).T)+p[:3]
            points=(leg-origin).dot(frame)[:,:2]
            sample['max_radius_m']=max(sample['max_radius_m'],float(np.max(np.linalg.norm(points,axis=1))))
            for i,axis in enumerate(('x','y')):
                sample['min_'+axis]=min(sample['min_'+axis],float(np.min(points[:,i])))
                sample['max_'+axis]=max(sample['max_'+axis],float(np.max(points[:,i])))
        sample['count']+=1
    return stats


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh_directory',type=Path)
    parser.add_argument('captures',type=Path,nargs='+')
    args=parser.parse_args()
    body=vertices(args.mesh_directory/'body_c.stl',1.)
    meshes={side:vertices(args.mesh_directory/(side+'_tibia.stl'),.001) for side in ('L','R')}
    result=dict(central_body_span_m=np.ptp(body,axis=0).tolist(),
                tibia_capture={str(p):run(p,meshes) for p in args.captures})
    print(json.dumps(result,indent=2,sort_keys=True))


if __name__=='__main__':
    main()
