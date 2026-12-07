"""Map-only observation pose selection and continuous target clearance."""
import math

import numpy as np

from qualification_metrics import wrap
from swept_path import RADIUS, validate


def separation(route, target):
    """Exact minimum center distance from a point to the route's XY segments."""
    pts=np.asarray(route,dtype=float)[:,:2]
    lengths=np.diff(pts,axis=0)
    if not len(lengths):
        return float(np.linalg.norm(pts[0]-target))
    squared=np.sum(lengths**2,axis=1)
    ratio=np.clip(np.sum((target-pts[:-1])*lengths,axis=1)/np.maximum(squared,1e-20),0.,1.)
    return float(np.min(np.linalg.norm(pts[:-1]+lengths*ratio[:,None]-target,axis=1)))


def visible(a,b,grids):
    length=math.hypot(a[0]-b[0],a[1]-b[1])
    points=np.linspace(a[:2],b[:2],max(2,math.ceil(length/.025)+1))
    return all(grid.clearance(points)>.0125 for grid in grids)


def candidates(robot,target,radius,distance,grids):
    bearing=math.atan2(robot[1]-target[1],robot[0]-target[0])
    for delta in (0.,.45,-.45,.9,-.9,1.4,-1.4):
        angle=bearing+delta
        x,y=target[0]+distance*math.cos(angle),target[1]+distance*math.sin(angle)
        goal=[x,y,wrap(angle+math.pi)]
        local=validate([goal],grids)
        if local is None or local<=0 or distance<=radius+RADIUS or not visible(goal,target,grids):
            continue
        displacement=(x-robot[0],y-robot[1])
        if math.cos(robot[2])*displacement[0]+math.sin(robot[2])*displacement[1]<=.03:
            continue
        yield goal
