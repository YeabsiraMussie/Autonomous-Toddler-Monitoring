"""Independent occupancy-grid test for a rotation-invariant leg envelope."""
import math

import numpy as np
from scipy.spatial import cKDTree

from qualification_metrics import wrap

RADIUS = .295
STEP = .0125


class Grid:
    def __init__(self, data, width, height, resolution, origin):
        self.width, self.height = width, height
        self.resolution = resolution
        self.origin = np.asarray(origin, dtype=float)
        raster = np.asarray(data).reshape(height,width)
        # The raw static raster treats every non-free cell as blocked. A
        # costmap overlay supplies only lethal cells; its inflation is soft cost.
        rows, cols = np.where(raster)
        self.tree = cKDTree(np.c_[cols+.5,rows+.5]*resolution)

    def clearance(self, points):
        local = np.asarray(points)-self.origin
        boundary = np.min(np.c_[local, np.array([self.width,self.height])*self.resolution-local], axis=1)
        if self.tree.n:
            # Subtract a cell circumradius so the distance bounds its entire square.
            occupied = self.tree.query(local)[0]-self.resolution/math.sqrt(2)
            boundary = np.minimum(boundary,occupied)
        return float(np.min(boundary))


def validate(route, grids):
    """Return a clearance lower bound for every intermediate base pose.

    The disk contains the padded robot at all headings. One disk covers
    a rotation in place as well as the maximum extent during interpolation.
    Subtract half the sampling interval to cover between adjacent samples.
    """
    poses = np.asarray(route,dtype=float)
    if (poses.ndim!=2 or poses.shape[1]!=3 or not len(poses)
            or len(poses)>5000 or not np.all(np.isfinite(poses)) or not grids):
        return None
    samples = [poses[0]]
    for a,b in zip(poses,poses[1:]):
        delta = b-a
        delta[2] = wrap(delta[2])
        count = max(1,math.ceil(np.linalg.norm(delta[:2])/STEP),math.ceil(abs(delta[2])/.08))
        if len(samples)+count>20000:
            return None
        samples.extend(a+delta*i/count for i in range(1,count+1))
    points=np.asarray(samples)[:,:2]
    return min(grid.clearance(points) for grid in grids)-RADIUS-STEP/2
