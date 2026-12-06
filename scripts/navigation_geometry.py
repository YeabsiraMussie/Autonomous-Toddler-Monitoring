"""Conservative planar reference checks against supplied SDF collisions."""
import math
from xml.etree import ElementTree as ET

import numpy as np

from evaluate_mapping import chain, geometry, pose4, turn
from qualification_metrics import compose_pose


RADIUS = .295


def survey(package, world):
    """Reuse Phase 4 boxes and conservatively bound cylinders and spheres."""
    boxes=geometry(package,world)
    path=(package/'worlds/playroom.world' if world=='simple' else
          package/'models/realistic_playroom/model.sdf')
    for model in ET.parse(str(path)).getroot().iter('model'):
        for link in model.findall('link'):
            parent=chain(pose4(model),pose4(link))
            for collision in link.findall('collision'):
                cylinder=collision.find('geometry/cylinder')
                sphere=collision.find('geometry/sphere')
                if cylinder is not None:
                    radius=float(cylinder.findtext('radius'))
                    height=float(cylinder.findtext('length'))/2
                elif sphere is not None:
                    radius=height=float(sphere.findtext('radius'))
                else:
                    continue
                label='/'.join([model.get('name'),link.get('name'),collision.get('name')])
                box=chain(parent,pose4(collision))
                boxes.append((label,'obstacle',box,np.array([radius,radius,height])))
    return boxes


def dense(points):
    samples = []
    for a, b in zip(points, points[1:]):
        steps = max(1, math.ceil(np.linalg.norm(b-a)/.02))
        samples.extend(np.linspace(a,b,steps,endpoint=False))
    return np.array(samples+[points[-1]])


def clearance_profile(points, boxes, world_to_map):
    """Signed clearance for a disk containing the padded footprint."""
    least = np.full(len(points),np.inf)
    for _, _, box, half in boxes:
        if box[2]+half[2]<=.015 or box[2]-half[2]>.30:
            continue
        cx, cy, yaw = compose_pose(world_to_map, (box[0],box[1],box[3]))
        d = np.abs(turn(points-np.array([cx,cy]),-yaw))-half[:2]
        signed = np.linalg.norm(np.maximum(d,0),axis=1)+np.minimum(np.max(d,axis=1),0)
        least = np.minimum(least,signed-RADIUS)
    return least


def clearance(points, boxes, world_to_map):
    return float(np.min(clearance_profile(points,boxes,world_to_map))) if len(points) else None


def entries(mask):
    return int(np.sum(mask & ~np.r_[False,mask[:-1]])) if len(mask) else 0


