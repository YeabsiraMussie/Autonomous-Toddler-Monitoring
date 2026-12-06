#!/usr/bin/env python3
"""Use actual Gazebo link poses, URDF STL hulls and the LiDAR scan."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import struct
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import roslib.packages
import rospy
from gazebo_msgs.msg import LinkStates, ModelStates
from gazebo_msgs.srv import GetWorldProperties
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[2]


def array(text):
    return np.array([float(x) for x in text.split()])


def vector(point):
    return np.array([point.x,point.y,point.z])


def frame(pose):
    q = pose.orientation
    return vector(pose.position), Rotation.from_quat([q.x,q.y,q.z,q.w]).as_dcm()


def stl_hull(uri):
    package, filename = uri.split('://',1)[1].split('/',1)
    data = (Path(roslib.packages.get_pkg_dir(package))/filename).read_bytes()
    count = struct.unpack_from('<I',data,80)[0]
    if len(data) != 84+50*count:
        raise ValueError('Expected a vendor binary collision STL: '+uri)
    dtype = np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('flag','<u2')])
    points = np.frombuffer(data,dtype=dtype,offset=84)['vertices'].reshape(-1,3)
    hull = ConvexHull(points)
    return points[hull.vertices].astype(float)


def meshes(robot):
    hulls = {}
    links = {}
    for link in robot.findall('link'):
        name = link.get('name')
        if not name.startswith(('coxa_','femur_','tibia_')):
            continue
        collision = link.find('collision')
        mesh = collision.find('geometry/mesh')
        origin = collision.find('origin')
        uri = mesh.get('filename')
        if uri not in hulls:
            hulls[uri] = stl_hull(uri)
        rotation = Rotation.from_euler('xyz',array(origin.get('rpy'))).as_dcm()
        points = hulls[uri]*array(mesh.get('scale'))
        links['jethexa::'+name] = points @ rotation.T + array(origin.get('xyz'))
    if len(links) != 18:
        raise ValueError('Missing a leg mesh')
    return links


def proxy_list(files):
    for path in files:
        for link in ET.parse(str(path)).findall('./model/link'):
            for col in link.findall('collision'):
                shape = col.find('geometry')[0]
                pose = array(col.findtext('pose'))
                rotation = Rotation.from_euler('xyz',pose[3:]).as_dcm()
                if shape.tag == 'box':
                    size = array(shape.findtext('size'))/2
                else:
                    size = (float(shape.findtext('radius')),
                            float(shape.findtext('length','0'))/2)
                yield (link.get('name')+'/'+col.get('name'),shape.tag,pose[:3],rotation,size)


def cast(origin, directions, shape, position, rotation, size):
    local = (origin-position) @ rotation
    rays = directions @ rotation
    if shape == 'box':
        parallel = abs(rays) < 1e-10
        with np.errstate(divide='ignore'):
            entry = (-size-local)/np.where(parallel,1,rays)
            leave = (size-local)/np.where(parallel,1,rays)
        near = np.max(np.where(parallel,-np.inf,np.minimum(entry,leave)),axis=1)
        far = np.min(np.where(parallel,np.inf,np.maximum(entry,leave)),axis=1)
        valid = ~np.any(parallel & (abs(local)>size),axis=1) & (far>=near) & (far>0)
        return np.where(valid,np.where(near>0,near,far),np.inf)
    dims = 2 if shape == 'cylinder' else 3
    radius, height = size
    ray = rays[:,:dims]
    point = local[:dims]
    a = np.sum(ray**2,axis=1)
    b = ray @ point
    c = point @ point - radius**2
    det = b*b-a*c
    roots = (-b-np.sqrt(np.maximum(det,0)))/np.maximum(a,1e-10)
    valid = (det>=0)&(roots>0)
    if shape == 'cylinder':
        valid &= abs(local[2]+rays[:,2]*roots)<=height
    return np.where(valid,roots,np.inf)


def scan_match(scan, links, model, files):
    # The default URDF reduction preserves base_link and lumps fixed body/LiDAR.
    base, orientation = frame(links.get('jethexa::base_link',model))
    if 'jethexa::body_link' in links:
        body, rotation = frame(links['jethexa::body_link'])
    else:
        body, rotation = base+orientation @ np.array([0,0,.15]),orientation
    if 'jethexa::lidar_visual_link' in links:
        origin, rotation = frame(links['jethexa::lidar_visual_link'])
    else:
        origin = body+rotation @ np.array([-.023,0,.10])
    angle = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    directions = np.stack([np.cos(angle),np.sin(angle),np.zeros_like(angle)],axis=1) @ rotation.T
    matches = []
    for name,shape,position,orient,size in proxy_list(files):
        ranges = cast(origin,directions,shape,position,orient,size)
        matches.append((name,np.where(ranges>=scan.range_min,ranges,np.inf)))
    distances = np.stack([r for _,r in matches])
    expected = distances.min(axis=0)
    measured = np.array(scan.ranges)
    common = np.isfinite(measured)&np.isfinite(expected)
    errors = abs(measured[common]-expected[common])
    hits = np.flatnonzero(common)
    targets = Counter()
    for index in hits:
        if abs(measured[index]-expected[index]) <= .025:
            targets[matches[distances[:,index].argmin()][0]] += 1
    return dict(frame=scan.header.frame_id,origin=origin.tolist(),
                common_beams=int(common.sum()), close_beams=sum(targets.values()),
                error_median_m=float(np.median(errors)),error_p95_m=float(np.percentile(errors,95)),
                matches_by_collision=dict(targets))


def wait_for(predicate, seconds):
    stop = time.monotonic()+seconds
    while time.monotonic()<stop:
        if predicate():
            return
        time.sleep(.03)
    raise RuntimeError('Timed out waiting for the simulation state')


def run(output, doorway, scan_only, doorway_seconds):
    rospy.init_node('phase2r_geometry_probe')
    if not rospy.get_param('/use_sim_time',False):
        raise RuntimeError('Simulation time is required')
    collision = meshes(ET.fromstring(rospy.get_param('/robot_description')))
    data = {}
    sample = []
    statuses = []
    def model(msg):
        if 'jethexa' in msg.name:
            data['model'] = msg.pose[msg.name.index('jethexa')]
    def links(msg):
        model_pose = data.get('model')
        if not model_pose:
            return
        last = data.get('last',-1)
        sim = rospy.get_time()
        if sim-last < .045:
            return
        data['last'] = sim
        poses = dict(zip(msg.name,msg.pose))
        if not collision.keys() <= poses.keys():
            return
        data['links'] = poses
        body, orientation = frame(poses.get('jethexa::base_link',model_pose))
        vertices = []
        for name,points in collision.items():
            p, rotation = frame(poses[name])
            vertices.append(points @ rotation.T + p)
        world = np.concatenate(vertices)
        local = (world-body) @ orientation
        intersects_jamb_plane = world[:,1].min() < -1.97 and world[:,1].max() > -2.18
        margin = (float(min(world[:,0].min()+1.9575,-1.0425-world[:,0].max()))
                  if intersects_jamb_plane else None)
        sample.append(dict(sim=sim,body=body.tolist(),leg_local_min=local.min(axis=0).tolist(),
                           leg_local_max=local.max(axis=0).tolist(),leg_min_z=float(world[:,2].min()),
                           leg_max_y=float(world[:,1].max()),jamb_margin_m=margin,
                           radius=float(np.linalg.norm(local[:,:2],axis=1).max())))
    def status(msg):
        data['status'] = json.loads(msg.data)
        statuses.append(data['status'])
    def scan(msg):
        data['scan'] = msg
    subscriptions = [rospy.Subscriber('/gazebo/model_states',ModelStates,model,queue_size=1),
                     rospy.Subscriber('/gazebo/link_states',LinkStates,links,queue_size=1),
                     rospy.Subscriber('/motion/status',String,status,queue_size=5),
                     rospy.Subscriber('/scan',LaserScan,scan,queue_size=1)]
    pub = rospy.Publisher('/motion/manual/cmd_vel',TwistStamped,queue_size=1)
    wait_for(lambda: sample and data.get('scan') and data.get('status',{}).get('phase')=='idle'
             and pub.get_num_connections(),60)
    models_dir = ROOT/'models'
    world = rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)()
    hazards = sorted(path for path in (models_dir/'hazards').glob('*.sdf')
                     if path.stem in world.model_names)
    static_scan = scan_match(data['scan'],data['links'],data['model'],
                            [models_dir/'realistic_playroom'/'model.sdf']+hazards)
    if scan_only:
        output.write_text(json.dumps(dict(hazards=[p.stem for p in hazards],scan_fit=static_scan),
                                     indent=2,sort_keys=True)+'\n')
        return
    sample.clear()
    start = rospy.get_time()
    initial_model = vector(data['model'].position)
    initial_y = data['model'].position.y
    if doorway and (abs(data['model'].position.x+1.5)>.05 or not -2.22 < initial_y < -1.88):
        raise RuntimeError('Doorway proof requires the dedicated south-facing spawn')
    authorize = rospy.ServiceProxy('/motion/authorize_manual',Trigger)
    cancel = rospy.ServiceProxy('/motion/cancel',Trigger)
    if not authorize().success:
        raise RuntimeError('Supervisor rejected manual authority')
    wall_end = time.monotonic()+75
    unexpected_stop = None
    travel_limit = None
    try:
        while (rospy.get_time()-start < (doorway_seconds if doorway else 1.6)
               and time.monotonic() < wall_end):
            if data['status'].get('sim',-1) >= start and data['status'].get('source') is None:
                unexpected_stop = data['status']
                break
            if doorway:
                position = vector(data['model'].position)
                if position[1] < -2.41:
                    travel_limit = 'end_coordinate'
                    break
                if abs(position[0]+1.5) > .17 or np.linalg.norm(
                        (position-initial_model)[:2]) > .47:
                    travel_limit = 'lateral_or_distance_cap'
                    break
            command = TwistStamped()
            command.header.stamp = rospy.Time.now()
            command.twist.linear.x = .04 if doorway else .028
            command.twist.linear.y = 0 if doorway else .028
            command.twist.angular.z = 0 if doorway else .18
            pub.publish(command)
            time.sleep(.04)
    finally:
        ack = cancel()
    wait_for(lambda:data.get('status',{}).get('phase')=='idle',20)
    rows = sample[:]
    result = dict(mode='doorway' if doorway else 'combined',samples=len(rows),
                  simulated_seconds=rospy.get_time()-start,cancel_ack=ack.success,
                  final_state=data['status']['phase'],start_y=initial_y,end_y=data['model'].position.y,
                  body_displacement_m=float(np.linalg.norm(
                      (vector(data['model'].position)-initial_model)[:2])),
                  unexpected_stop=unexpected_stop,travel_limit=travel_limit,supervisor_statuses=statuses,
                  min_jamb_margin_m=min((r['jamb_margin_m'] for r in rows
                                        if r['jamb_margin_m'] is not None),default=None),
                  peak_leg_hull_radius_m=max(r['radius'] for r in rows),
                  leg_hull_local_min=np.min([r['leg_local_min'] for r in rows],axis=0).tolist(),
                  leg_hull_local_max=np.max([r['leg_local_max'] for r in rows],axis=0).tolist(),
                  min_leg_mesh_world_z=min(r['leg_min_z'] for r in rows),
                  trailing_leg_y_at_end=rows[-1]['leg_max_y'],scan_fit=static_scan)
    output.write_text(json.dumps(result,indent=2,sort_keys=True)+'\n')
    output.with_suffix('.samples.json').write_text(json.dumps(rows,separators=(',',':'))+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--doorway',action='store_true')
    parser.add_argument('--scan-only',action='store_true')
    parser.add_argument('--doorway-seconds',type=float,default=13.0)
    args = parser.parse_args()
    if not 1 <= args.doorway_seconds <= 54:
        parser.error('doorway-seconds must be between 1 and 54 simulation seconds')
    run(args.output,args.doorway,args.scan_only,args.doorway_seconds)
