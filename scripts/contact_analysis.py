#!/usr/bin/env python3
"""Estimate the velocity of a tibia material point sampled at floor contact."""
import argparse
from bisect import bisect_left
import collections
import csv
import gzip
import json
import math
import statistics

import numpy as np


def rotation(roll, pitch, yaw):
    a,b,c = math.cos(roll),math.cos(pitch),math.cos(yaw)
    d,e,f = math.sin(roll),math.sin(pitch),math.sin(yaw)
    return np.array(((c*b,c*e*d-f*a,c*e*a+f*d),
                     (f*b,f*e*d+c*a,f*e*a-c*d),(-e,b*d,b*a)))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('capture')
    cli.add_argument('csv')
    args = cli.parse_args()
    with gzip.open(args.capture,'rt') as source:
        rows = list(map(json.loads,source))
    links = collections.defaultdict(dict)
    for r in rows:
        if r['kind']=='tibia_links':
            for name, pose in r['values'].items():
                links[name.split('_')[-1]][r['sim']] = pose
    ticks = {leg:sorted(poses) for leg,poses in links.items()}
    start = next(r['sim'] for r in rows if r['kind']=='trial_start')
    stop = next(r['sim'] for r in rows if r['kind']=='stop_request')
    stats = collections.defaultdict(list)
    with open(args.csv,'w',newline='') as target:
        writer = csv.writer(target)
        writer.writerow(('stamp','leg','phase','pair_interval_s','tangential_m_s'))
        for row in rows:
            if row['kind'] != 'contacts':
                continue
            msg = row['values']
            leg, stamp = msg['leg'],msg['stamp']
            if msg['frame']!='world' or leg not in ticks or not msg['positions']:
                continue
            if not all('slab' in ' '.join(pair) for pair in msg['collisions']):
                continue
            times = ticks[leg]
            idx = bisect_left(times,stamp)
            if idx==0 or idx>=len(times)-1:
                continue
            a,b,dt = times[idx-1],times[idx+1],times[idx+1]-times[idx-1]
            if not 0 < dt <= .035:
                continue
            p,q = links[leg][a],links[leg][b]
            r1,r2 = rotation(p[4],p[5],p[3]),rotation(q[4],q[5],q[3])
            # Use the midpoint of world contact points and the nearest rigid pose.
            point = np.mean(msg['positions'],axis=0)
            near = links[leg][times[idx]]
            local = rotation(near[4],near[5],near[3]).T.dot(point-near[:3])
            delta = np.array(q[:3])-p[:3]+(r2-r1).dot(local)
            speed = math.hypot(*delta[:2])/dt
            phase = 'pre-command' if stamp < start else 'command' if stamp <= stop else 'post-cancel'
            writer.writerow((stamp,leg,phase,dt,speed))
            stats[phase].append(speed)
    for phase, data in sorted(stats.items()):
        print(phase,len(data),statistics.median(data),max(data))


if __name__=='__main__':
    main()
