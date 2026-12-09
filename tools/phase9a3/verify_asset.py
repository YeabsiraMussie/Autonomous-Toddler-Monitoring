#!/usr/bin/env python3
"""Check the exported rig and compare planted local ankle targets to root motion."""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from build_character import POINT, RIG


def verify(directory):
    manifest = json.loads((directory / 'clips.json').read_text())
    doc = ET.parse(directory / 'mina.dae')
    frames = {}
    for name, _, _ in RIG:
        el = doc.find('.//{http://www.collada.org/2005/11/COLLADASchema}float_array[@id="%s-frames-array"]' % name)
        frames[name] = np.fromstring(el.text, sep=' ').reshape(-1, 4, 4)
        assert np.all(np.isfinite(frames[name]))
    position = doc.find('.//{http://www.collada.org/2005/11/COLLADASchema}float_array[@id="position-array"]')
    positions = np.fromstring(position.text, sep=' ').reshape(-1, 3)
    assert len(positions) == manifest['mesh']['vertices']
    assert -.0001 < positions[:, 2].min() < .0001

    clips = manifest['clips']
    points = manifest['routes']['waypoints']
    largest_support_delta = 0.
    shoe_height = []
    for name, (start, duration) in clips.items():
        i = round(start * 30)
        n = round(duration * 30)
        space = {}
        for bone, parent, _ in RIG:
            local = frames[bone][i:i+n+1]
            space[bone] = space[parent] @ local if parent else local
        for side in ('l', 'r'):
            foot = space[side + '_foot'][:, :3, 3]
            shoe_height.extend(foot[:, 2] - POINT[side + '_foot'][2])
            if name.startswith('walk_'):
                a, b = (int(part) for part in name.split('_')[1:])
                distance = np.linalg.norm(np.subtract(points[a], points[b]))
                u = np.linspace(0, 1, n+1)
                # Compare the baked frames themselves, independent of ROS
                # model and link feedback being sampled asynchronously.
                x = foot[:, 0] + distance * (u - .035 * np.sin(2 * np.pi * u))
                floor = np.abs(foot[:, 2] - .043) < .00001
                support = floor[:-1] & floor[1:]
                if np.any(support):
                    largest_support_delta = max(largest_support_delta,
                                                np.abs(np.diff(x)[support]).max())
    assert min(shoe_height) >= -.0001
    assert largest_support_delta < .002
    return {'clip_count': len(clips), 'mesh': manifest['mesh'],
            'bind_min_mesh_z_m': float(positions[:, 2].min()),
            'baked_sole_z_range_m': [float(min(shoe_height)), float(max(shoe_height))],
            'baked_max_consecutive_planted_x_delta_m': float(largest_support_delta)}


if __name__ == '__main__':
    print(json.dumps(verify(Path(sys.argv[1])), indent=2))
