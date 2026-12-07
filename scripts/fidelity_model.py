#!/usr/bin/env python3
"""Generate a simulation URDF with geometry-derived inertial properties."""
import argparse
import csv
import json
from pathlib import Path
import re
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np


COMPONENTS = ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')


def bounds(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0] if len(data) >= 84 else 0
    if count and len(data) == 84 + 50 * count:
        layout = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        points = np.frombuffer(data, dtype=layout, count=count, offset=84)['vertices'].reshape(-1, 3)
    else:
        points = np.array([list(map(float, values)) for values in
                           re.findall(rb'^\s*vertex\s+(\S+)\s+(\S+)\s+(\S+)', data, re.M)])
    if not len(points) or not np.all(np.isfinite(points)):
        raise ValueError('Missing finite STL vertices in {}'.format(path))
    return points.min(axis=0), points.max(axis=0)


def vector(element, name, default='0 0 0'):
    return np.array([float(v) for v in element.get(name, default).split()])


def rotation(rpy):
    cr, cp, cy = np.cos(rpy)
    sr, sp, sy = np.sin(rpy)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array(
        [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array(
        [[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def model(robot, candidate):
    for link in robot.findall('link'):
        name = link.attrib['name']
        inertia = link.find('inertial')
        if inertia is None:
            yield dict(link=name, uncertainty='No inertial element. Virtual frame or fixed reference.')
            continue
        origin = inertia.find('origin')
        mass = float(inertia.find('mass').attrib['value'])
        tensor = inertia.find('inertia')
        mesh = link.find('collision/geometry/mesh')
        collision = link.find('collision/origin')
        if not mass > 0 or mesh is None or collision is None:
            raise ValueError('No justified mass proxy for {}'.format(name))
        uri = mesh.attrib['filename']
        package, relative = uri.split('package://', 1)[1].split('/', 1)
        root = subprocess.check_output(['rospack', 'find', package], universal_newlines=True).strip()
        scale = vector(mesh, 'scale', '1 1 1')
        if not np.all(scale > 0):
            raise ValueError('Nonpositive mesh scale for {}'.format(name))
        lo, hi = bounds(Path(root) / relative)
        dimensions = (hi - lo) * scale
        axes = rotation(vector(collision, 'rpy'))
        com = vector(collision, 'xyz') + axes @ ((lo + hi) * scale / 2)
        squares = dimensions ** 2
        diagonal = mass * (np.sum(squares) - squares) / 12
        estimate = axes @ np.diag(diagonal) @ axes.T
        principal = np.linalg.eigvalsh(estimate)
        if not np.all(dimensions > 0) or not np.all(principal > 0) or principal[2] >= sum(principal[:2]):
            raise ValueError('Invalid rigid-body inertia for {}'.format(name))
        values = dict(zip(COMPONENTS, estimate[np.triu_indices(3)]))
        yield dict(link=name, mass_kg=mass, geometry=uri, dimensions_m=dimensions.tolist(),
                   original_com_m=vector(origin, 'xyz').tolist(), original_inertia_rpy=vector(origin, 'rpy').tolist(),
                   original_inertia=dict(tensor.attrib), estimated_com_m=com.tolist(),
                   estimated_inertia=values, estimated_inertia_rpy=[0, 0, 0], principal_moments=principal.tolist(),
                   source='Uniform solid box bounded by the scaled collision STL; original mass retained',
                   uncertainty='High: collision proxy extent, voids, component density and true mass distribution unmeasured')
        if candidate:
            origin.attrib.update(xyz=' '.join('{:.12g}'.format(v) for v in com), rpy='0 0 0')
            tensor.attrib.update({key: '{:.12g}'.format(value) for key, value in values.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('xacro')
    parser.add_argument('--candidate', action='store_true')
    parser.add_argument('--audit', type=Path)
    args = parser.parse_args()
    text = subprocess.check_output(['xacro', args.xacro, 'qualification_contacts:=true'])
    robot = ET.fromstring(text)
    audit = list(model(robot, args.candidate))
    if args.audit:
        keys = ['link'] + sorted(set().union(*(row.keys() for row in audit)) - {'link'})
        with args.audit.open('w') as stream:
            writer = csv.DictWriter(stream, keys, lineterminator='\n')
            writer.writeheader()
            for row in audit:
                writer.writerow({key: json.dumps(v) if isinstance(v, (list, dict)) else v
                                 for key, v in row.items()})
    print(ET.tostring(robot, encoding='unicode') if args.candidate else text.decode(), file=sys.stdout)


if __name__ == '__main__':
    main()
