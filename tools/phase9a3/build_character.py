#!/usr/bin/env python3
"""Convert the pinned Mina GLB into a Gazebo 9 skinned COLLADA actor.

Run with Python 3, NumPy and Pillow. The controller reads the same clip
manifest produced here; no asset preparation is needed at runtime.
"""
import argparse
import hashlib
import io
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

PIN = '5b252559ef2ed997c9b0aab2c6572ad3b2c8341aa19e1730074d7eba4a9fec97'
FPS = 30
STAND_DROP = .006
SEATED_DROP = .324
# World X forward, Y left, Z up. The source uses glTF Y-up, +Z forward.
AXES = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]])
RIG = [
    ('root', None, (0, 0, 0)), ('hips', 'root', (.005, 0, .412)),
    ('spine', 'hips', (.008, 0, .477)), ('chest', 'spine', (.012, 0, .570)),
    ('neck', 'chest', (.021, 0, .678)), ('head', 'neck', (.024, 0, .710)),
]
for side, sign in [('l', 1), ('r', -1)]:
    RIG.extend((side + name, parent, (x, sign * y, z)) for name, parent, x, y, z in [
        ('_thigh', 'hips', .010, .058, .400),
        ('_shin', side + '_thigh', .016, .066, .220),
        ('_foot', side + '_shin', .009, .064, .043),
        ('_arm', 'chest', .021, .100, .644),
        ('_forearm', side + '_arm', .034, .151, .510),
        ('_hand', side + '_forearm', .055, .171, .404),
    ])
POINT = {name: np.asarray(point) for name, _, point in RIG}
PARENT = {name: parent for name, parent, _ in RIG}


def matrix(offset, rotation=None):
    result = np.eye(4)
    result[:3, 3] = offset
    if rotation is not None:
        result[:3, :3] = rotation
    return result


def rotate(angle, axis='y'):
    c, s = math.cos(angle), math.sin(angle)
    if axis == 'z':
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def align(a, b):
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    cross = np.cross(a, b)
    x, y, z = cross
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + skew + skew @ skew / (1 + a @ b)


def ease(u):
    return u * u * (3 - 2 * u)


def leg(hip, ankle, side):
    upper = POINT[side + '_shin'] - POINT[side + '_thigh']
    lower = POINT[side + '_foot'] - POINT[side + '_shin']
    a, b = np.linalg.norm(upper), np.linalg.norm(lower)
    direction = ankle - hip
    distance = np.linalg.norm(direction)
    if distance > a + b:
        raise ValueError('Unreachable planted foot: %.4f > %.4f' % (distance, a + b))
    direction /= distance
    along = (a*a - b*b + distance*distance) / (2 * distance)
    forward = np.array([1., 0., 0.])
    bend = forward - direction * (forward @ direction)
    bend /= np.linalg.norm(bend)
    knee = hip + direction * along + bend * math.sqrt(max(0., a*a - along*along))
    return [(hip, align(upper, knee - hip)), (knee, align(lower, ankle - knee)),
            (ankle, np.eye(3))]


def pose(hip_offset=(0, 0, -STAND_DROP), feet=None, lean=0., arm=0., head=0., support=0.):
    world = {}
    for name, parent, _ in RIG:
        local = POINT[name] - (POINT[parent] if parent else 0)
        if name == 'hips':
            local += hip_offset
        angle = {'spine': lean, 'chest': -.20 * lean, 'neck': -.45 * lean}.get(name, 0.)
        if name.endswith('_arm'):
            angle = (-1 if name.startswith('l') else 1) * arm + support * .52
        if name.endswith('_forearm'):
            angle = -.20 - support * .12
        rotation = rotate(head, 'z') if name == 'head' else rotate(angle)
        world[name] = (world[parent] if parent else np.eye(4)) @ matrix(local, rotation)
        if name.endswith('_foot'):
            side = name[0]
            target = POINT[name] if feet is None else feet[side]
            thigh = world[side + '_thigh'][:3, 3]
            for suffix, (point, rotation) in zip(('_thigh', '_shin', '_foot'), leg(thigh, target, side)):
                world[side + suffix] = matrix(point, rotation)
    return {name: np.linalg.inv(world[parent]) @ world[name] if parent else world[name]
            for name, parent, _ in RIG}


def locomotion(length, fraction, turning=False):
    step_count = max(2, math.ceil(abs(length) / (.17 if not turning else .65)))
    index = min(int(fraction * step_count), step_count - 1)
    progress = fraction * step_count - index
    # Ease departure and arrival while keeping the requested overall distance.
    frame = fraction - .035 * math.sin(2 * math.pi * fraction)
    feet = {}
    for parity, side in enumerate(('l', 'r')):
        steps = [i for i in range(step_count) if i % 2 == parity]
        position = 0.
        for step in steps:
            target = 1. if step == steps[-1] else (step + 1.5) / step_count
            if step == index:
                position += (target - position) * ease(progress)
                break
            if step > index:
                break
            position = target
        foot = POINT[side + '_foot'].copy()
        if turning:
            foot = rotate(length * (position - frame), 'z') @ foot
        else:
            foot[0] += (position - frame) * length
        if index % 2 == parity:
            foot[2] += (.028 if turning else .045) * math.sin(math.pi * progress)**2
        feet[side] = foot
    envelope = min(1., 10 * fraction, 10 * (1 - fraction))
    bob = .006 * math.sin(math.pi * progress)**2
    return pose((0., 0., -STAND_DROP - envelope * (.035 + bob)), feet,
                lean=envelope * (.04 if turning else .12),
                arm=envelope * .31 * math.sin(math.pi * fraction * step_count))


def seated(fraction):
    u = ease(fraction)
    feet = {}
    for side in ('l', 'r'):
        feet[side] = POINT[side + '_foot'] + np.array([.185 * u, 0, 0])
    return pose((-.104 * u, 0, -STAND_DROP - SEATED_DROP * u), feet,
                lean=.65 * math.sin(math.pi * u) + .10 * u, support=u)


def add(parent, tag, text=None, **attributes):
    el = ET.SubElement(parent, tag, attributes)
    if text is not None:
        el.text = text
    return el


def values(data):
    return ' '.join(format(float(x), '.7g') for x in np.asarray(data).reshape(-1))


def source(parent, name, data, stride=1, kind='float'):
    el = add(parent, 'source', id=name)
    encoded = ' '.join(data) if kind == 'Name' else values(data)
    count = len(data) * stride if np.ndim(data) > 1 else len(data)
    add(el, kind + '_array', encoded, id=name + '-array', count=str(count))
    tech = add(el, 'technique_common')
    add(tech, 'accessor', source='#' + name + '-array', count=str(count // stride), stride=str(stride))


def load_glb(path):
    payload = path.read_bytes()
    if hashlib.sha256(payload).hexdigest() != PIN:
        raise ValueError('GLB hash does not match the pinned Innerscene download')
    size = struct.unpack_from('<I', payload, 12)[0]
    doc = json.loads(payload[20:20 + size])
    binary = memoryview(payload)[28 + size:]

    def buffer(index):
        view = doc['bufferViews'][index]
        offset = view.get('byteOffset', 0)
        return binary[offset:offset + view['byteLength']]

    def read(index):
        a = doc['accessors'][index]
        dtype = {5123: '<u2', 5125: '<u4', 5126: '<f4'}[a['componentType']]
        width = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3}[a['type']]
        return np.frombuffer(buffer(a['bufferView']), dtype, count=a['count'] * width,
                             offset=a.get('byteOffset', 0)).reshape(-1, width)

    return doc, buffer, read


def weights(points, material):
    # Region-aware nearest segments with four normalized influences.
    # Material masks keep hair, eye and shoe weights away from adjacent bones.
    names = [name for name, _, _ in RIG]
    if material in (0, 1, 2, 5):
        return np.full((len(points), 1), names.index('head')), np.ones((len(points), 1))
    distances = np.full((len(points), len(names)), np.inf)
    for name in names[1:]:
        side = name[0] if name[1:2] == '_' else None
        if material == 7 and not name.endswith('_foot'):
            continue
        if material != 7 and name.endswith('_foot'):
            continue
        tips = {'hips': 'spine', 'spine': 'chest', 'chest': 'neck', 'neck': 'head',
                'thigh': 'shin', 'shin': 'foot', 'arm': 'forearm', 'forearm': 'hand'}
        suffix = name.split('_')[-1]
        tip = tips.get(suffix)
        a = POINT[name]
        b = POINT[(side + '_' if side else '') + tip] if tip else a + np.array(
            [0, 0, .16 if name == 'head' else -.070])
        direction = b - a
        u = np.clip((points - a) @ direction / (direction @ direction), .07, .93)
        d = np.linalg.norm(points - a - u[:, None] * direction, axis=1)
        if side:
            sign = 1 if side == 'l' else -1
            d += np.where(points[:, 1] * sign < -.014, .40, 0.)
        if material == 3 and name in ('head', 'neck'):
            d += .04
        distances[:, names.index(name)] = d
    selected = np.argsort(distances, axis=1)[:, :4]
    d = np.take_along_axis(distances, selected, axis=1)
    w = np.exp(-((d - d[:, :1]) / .021)**2)
    w[w < .025] = 0
    return selected, w / w.sum(axis=1, keepdims=True)


def build_mesh(root, doc, buffer, read, output):
    images = add(root, 'library_images')
    effects = add(root, 'library_effects')
    materials = add(root, 'library_materials')
    geometries = add(root, 'library_geometries')
    mesh = add(add(geometries, 'geometry', id='body'), 'mesh')
    positions, normals, uvs, groups, bone_ids, bone_weights = [], [], [], [], [], []
    offset = 0
    for entry in doc['meshes'][:-1]:  # Omit concealed teeth; no facial jaw animation.
        for prim in entry['primitives']:
            m = prim['material']
            material = doc['materials'][m]['pbrMetallicRoughness']['baseColorTexture']
            image = doc['images'][doc['textures'][material['index']]['source']]
            texture = Image.open(io.BytesIO(buffer(image['bufferView']))).convert('RGBA')
            ids = prim['attributes']
            p = read(ids['POSITION']) @ AXES.T * doc['nodes'][8]['scale'][0]
            p[:, 2] += doc['nodes'][8]['translation'][1]
            normal = read(ids['NORMAL']) @ AXES.T
            uv = read(ids['TEXCOORD_0']).copy()
            tris = read(prim['indices']).astype(int).reshape(-1, 3)
            if doc['materials'][m].get('alphaMode') == 'MASK':
                # Classic's COLLADA loader has no alpha-mask material support.
                # Trim empty card triangles against the original alpha at bake time.
                samples = (uv[tris].mean(axis=1) * texture.size).astype(int)
                samples = np.clip(samples, 0, np.array(texture.size) - 1)
                keep = np.asarray(texture)[samples[:, 1], samples[:, 0], 3] > 100
                tris = tris[keep]
            if m == 6:
                # Remove the original body surface hidden by the clothing; retain
                # head, neck and exposed arms/hands.
                center = p[tris].mean(axis=1)
                tris = tris[(center[:, 2] > .654) |
                            ((abs(center[:, 1]) > .114) & (center[:, 2] > .345))]
            remap, indices = np.unique(tris, return_inverse=True)
            p, normal, uv = p[remap], normal[remap], uv[remap]
            uv[:, 1] = 1 - uv[:, 1]
            # Use the plain color texture without high-frequency fabric repeats.
            texture.thumbnail((1024, 1024), Image.LANCZOS)
            filename = 'material_%d.jpg' % m
            texture.convert('RGB').save(output / filename, quality=89, optimize=True)
            add(add(images, 'image', id='image%d' % m), 'init_from', filename)
            profile = add(add(effects, 'effect', id='effect%d' % m), 'profile_COMMON')
            surface = 'surface%d' % m
            sampler = 'sampler%d' % m
            surf = add(add(profile, 'newparam', sid=surface), 'surface', type='2D')
            add(surf, 'init_from', 'image%d' % m)
            add(add(add(profile, 'newparam', sid=sampler), 'sampler2D'), 'source', surface)
            shader = add(add(profile, 'technique', sid='common'), 'lambert')
            add(add(shader, 'ambient'), 'color', '.65 .65 .65 1')
            add(add(shader, 'diffuse'), 'texture', texture=sampler, texcoord='UVMap')
            add(add(materials, 'material', id='mat%d' % m), 'instance_effect', url='#effect%d' % m)
            positions.extend(p)
            normals.extend(normal)
            uvs.extend(uv)
            joints, influences = weights(p, m)
            for j, w in zip(joints, influences):
                bone_ids.append(j[w > 0])
                bone_weights.append(w[w > 0])
            groups.append((m, indices.reshape(-1, 3) + offset))
            offset += len(p)
    for name, data, stride in [('position', positions, 3), ('normal', normals, 3), ('uv', uvs, 2)]:
        source(mesh, name, data, stride)
    add(add(mesh, 'vertices', id='vertices'), 'input', semantic='POSITION', source='#position')
    for m, triangles in groups:
        # The 9.0 triangles path indexes skin weights by triangle offset.
        # Triangular polylists use the correct remapped position index.
        el = add(mesh, 'polylist', count=str(len(triangles)), material='mat%d' % m)
        for i, (semantic, name) in enumerate([('VERTEX', 'vertices'), ('NORMAL', 'normal'), ('TEXCOORD', 'uv')]):
            add(el, 'input', semantic=semantic, source='#' + name, offset=str(i))
        add(el, 'vcount', ' '.join(['3'] * len(triangles)))
        add(el, 'p', ' '.join(map(str, np.repeat(triangles.reshape(-1), 3))))
    skin = add(add(add(root, 'library_controllers'), 'controller', id='rig'), 'skin', source='#body')
    add(skin, 'bind_shape_matrix', values(np.eye(4)))
    source(skin, 'names', [name for name, _, _ in RIG], kind='Name')
    source(skin, 'inverse', [matrix(-POINT[name]).flatten() for name, _, _ in RIG], 16)
    source(skin, 'weights', np.concatenate(bone_weights))
    joint = add(skin, 'joints')
    add(joint, 'input', semantic='JOINT', source='#names')
    add(joint, 'input', semantic='INV_BIND_MATRIX', source='#inverse')
    vertex = add(skin, 'vertex_weights', count=str(offset))
    add(vertex, 'input', semantic='JOINT', source='#names', offset='0')
    add(vertex, 'input', semantic='WEIGHT', source='#weights', offset='1')
    add(vertex, 'vcount', ' '.join(str(len(j)) for j in bone_ids))
    ids = np.concatenate(bone_ids)
    add(vertex, 'v', ' '.join('%d %d' % (j, i) for i, j in enumerate(ids)))
    scene = add(add(root, 'library_visual_scenes'), 'visual_scene', id='Scene')
    nodes = {}
    for name, parent, _ in RIG:
        el = add(nodes[parent] if parent else scene, 'node', id=name, name=name, sid=name, type='JOINT')
        add(el, 'matrix', values(matrix(POINT[name] - (POINT[parent] if parent else 0))), sid='transform')
        nodes[name] = el
    instance = add(add(scene, 'node', id='skin'), 'instance_controller', url='#rig')
    add(instance, 'skeleton', '#root')
    technique = add(add(instance, 'bind_material'), 'technique_common')
    for m, _ in groups:
        add(technique, 'instance_material', symbol='mat%d' % m, target='#mat%d' % m)
    add(add(root, 'scene'), 'instance_visual_scene', url='#Scene')
    return {'vertices': offset, 'triangles': sum(len(t) for _, t in groups),
            'joints': len(RIG), 'height_m': round(float(np.max(np.array(positions)[:, 2])), 4)}


def bake(root, routes):
    sequence = []
    clips = {}

    def clip(name, seconds, sample):
        # Gap ensures Classic's interpolator never connects adjacent clips in play.
        if sequence:
            sequence.append(sequence[-1])
        start = len(sequence)
        frames = math.ceil(seconds * FPS)
        sequence.extend(sample(i / frames) for i in range(frames + 1))
        clips[name] = [start / FPS, frames / FPS]

    clip('idle', 3, lambda f: pose((0, 0, -STAND_DROP - .003 * math.sin(math.pi*f)**2),
                                  head=.35 * math.sin(2*math.pi*f)**3))
    clip('sit_down', 2.0, seated)
    clip('sit_idle', 3, lambda f: seated(1.))
    clip('stand_up', 2.1, lambda f: seated(1-f))
    for a, b in routes['connections']:
        length = math.dist(routes['waypoints'][a], routes['waypoints'][b]) if hasattr(math, 'dist') else math.hypot(
            *(np.asarray(routes['waypoints'][a]) - routes['waypoints'][b]))
        clip('walk_%d_%d' % tuple(sorted((a, b))), length / routes['speed_m_s'],
             lambda f: locomotion(length, f))
    # Turning clips are parameterized in 15-degree increments. The route headings
    # use the exact angle; sampled clip angle only affects stepping offsets.
    for deg in range(15, 181, 15):
        for sign in (-1, 1):
            clip('turn_%d' % (sign * deg), max(.55, deg / 95.),
                 lambda f: locomotion(math.radians(sign * deg), f, turning=True))
    # Gazebo 9.0 loops indefinitely on nested animation containers.
    group = add(root, 'library_animations')
    times = np.arange(len(sequence)) / FPS
    for name, _, _ in RIG:
        el = add(group, 'animation', id=name + '-clip')
        source(el, name + '-times', times)
        source(el, name + '-frames', [frame[name].flatten() for frame in sequence], 16)
        sampler = add(el, 'sampler', id=name + '-sampler')
        add(sampler, 'input', semantic='INPUT', source='#' + name + '-times')
        add(sampler, 'input', semantic='OUTPUT', source='#' + name + '-frames')
        add(el, 'channel', source='#' + name + '-sampler', target=name + '/transform')
    return clips


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('glb', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('routes', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    root = ET.Element('COLLADA', xmlns='http://www.collada.org/2005/11/COLLADASchema', version='1.4.1')
    asset = add(root, 'asset')
    add(asset, 'unit', name='meter', meter='1')
    add(asset, 'up_axis', 'Z_UP')
    stats = build_mesh(root, *load_glb(args.glb), args.output)
    import yaml
    routes = yaml.safe_load(args.routes.read_text())
    clips = bake(root, routes)
    ET.ElementTree(root).write(str(args.output / 'mina.dae'), encoding='utf-8', xml_declaration=True)
    (args.output / 'clips.json').write_text(json.dumps(
        {'routes': routes, 'clips': clips, 'mesh': stats}, indent=2, sort_keys=True) + '\n')
    print(stats)


if __name__ == '__main__':
    main()
