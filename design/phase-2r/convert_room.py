#!/usr/bin/env python3
"""Convert the SH3D OBJ export into an indexed, Z-up COLLADA mesh."""
from collections import defaultdict
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "export"
TARGET = HERE.parent.parent / "models" / "realistic_playroom" / "meshes"


def records(path):
    for line in path.read_text().splitlines():
        words = line.split()
        if words and not words[0].startswith("#"):
            yield words[0], words[1:]


def add(parent, tag, text=None, **attrs):
    child = ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})
    child.text = text
    return child


def numbers(values):
    return " ".join(format(v, ".7g") for v in values)


def source(mesh, name, vectors, axes):
    src = add(mesh, "source", id=name)
    data = [x for vector in vectors for x in vector]
    add(src, "float_array", numbers(data), id=name + "-array", count=len(data))
    accessor = add(add(src, "technique_common"), "accessor", source="#" + name + "-array",
                   count=len(vectors), stride=len(axes))
    for axis in axes:
        add(accessor, "param", name=axis, type="float")


def convert():
    materials = {}
    for key, value in records(SOURCE / "toddler_playroom.mtl"):
        if key == "newmtl":
            current = materials.setdefault(value[0], {})
        else:
            current[key] = value
    points, normals, uvs = [], [], []
    batches = defaultdict(list)
    for key, fields in records(SOURCE / "toddler_playroom.obj"):
        if key == "v":
            x, up, south = map(float, fields)
            points.append(((x-250)/100, (200-south)/100, up/100))
        elif key == "vn":
            x, up, south = map(float, fields)
            normals.append((x, -south, up))
        elif key == "vt":
            uvs.append(tuple(map(float, fields[:2])))
        elif key == "usemtl":
            material = fields[0]
        elif key == "f":
            if len(fields) not in (3, 4):
                raise ValueError("Expected triangles and quads from Sweet Home 3D OBJWriter")
            vertices = [tuple(int(i)-1 if i else None for i in field.split("/"))
                        for field in fields]
            for i in range(1, len(vertices)-1):
                batches[material].extend((vertices[0], vertices[i], vertices[i+1]))

    root = ET.Element("COLLADA", xmlns="http://www.collada.org/2005/11/COLLADASchema",
                      version="1.4.1")
    asset = add(root, "asset")
    for field in ("created", "modified"):
        add(asset, field, "2026-12-05T00:00:00Z")
    add(asset, "unit", name="meter", meter=1)
    add(asset, "up_axis", "Z_UP")
    images = add(root, "library_images")
    effects = add(root, "library_effects")
    library = add(root, "library_materials")
    for material in batches:
        spec = materials[material]
        effect = add(effects, "effect", id=material + "-fx")
        profile = add(effect, "profile_COMMON")
        if "map_Kd" in spec:
            texture, = spec["map_Kd"]
            if Path(texture).name != texture:
                raise ValueError("Texture must be a local file")
            shutil.copyfile(str(SOURCE / texture), str(TARGET / texture))
            add(add(images, "image", id=material + "-image"), "init_from", texture)
            surface = add(add(profile, "newparam", sid="surface"), "surface", type="2D")
            add(surface, "init_from", material + "-image")
            add(add(add(profile, "newparam", sid="sampler"), "sampler2D"), "source", "surface")
        lambert = add(add(profile, "technique", sid="common"), "lambert")
        diffuse = " ".join(spec["Kd"]) + " 1"
        add(add(lambert, "ambient"), "color", diffuse)
        if "map_Kd" in spec:
            add(add(lambert, "diffuse"), "texture", texture="sampler", texcoord="UVSET")
        else:
            add(add(lambert, "diffuse"), "color", diffuse)
        if float(spec.get("d", ["1"])[0]) < 1:
            add(add(lambert, "transparent", opaque="A_ONE"), "color", "1 1 1 1")
            add(add(lambert, "transparency"), "float", spec["d"][0])
        add(add(library, "material", id=material + "-mat", name=material),
            "instance_effect", url="#" + material + "-fx")

    geometry = add(add(root, "library_geometries"), "geometry", id="approved_room")
    mesh = add(geometry, "mesh")
    source(mesh, "positions", points, "XYZ")
    source(mesh, "normals", normals, "XYZ")
    source(mesh, "uv", uvs, "ST")
    add(add(mesh, "vertices", id="vertices"), "input", semantic="POSITION", source="#positions")
    for material, corners in batches.items():
        textured = "map_Kd" in materials[material]
        tri = add(mesh, "triangles", material=material, count=len(corners)//3)
        add(tri, "input", semantic="VERTEX", source="#vertices", offset=0)
        add(tri, "input", semantic="NORMAL", source="#normals", offset=1)
        if textured:
            add(tri, "input", semantic="TEXCOORD", source="#uv", offset=2, set=0)
        add(tri, "p", " ".join(str(i) for v, t, n in corners
                                for i in ((v, n, t) if textured else (v, n))))
    scene = add(add(root, "library_visual_scenes"), "visual_scene", id="playroom")
    instance = add(add(scene, "node", id="room"), "instance_geometry", url="#approved_room")
    bindings = add(add(instance, "bind_material"), "technique_common")
    for material in batches:
        binding = add(bindings, "instance_material", symbol=material, target="#" + material + "-mat")
        if "map_Kd" in materials[material]:
            add(binding, "bind_vertex_input", semantic="UVSET", input_semantic="TEXCOORD", input_set=0)
    add(add(root, "scene"), "instance_visual_scene", url="#playroom")
    ET.ElementTree(root).write(str(TARGET / "playroom.dae"), encoding="utf-8", xml_declaration=True)
    print("{} vertices, {} triangles in {} material batches".format(
        len(points), sum(len(corners)//3 for corners in batches.values()), len(batches)))
    print("Mesh bounds (m):", [(min(axis), max(axis)) for axis in zip(*points)])


if __name__ == "__main__":
    convert()
