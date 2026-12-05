#!/usr/bin/env python3
"""Build static SDF collision proxies in the approved plan's centimetres."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]


def element(parent, tag, value=None, **attrs):
    item = ET.SubElement(parent, tag, attrs)
    if value is not None:
        item.text = str(value)
    return item


def vector(values):
    return " ".join("{:.7g}".format(value) for value in values)


def geometry(parent, shape, dimensions):
    node = element(element(parent, "geometry"), shape)
    if shape == "box":
        element(node, "size", vector(d/100 for d in dimensions))
    else:
        element(node, "radius", dimensions[0]/100)
        if shape == "cylinder":
            element(node, "length", dimensions[1]/100)


def proxy(link, name, center, dimensions, shape="box", angles=(0,0,0), color=None):
    x, y, z = center
    pose = vector(((x-250)/100, (200-y)/100, z/100) + angles)
    coll = element(link, "collision", name=name)
    element(coll, "pose", pose)
    geometry(coll, shape, dimensions)
    if name in ("slab", "landing"):
        ode = element(element(element(coll, "surface"), "friction"), "ode")
        element(ode, "mu", 100)
        element(ode, "mu2", 50)
    if color is not None:
        visual = element(link, "visual", name=name)
        element(visual, "pose", pose)
        geometry(visual, shape, dimensions)
        material = element(visual, "material")
        for key in ("ambient", "diffuse"):
            element(material, key, color)


def box(link, name, x1, x2, y1, y2, z1, z2):
    proxy(link,name,((x1+x2)/2,(y1+y2)/2,(z1+z2)/2),(x2-x1,y2-y1,z2-z1))


def static_model(name):
    sdf = ET.Element("sdf", version="1.6")
    model = element(sdf,"model",name=name)
    element(model,"static","true")
    return sdf, model


def save(sdf, path):
    def indent(node, depth=0):
        if len(node):
            node.text = "\n" + "  "*(depth+1)
            for child in node:
                indent(child,depth+1)
            child.tail = "\n" + "  "*depth
        node.tail = "\n" + "  "*depth
    indent(sdf)
    ET.ElementTree(sdf).write(str(path),encoding="utf-8",xml_declaration=True)


def room():
    sdf, model = static_model("realistic_playroom")
    structure = element(model,"link",name="structure")
    visual = element(structure,"visual",name="approved_room")
    mesh = element(element(visual,"geometry"),"mesh")
    element(mesh,"uri","model://realistic_playroom/meshes/playroom.dae")
    box(structure,"slab",-15,515,-15,415,-10,0)
    # A level apron outside the clear doorway permits bounded crossing trials.
    proxy(structure,"landing",(100,459,-5),(104,88,10))
    apron = element(structure,"visual",name="doorway_floor_and_landing")
    element(apron,"pose","-1.5 -2.515 -0.05 0 0 0")
    geometry(apron,"box",(104,103,10))
    finish = element(apron,"material")
    for key in ("ambient","diffuse"):
        element(finish,key,"0.66 0.60 0.51 1")
    box(structure,"ceiling",0,500,0,400,250,255)
    box(structure,"east",500,515,-15,415,0,250)
    box(structure,"west",-15,0,-15,415,0,250)
    box(structure,"north_west",0,176,-15,0,0,250)
    box(structure,"north_east",344,500,-15,0,0,250)
    box(structure,"sill_wall",176,344,-15,0,0,104)
    box(structure,"window_header",176,344,-15,0,210,250)
    box(structure,"window_glazing",176,344,-9,-6,104,210)
    box(structure,"south_west",0,48,400,415,0,250)
    box(structure,"south_east",152,500,400,415,0,250)
    box(structure,"door_header",48,152,400,415,213,250)
    box(structure,"left_jamb",48,54.25,397,418,0,213)
    box(structure,"right_jamb",145.75,152,397,418,0,213)
    box(structure,"frame_header",54.25,145.75,397,418,207,213)

    sofa = element(model,"link",name="sofa")
    box(sofa,"seat",149,323,10.5,85.5,10,43)
    box(sofa,"back",149,323,10,36,43,76)
    for side, x in enumerate((158,314)):
        box(sofa,"arm_"+str(side),x-10,x+10,14,86,43,53)
        for row, y in enumerate((19,77)):
            proxy(sofa,"leg_{}_{}".format(side,row),(x,y,5),(3.3,10),"cylinder")
    cubbies = element(model,"link",name="cubbies")
    box(cubbies,"cabinet",5,41,173,287,4,59)
    for i, (x,y) in enumerate((x,y) for x in (10,36) for y in (179,281)):
        proxy(cubbies,"foot_"+str(i),(x,y,2),(7,7,4))
    books = element(model,"link",name="books")
    box(books,"shelving",35,103,4.5,29.5,0,65)

    table = element(model,"link",name="activity_table")
    proxy(table,"top",(435,271,48),(36,4),"cylinder")
    for index in range(3):
        angle = index*math.tau/3
        point = (435+22*math.cos(angle),271+22*math.sin(angle),23)
        proxy(table,"leg_"+str(index),point,(3,46),"cylinder")
    for row, y in enumerate((221,321)):
        chair = element(model,"link",name=("north_chair","south_chair")[row])
        box(chair,"seat",419.5,448.5,y-14,y+14,24,27)
        back_y = y + (-10,10)[row]
        box(chair,"back",421,447,back_y-2,back_y+2,41,50)
        for i, (x, leg_y) in enumerate((x,v) for x in (423,445) for v in (y-10,y+10)):
            h = 50 if leg_y == back_y else 25
            proxy(chair,"leg_"+str(i),(x,leg_y,h/2),(2,h),"cylinder")

    props = element(model,"link",name="floor_props")
    proxy(props,"basket",(56,335,15),(20.5,30),"cylinder")
    proxy(props,"plant_pot",(466,42,9),(14,18),"cylinder")
    proxy(props,"ball",(320,256,7.73),(7,),"sphere")
    save(sdf,ROOT/"models"/"realistic_playroom"/"model.sdf")


def hazards():
    toys = "0.52 0.24 0.16 1"
    wood = "0.69 0.52 0.29 1"
    ink = "0.16 0.15 0.14 1"
    objects = {
        "scattered_toys": [
            ("block_0",(190,281,3),(8,8,6),"box",(0,0,.3),toys),
            ("block_1",(176,292,5),(5,),"sphere",(0,0,0),wood),
            ("block_2",(200,296,2.5),(7,5,5),"box",(0,0,-.3),"0.35 0.52 0.62 1"),
        ],
        "fallen_chair": [
            ("seat",(362,141,14),(29,3,28),"box",(0,0,0),wood),
            ("back",(362,166,4),(26,9,5),"box",(0,0,0),wood),
        ] + [("leg_"+str(i),(x,134,z),(4,39 if z == 3 else 24,4),"box",(0,0,0),wood)
             for i,(x,z) in enumerate((x,z) for x in (350,374) for z in (3,24))],
        "loose_cable": [
            ("section_"+str(i),(x,y,.6),(length,1.2,1.2),"box",(0,0,yaw),ink)
            for i,(x,y,length,yaw) in enumerate(((333,338,18,.2),(348,334,15,.35),(360,328,14,.55)))
        ],
        "small_object_cluster": [
            ("token_"+str(i),(x,y,.7),(1.8,1.4),"cylinder",(0,0,0),toys)
            for i,(x,y) in enumerate(((128,249),(131,253),(136,250)))
        ],
        "hot_liquid_proxy": [
            ("cup",(296,323,5),(4.2,10),"cylinder",(0,0,0),toys),
            ("contents_marker",(296,323,10.05),(3.6,.10),"cylinder",(0,0,0),ink),
        ],
        "sharp_object_proxy": [
            ("inert_visual_marker",(340,104,.5),(13,2,1),"box",(0,0,.4),"0.52 0.57 0.61 1"),
            ("handle",(346,107,1),(5,3,2),"box",(0,0,.4),ink),
        ],
    }
    directory = ROOT/"models"/"hazards"
    directory.mkdir(exist_ok=True)
    for name, parts in objects.items():
        sdf, model = static_model(name)
        link = element(model,"link",name="prop")
        for part in parts:
            proxy(link,*part)
        save(sdf,directory/(name+".sdf"))


if __name__ == "__main__":
    room()
    hazards()
