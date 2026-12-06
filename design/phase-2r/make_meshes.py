"""Generate original furniture meshes in centimetres, with Y up in OBJ."""
import math
import random
import sys
from pathlib import Path

from PIL import Image

OUT = Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)
PALETTE = dict(oak="C7A16E", edge="AD8456", cream="F3EDE2", sage="98AB95",
               blue="C3D6E2", mustard="DEBD8B", fabric="D9CAB7", wicker="BA935F",
               bear="B98259", muzzle="DCB58B", ink="382E27", leaf="73886D",
               coral="C88876", pillow="B9C6AE")


class Mesh:
    def __init__(self):
        self.vertices = []
        self.faces = []

    def patch(self, vertices, faces, material, smooth=False):
        start = len(self.vertices) + 1
        self.vertices.extend(vertices)
        self.faces.extend((material, smooth, [start + i for i in face]) for face in faces)

    def box(self, x, y, z, w, d, h, material, bevel=.4):
        b = min(bevel, w / 4, d / 4, h / 4)
        rings = []
        for height, inset in [(z, b), (z+b, 0), (z+h-b, 0), (z+h, b)]:
            a, c, k = w/2-inset, d/2-inset, b/2
            rings.extend((x+u, y+v, height) for u, v in [
                (-a+k,-c), (a-k,-c), (a,-c+k), (a,c-k),
                (a-k,c), (-a+k,c), (-a,c-k), (-a,-c+k)])
        faces = [tuple(reversed(range(8))), tuple(range(24,32))]
        for i in range(24):
            j = i // 8 * 8 + (i+1) % 8
            faces.append((i,j,j+8,i+8))
        self.patch(rings, faces, material)

    def lathe(self, x, y, profile, material, sides=24):
        rings = [(x+rx*math.cos(t*math.tau/sides), y+ry*math.sin(t*math.tau/sides), z)
                 for z, rx, ry in profile for t in range(sides)]
        last = len(rings)-sides
        faces = [(i, i//sides*sides+(i+1)%sides,
                  i//sides*sides+(i+1)%sides+sides, i+sides) for i in range(last)]
        self.patch(rings, faces, material, True)
        # Split the cap normals from the rounded sides.
        self.patch(rings[:sides], [tuple(reversed(range(sides)))], material)
        self.patch(rings[last:], [tuple(range(sides))], material)

    def oval(self, x, y, z, rx, ry, rz, material):
        profile = []
        for i in range(13):
            a = math.pi*i/12
            s = max(.001, math.sin(a))
            profile.append((z-rz*math.cos(a), rx*s, ry*s))
        self.lathe(x, y, profile, material)

    def save(self, name):
        directory = OUT / name
        directory.mkdir(exist_ok=True)
        materials = []
        for key, color in PALETTE.items():
            rgb = " ".join("{:.4f}".format(int(color[i:i+2], 16)/255) for i in (0,2,4))
            materials.append("newmtl {}\nKd {}\nKa 0.22 0.22 0.22\nKs 0 0 0\nNs 1\nillum 1\n"
                             .format(key, rgb))
        (directory / (name + ".mtl")).write_text("\n".join(materials))
        with (directory / (name + ".obj")).open("w") as stream:
            stream.write("mtllib {}.mtl\n".format(name))
            for x, y, z in self.vertices:
                stream.write("v {:.4f} {:.4f} {:.4f}\n".format(x,z,y))
            for key in PALETTE:
                for smooth in (False, True):
                    faces = [f for mat, mode, f in self.faces if mat == key and mode == smooth]
                    if faces:
                        stream.write("usemtl {}\ns {}\n".format(key,"1" if smooth else "off"))
                        for face in faces:
                            stream.write("f " + " ".join(map(str, reversed(face))) + "\n")


def sofa():
    m = Mesh()
    for x in (-73,73):
        for y in (-29,29):
            m.lathe(x,y,[(0,2,2),(10,3.3,3.3)],"oak",12)
    m.box(0,0,10,174,75,24,"sage",4)
    m.box(0,-30,32,173,16,44,"sage",6)
    for x in (-78,78):
        m.box(x,2,28,20,72,25,"sage",6)
    for x in (-33,33):
        m.box(x,7,33,65,55,10,"sage",4)
        m.box(x,-20,43,65,16,29,"pillow",5)
    m.box(-52,-8,43,24,13,23,"cream",4)
    m.box(49,-8,43,24,13,23,"mustard",4)
    m.save("sofa")


def shelving():
    m = Mesh()
    for z in (4,31,57):
        m.box(0,0,z,114,36,2,"oak")
    for x in (-56,-19,19,56):
        m.box(x,0,4,2,36,54,"edge")
    m.box(0,-17,4,114,2,55,"oak")
    for x, z, color in [(-37,6,"sage"),(0,6,"cream"),(37,6,"blue"),
                         (-37,33,"mustard"),(0,33,"blue"),(37,33,"sage")]:
        m.box(x,1,z,30,28,19,color,2)
        m.box(x,15,z+11,8,.8,2,"ink")
    for x in (-51,51):
        for y in (-13,13):
            m.box(x,y,0,7,7,4,"edge")
    m.save("shelf")

    m = Mesh()
    m.box(0,-10,0,68,3,65,"oak")
    for x in (-32,32):
        m.box(x,0,0,3,25,64,"edge")
    for z in (4,24,44):
        m.box(0,0,z,65,25,2,"oak")
        for i, color in enumerate(("cream","sage","coral","blue","mustard")):
            x = -23+i*11
            m.box(x,-1+i%2,z+2,8+i%3,4,12+(i*7)%8,color)
            m.box(x,-1+i%2,z+3,6,4.15,2,"cream")
        m.box(0,10,z+2,65,2,4,"oak")
    m.save("bookcase")


def dining():
    m = Mesh()
    m.lathe(0,0,[(46,34,34),(47,36,36),(49,36,36),(50,34,34)],"oak",48)
    for i in range(3):
        a = math.tau*i/3
        m.lathe(22*math.cos(a),22*math.sin(a),[(0,2,2),(46,3,3)],"edge",12)
    m.save("table")

    m = Mesh()
    for x in (-11,11):
        for y in (-10,10):
            h = 50 if y < 0 else 25
            m.lathe(x,y,[(0,1.4,1.4),(h,2,2)],"edge",12)
    m.box(0,0,24,29,28,3,"oak",1)
    m.box(0,-10,41,26,4,9,"oak",1)
    m.save("chair")


def accessories():
    m = Mesh()
    m.lathe(0,0,[(0,103,74),(.35,104,75),(.7,103,74)],"fabric",72)
    for rx in (95,99):
        # Thin annular seam with an open center.
        rings = [(a*math.cos(i*math.tau/72),a*.721*math.sin(i*math.tau/72),.73)
                 for a in (rx,rx+.45) for i in range(72)]
        m.patch(rings, [(i,i+72,(i+1)%72+72,(i+1)%72) for i in range(72)],"cream")
    m.save("rug")

    m = Mesh()
    for i in range(17):
        r = 16+i*.21
        m.lathe(0,0,[(i*1.45,r,r),(i*1.45+.65,r+.45,r+.45),(i*1.45+1.45,r,r)],
                "wicker" if i%2 else "oak",32)
    m.lathe(0,0,[(24.7,19.3,19.3),(26,20.5,20.5),(27,19.5,19.5)],"edge",32)
    m.oval(0,0,27,15,15,3,"cream")
    m.save("basket")

    m = Mesh()
    m.oval(0,0,7,7,7,7,"mustard")
    m.save("ball")
    m = Mesh()
    m.box(-7,1,0,7,7,7,"sage")
    m.box(3,3,0,8,7,5,"blue")
    m.box(8,-4,0,7,7,7,"oak")
    m.box(3,3,5,5,5,4,"coral")
    m.save("blocks")

    m = Mesh()
    for x in (-7,7):
        m.oval(x,4,4,5,7,4,"bear")
        m.oval(x,0,12,4,5,6,"bear")
        m.oval(x,0,26,3.6,3,3.6,"bear")
        m.oval(x,2.6,26,2,1,2,"muzzle")
        m.oval(x*.47,7,22,1,1,1,"ink")
    m.oval(0,0,11,8,6,9,"bear")
    m.oval(0,0,21,8,7.5,7,"bear")
    m.oval(0,7,19,4,2.5,3,"muzzle")
    m.oval(0,9,20,1.2,1,1,"ink")
    m.save("teddy")

    for index, colors in enumerate([("sage","mustard"),("blue","coral")]):
        m = Mesh()
        m.box(0,0,0,30,2,37,"oak")
        m.box(0,1,1.3,27,.3,34.4,"cream")
        m.oval(-3,1.2,14,7,.15,8,colors[0])
        m.oval(5,1.2,22,5,.15,5,colors[1])
        m.save("art"+str(index))

    m = Mesh()
    for i, color in enumerate(("sage","cream","blue","mustard","coral","sage","blue")):
        x = (i-3)*19
        z = 15 + .003*x*x
        m.patch([(x-9,0,z),(x+9,0,z),(x,0,z-13)],[(2,1,0)],color)
        if i:
            p = x-19
            prev = 15+.003*p*p
            m.patch([(p,0,prev),(x,0,z),(x,0,z+1),(p,0,prev+1)],[(0,1,2,3)],"edge")
    m.save("bunting")


def floor_texture():
    rng = random.Random(241)
    size = 512
    image = Image.new("RGB", (size,size))
    offsets = (0, 173, 361, 89, 270, 401, 118, 304)
    for y in range(size):
        row, edge = divmod(y, 64)
        for x in range(size):
            along = (x+offsets[row]) % size
            grain = math.sin(y*1.7+1.1*math.sin(x*math.tau/size))*2
            shade = grain+rng.gauss(0,1.45)+((row*13)%11)-5
            if edge == 0 or along == 0:
                shade -= 20
            elif edge == 1 or along == 1:
                shade -= 8
            image.putpixel((x,y),tuple(int(base+shade) for base in (204,172,130)))
    image.save(str(OUT / "oak.png"))


sofa()
shelving()
dining()
accessories()
floor_texture()
