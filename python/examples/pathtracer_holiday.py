"""Build the holiday reference reconstruction and run it in TDS's pathtracer_demo.

    conda activate metamorphysics
    python python/examples/pathtracer_holiday.py --build
    python python/examples/pathtracer_holiday.py --headless 256 --save holiday.png
    python python/examples/pathtracer_holiday.py                         # interactive demo

The generated, embedded-buffer glTF is also used by the WebGPU scene catalog.
The bundled asset works offline in the source checkout and installed examples package.
"""

import argparse
import base64
import io
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / "assets" / "holiday"
DEMO = ROOT / "pathtracer_demo.py"
CAMERA = dict(target=(0, 1.98, 0), distance=9.1, yaw=180, pitch=-4.8, fov=38)
LAMP = ((-1.85, 4.05, .75), (1.8, 0, 0), (0, 0, 1.7), (9.0, 8.5, 7.5))


class Scene:
    def __init__(self):
        self.parts = {}
        self.materials = []
        self.textures = []

    def material(self, name, color, roughness=.5, metal=0, glass=False, emit=None, texture=None, ior=1.5):
        mat = dict(name=name, pbrMetallicRoughness=dict(baseColorFactor=[*color, 1],
                   roughnessFactor=roughness, metallicFactor=metal))
        ext = {}
        if glass:
            ext.update(KHR_materials_transmission=dict(transmissionFactor=1), KHR_materials_ior=dict(ior=ior))
        if emit:
            strength = max(1., max(emit))
            mat.update(emissiveFactor=[e / strength for e in emit], doubleSided=True)
            ext["KHR_materials_emissive_strength"] = dict(emissiveStrength=strength)
        if texture is not None:
            mat["pbrMetallicRoughness"]["baseColorTexture"] = dict(index=len(self.textures))
            self.textures.append(texture)
        if ext:
            mat["extensions"] = ext
        self.materials.append(mat)
        return len(self.materials) - 1

    def add(self, material, mesh):
        self.parts.setdefault(material, []).append(mesh)

    def box(self, material, center, size, yaw=0, uv_offset=None):
        import trimesh
        mesh = trimesh.creation.box(extents=size)
        if yaw:
            mesh.apply_transform(trimesh.transformations.rotation_matrix(math.radians(yaw), [0, 1, 0]))
        mesh.apply_translation(center)
        # Split box corners for hard normals, preserving smooth curved meshes.
        mesh = trimesh.Trimesh(mesh.vertices[mesh.faces].reshape(-1, 3),
                               np.arange(len(mesh.faces) * 3).reshape(-1, 3), process=False)
        if uv_offset is not None:
            mesh.metadata["uv"] = mesh.vertices[:, [0, 2]] * .85 + uv_offset
        self.add(material, mesh)

    def sphere(self, material, center, scale, rotation=0, detail=3):
        import trimesh
        mesh = trimesh.creation.icosphere(subdivisions=detail)
        mesh.apply_scale(scale)
        if rotation:
            mesh.apply_transform(trimesh.transformations.rotation_matrix(rotation, [0, 0, 1]))
        mesh.apply_translation(center)
        self.add(material, mesh)

    def tube(self, material, points, radius, sides=8):
        """Parallel transported frames keep curved cables and tapered spouts smooth."""
        import trimesh
        pts = np.asarray(points, dtype=float)
        radii = np.broadcast_to(radius, (len(pts),))
        tangent = np.gradient(pts, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        basis = np.array([0., 0., 1.])
        if abs(tangent[0] @ basis) > .9:
            basis = np.array([0., 1., 0.])
        frames = []
        for t in tangent:
            basis = basis - t * np.dot(t, basis)
            basis /= np.linalg.norm(basis)
            frames.append((basis.copy(), np.cross(t, basis)))
        angle = np.arange(sides) * (2 * math.pi / sides)
        verts = [p + r * (np.cos(a) * u + np.sin(a) * v)
                 for p, r, (u, v) in zip(pts, radii, frames) for a in angle]
        faces = []
        for j in range(len(pts) - 1):
            for i in range(sides):
                a, b = j * sides + i, j * sides + (i + 1) % sides
                faces.extend([(a, b, b + sides), (a, b + sides, a + sides)])
        self.add(material, trimesh.Trimesh(verts, faces, process=False))

    def lathe(self, material, center, profile, direction=(0, 1, 0), sides=48):
        import trimesh
        # Profile traverses bottom to top; normals point outward.
        angles = np.arange(sides) * 2 * math.pi / sides
        verts = [(r * math.cos(a), h, r * math.sin(a)) for r, h in profile for a in angles]
        faces = []
        for j in range(len(profile) - 1):
            for i in range(sides):
                a, b = j * sides + i, j * sides + (i + 1) % sides
                faces.extend([(a, a + sides, b), (b, a + sides, b + sides)])
        mesh = trimesh.Trimesh(verts, faces, process=False)
        mesh.apply_transform(trimesh.geometry.align_vectors([0, 1, 0], direction))
        mesh.apply_translation(center)
        self.add(material, mesh)

    def save(self, path):
        import trimesh
        from PIL import Image
        doc = dict(asset=dict(version="2.0", generator="TinyPathTracer holiday_scene.py"),
                   scene=0, scenes=[dict(nodes=[])], nodes=[], meshes=[], materials=self.materials,
                   buffers=[], bufferViews=[], accessors=[], images=[], textures=[])
        data = bytearray()

        def view(raw):
            data.extend(b"\0" * (-len(data) % 4))
            index = len(doc["bufferViews"])
            doc["bufferViews"].append(dict(buffer=0, byteOffset=len(data), byteLength=len(raw)))
            data.extend(raw)
            return index

        def array(a, kind, dtype="<f4"):
            a = np.asarray(a, dtype=dtype)
            accessor = dict(bufferView=view(a.tobytes()), componentType=5126 if dtype == "<f4" else 5125,
                            count=len(a), type=kind)
            if kind == "VEC3":
                accessor.update(min=a.min(axis=0).tolist(), max=a.max(axis=0).tolist())
            doc["accessors"].append(accessor)
            return len(doc["accessors"]) - 1

        for image in self.textures:
            png = io.BytesIO()
            Image.fromarray(image).save(png, format="PNG")
            doc["images"].append(dict(bufferView=view(png.getvalue()), mimeType="image/png"))
            doc["textures"].append(dict(source=len(doc["images"]) - 1))
        for material, meshes in self.parts.items():
            # Resolve each component's normals before concatenating; touching objects stay distinct.
            normals = np.concatenate([m.vertex_normals for m in meshes])
            mesh = trimesh.util.concatenate(meshes)
            vertices = np.asarray(mesh.vertices)
            uv = np.concatenate([m.metadata.get("uv", m.vertices[:, [0, 2]] * .7) for m in meshes])
            primitive = dict(attributes=dict(POSITION=array(vertices, "VEC3"), NORMAL=array(normals, "VEC3"),
                                            TEXCOORD_0=array(uv, "VEC2")),
                             indices=array(mesh.faces.reshape(-1), "SCALAR", "<u4"), material=material)
            doc["meshes"].append(dict(name=self.materials[material]["name"], primitives=[primitive]))
            doc["nodes"].append(dict(mesh=len(doc["meshes"]) - 1, translation=[0, 0, 0], rotation=[0, 0, 0, 1]))
            doc["scenes"][0]["nodes"].append(len(doc["nodes"]) - 1)
        doc["buffers"] = [dict(byteLength=len(data), uri="data:application/octet-stream;base64," +
                               base64.b64encode(data).decode())]
        doc["extensionsUsed"] = ["KHR_materials_transmission", "KHR_materials_ior", "KHR_materials_emissive_strength"]
        doc["extras"] = dict(holiday=dict(camera=CAMERA, lamp=LAMP, exposure=1.0))
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(doc, separators=(",", ":")))
        temporary.replace(path)
        components = sum(len(group) for group in self.parts.values())
        print(f"Built {path.relative_to(ROOT)}: {components} components, "
              f"{sum(len(m.faces) for group in self.parts.values() for m in group):,} triangles; "
              f"{path.stat().st_size / 1e6:.1f} MB", flush=True)


def marble_texture(black=False):
    """Turbulent mineral bands, grey veins, and fine stone grain, tiled seamlessly."""
    from scipy.ndimage import gaussian_filter
    rng = np.random.default_rng(32)
    n = 512
    y, x = np.indices((n, n)) / n
    def noise(sigma):
        f = gaussian_filter(rng.normal(size=(n, n)), sigma, mode="wrap")
        return f / f.std()
    cloud = noise(35)
    turbulence = .20 * cloud + .065 * noise(12) + .018 * noise(4) + .004 * noise(1.2)
    field = np.sin(2 * np.pi * (2 * x + 3 * y + turbulence))
    branches = np.sin(2 * np.pi * (5 * x - 2 * y + turbulence * 1.5))
    vein = .72 * np.exp(-abs(field) * 85) + .23 * np.exp(-abs(field) * 15)
    vein += .17 * np.exp(-abs(branches) * 90) * np.exp(-abs(field) * 2)
    grain = rng.normal(0, .009, (n, n))
    shade = np.clip(.94 + .055 * cloud - .67 * vein + grain, .15, 1)
    if black:
        shade = np.clip(.45 + .30 * vein + .04 * cloud + grain, .1, 1)
    return (shade[..., None] * np.array([250, 246, 239])).astype(np.uint8)


def lettering(scene, material, sides, gold, gold_edges):
    import trimesh
    from matplotlib.textpath import TextPath, TextToPath
    from matplotlib.font_manager import FontProperties
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    font = FontProperties(family="Liberation Sans", weight="normal", size=1)
    path = TextPath((0, 0), "Happy Holidays to Ray Tracers", size=1, prop=font)
    gold_start = TextToPath().get_text_width_height_descent("Happy Holidays to ", font, False)[0]
    rings = sorted([Polygon(p) for p in path.to_polygons() if len(p) >= 3], key=lambda p: -p.area)
    # Contours alternate filled outlines and counters (holes in a, p, R, ...).
    polys = []
    for ring in rings:
        inside = next((i for i, p in enumerate(polys) if p.contains(ring)), None)
        if inside is None:
            polys.append(ring)
        else:
            polys[inside] = polys[inside].symmetric_difference(ring)
    bounds = unary_union(polys).bounds
    scale = 6.15 / (bounds[2] - bounds[0])
    for poly in polys:
        mesh = trimesh.creation.extrude_polygon(poly.buffer(.004), .04 / scale)
        mesh.apply_scale(scale)
        mesh.apply_translation([-3.075 - bounds[0] * scale, 3.09, -1.565])
        front = mesh.face_normals[:, 2] > .5
        is_gold = poly.bounds[0] >= gold_start - .01
        face_material = gold if is_gold else material
        for mat, mask in [(face_material, front), (gold_edges if is_gold else sides, ~front)]:
            part = mesh.submesh([np.flatnonzero(mask)], append=True)
            if mat == face_material:
                # Flat caps must not inherit side-wall normals: those turn the last
                # gold glyphs away from the softbox and make them appear almost black.
                part = trimesh.Trimesh(part.vertices[part.faces].reshape(-1, 3),
                                       np.arange(len(part.faces)*3).reshape(-1, 3), process=False)
            scene.add(mat, part)


def build():
    import trimesh
    from scipy.interpolate import PchipInterpolator, CubicSpline
    s = Scene()
    wall = s.material("Warm plaster", (.70, .66, .59), .95)
    redwall = s.material("Deep vermilion wall", (.29, .014, .009), .88)
    greenwall = s.material("Forest green wall", (.009, .065, .023), .9)
    ivory = s.material("Ivory plinths", (.73, .70, .60), .30)
    ceramic = s.material("Glazed_Ceramic_porcelain", (.70, .73, .67), .34)
    tea = s.material("Glazed_Ceramic_oxblood_teapot", (.18, .034, .012), .11)
    gold = s.material("Polished gold", (.91, .62, .22), .075, metal=1)
    silver = s.material("Mirror silver", (.83, .86, .83), .065, metal=1)
    ruby = s.material("Ruby ornament", (.48, .006, .013), .095, metal=1)
    glass = s.material("Clear crystal ornaments", (1, 1, 1), .0, glass=True)
    brightglass = s.material("Bright clear crystal sphere", (1, 1, 1), .0, glass=True, ior=1.45)
    lampmetal = s.material("Satin warm grey lamp", (.36, .36, .32), .27)
    dark = s.material("Cable rubber", (.032, .027, .016), .6)
    brass = s.material("String light copper wire", (.24, .14, .045), .34, metal=1)
    pine = [s.material(f"Evergreen needles {i}", c, .7) for i, c in enumerate(
        [(.015, .052, .02), (.027, .09, .031), (.046, .115, .044)])]
    bark = s.material("Pine twig", (.065, .025, .009), .85)
    bulbs = s.material("Warm fairy light filaments", (1, .86, .54), emit=(180, 110, 32))
    bulbglass = s.material("Fairy light warm tips", (1, .78, .32), emit=(90, 52, 12))
    floorbulbs = s.material("Floor fairy light filaments", (1, .86, .54), emit=(50, 30, 8))
    floortips = s.material("Floor fairy light tips", (1, .78, .32), emit=(24, 14, 3))
    lampwhite = s.material("Lamp white enamel", (.8, .77, .65), .3)
    lampemit = s.material("Lamp luminous diffuser", (1, .91, .68), emit=(16, 13, 8))
    letters = s.material("Bright white lettering faces", (1, 1, 1), emit=(4, 4, 4))
    goldletters = s.material("Ray Tracers soft gold faces", (1, 1, 1), emit=(1.4, .9, .30))
    goldedges = s.material("Ray Tracers reflective gold edges", (.95, .78, .50), .20, metal=1)
    lettersides = s.material("Champagne lettering bevels", (.64, .51, .31), .34)
    marble = s.material("Polished veined ivory marble", (.48, .48, .46), .17, texture=marble_texture())
    black = s.material("Polished black marble", (.032, .035, .032), .14, texture=marble_texture(black=True))
    fill = s.material("Front photographic fill", (1, 1, 1), emit=(3.0, 2.9, 2.7))
    highfill = s.material("High frontal studio strip", (1, 1, 1), emit=(12, 11.2, 9.8))

    # Open-front Cornell room, with a real ceiling and tiled reflective stone floor.
    s.box(wall, (0, 2.3, -1.68), (7.6, 4.6, .16))
    s.box(redwall, (-3.88, 2.3, 1.5), (.16, 4.6, 6.5))
    s.box(greenwall, (3.88, 2.3, 1.5), (.16, 4.6, 6.5))
    s.box(wall, (0, 4.30, 1.5), (7.9, .16, 6.5))
    for ix in range(10):
        for iz in range(11):
            s.box(marble if (ix + iz) % 2 else black,
                  (-3.96 + (ix + .5) * .88, -.035, -1.47 + (iz + .5) * .62), (.878, .07, .618),
                  uv_offset=np.random.default_rng(ix*37+iz).uniform(-5, 5, 2))
    s.box(ivory, (-.85, .855, .08), (1.55, 1.71, 1.35), yaw=40)
    s.box(ivory, (.86, .555, .28), (1.5, 1.11, 1.25), yaw=-35)
    lettering(s, letters, lettersides, goldletters, goldedges)
    # This soft fill sits behind the camera and appears only in reflections. The sampled
    # high left key retains the sculptural shadows on the bunny and teapot.
    s.add(fill, trimesh.Trimesh([[-7.2,4.5,10], [7.2,4.5,10], [7.2,1.2,10], [-7.2,1.2,10]],
                               [[0,1,2],[0,2,3]], process=False))
    # Above the camera frustum and beyond the room's front edge, this strip lifts
    # the upper wall while leaving the sculpted key-light shadows intact.
    s.add(highfill, trimesh.Trimesh([[-1.6,4.4,5.2], [1.6,4.4,5.2],
                                   [1.6,4.05,5.2], [-1.6,4.05,5.2]],
                                  [[0,1,2],[0,2,3]], process=False))

    # Teapot: continuous curved body and lid, swept tapered spout, oval handle.
    cx, cy, cz = -1.0, 1.715, .17
    def profile(points, count=40):
        h = np.array([p[1] for p in points])
        r = np.array([p[0] for p in points])
        ys = np.linspace(h[0], h[-1], count)
        return list(zip(PchipInterpolator(h, r)(ys), ys))
    s.lathe(tea, (cx, cy, cz), profile([(.0, 0), (.42, .035), (.51, .11), (.55, .27),
             (.50, .49), (.43, .62), (.32, .64)]))
    s.lathe(tea, (cx, cy, cz), profile([(.0, .638), (.34, .641), (.40, .66), (.33, .70), (.03, .73)]))
    s.lathe(tea, (cx, cy, cz), [(.03, .72), (.055, .75), (.065, .80), (.10, .82), (.09, .855), (0, .86)])
    t = np.linspace(0, 1, 40)
    sp = CubicSpline([0, .35, .7, 1], [[cx+.43, cy+.19, cz], [cx+.72, cy+.29, cz],
                     [cx+.84, cy+.61, cz], [cx+1.04, cy+.68, cz]])(t)
    s.tube(tea, sp, .135 * (1-t) ** 1.2 + .025, sides=20)
    # Inner spout rim, a small dark recess visible at the opening.
    s.lathe(dark, sp[-1] - (sp[-1]-sp[-2])*.4, [(.019, 0), (.019, .006)],
            direction=(sp[-1]-sp[-2])/np.linalg.norm(sp[-1]-sp[-2]), sides=24)
    handle = CubicSpline([0, .25, .5, .75, 1],
                         [[cx-.43,cy+.53,cz], [cx-.78,cy+.56,cz], [cx-.86,cy+.42,cz],
                          [cx-.72,cy+.22,cz], [cx-.43,cy+.12,cz]])(np.linspace(0, 1, 60))
    s.tube(tea, handle, .049, 12)

    # Stanford bunny, with its characteristic asymmetric ears and haunches.
    bunny = np.load(ASSETS / "sources/bunny.npz")
    mesh = trimesh.Trimesh(bunny["vertices"], bunny["faces"], process=False)
    # Keep the original scan topology and smooth vertex normals: subdivision adds
    # no scan detail and is unnecessary at the bunny's size in the image.
    mesh.apply_transform(trimesh.transformations.rotation_matrix(math.radians(-12), [0, 1, 0]))
    mesh.apply_scale(1.27 / mesh.extents[1])
    lo, hi = mesh.bounds
    mesh.apply_translation([.90-(lo[0]+hi[0])/2, 1.115-lo[1], .40-(lo[2]+hi[2])/2])
    s.add(ceramic, mesh)

    # Ornaments, each with a corrugated metal crown and wire hanging loop.
    def ornament(mat, center, radius, tilt=0):
        s.sphere(mat, center, radius, detail=3)
        axis = np.array([math.sin(tilt), math.cos(tilt), 0])
        top = np.array(center) + axis * radius
        s.lathe(gold if mat != silver else silver, top,
                [(radius*.14, 0), (radius*.155, .025), (radius*.13, .12), (radius*.08, .13)], axis, 32)
        for a in np.linspace(0, 2*math.pi, 14, endpoint=False):
            p = top + [radius*.14*math.cos(a), .02, radius*.14*math.sin(a)]
            s.tube(brass, [p, p + axis*.075], .004, 5)
        a = np.linspace(0, 2*math.pi, 28)
        s.tube(brass, top + np.c_[.055*np.cos(a), .16+.065*np.sin(a), np.zeros_like(a)], .005, 6)
    ornament(gold, (-2.73, .56, -.20), .55, -.28)
    ornament(gold, (-1.80, .46, 1.10), .45, .8)
    ornament(silver, (-3.15, .26, .35), .25, -.2)
    ornament(ruby, (2.65, .57, .15), .56, .25)
    ornament(silver, (1.85, .36, 1.00), .34, -.5)
    ornament(glass, (3.15, .35, .70), .34, .1)
    s.sphere(brightglass, (.08, .44, 1.45), .43, detail=4)

    # Architect's task lamp: weighted base, two paired arms, joints, springs, hollow shade.
    s.lathe(lampmetal, (-3.10, 0, 1.75), [(0, .015), (.46, .015), (.55, .05), (.56, .07),
              (.53, .10), (.41, .13), (.25, .155), (0, .16)])
    A, B, C = np.array([-3.0, .23, 1.7]), np.array([-3.74, 1.65, 1.2]), np.array([-2.80, 2.65, .55])
    # Rectangular arm rails are modelled as narrow boxes aligned to the arm vector.
    for p, q in [(A, B), (B, C)]:
        for dz in [-.075, .075]:
            m = trimesh.creation.box(extents=(.045, np.linalg.norm(q-p), .042))
            m.apply_transform(trimesh.geometry.align_vectors([0, 1, 0], q-p))
            m.apply_translation((p+q)/2 + [0, 0, dz])
            s.add(lampmetal, m)
        for pnt in [p, q]:
            s.lathe(lampmetal, pnt + [0, 0, -.115], [(0, 0), (.09, .001), (.09, .23), (0, .231)], (0, 0, 1), 32)
            s.lathe(silver, pnt + [0, 0, .118], [(0, 0), (.034, .001), (.034, .012), (0, .013)], (0, 0, 1), 24)
    # Coiled tension spring along the lower section.
    t = np.linspace(0, 1, 240)
    axis = B-A
    s.tube(silver, A + .24*axis + t[:, None]*.32*axis +
           np.c_[.033*np.cos(t*math.pi*36), np.zeros_like(t), .033*np.sin(t*math.pi*36)], .006, 5)
    neck = np.array([-2.56, 2.91, .52])
    s.tube(lampmetal, [C, neck], .055, 16)
    direction = np.array([.50, -.76, .43]); direction /= np.linalg.norm(direction)
    shade = neck + direction*.06
    s.lathe(lampmetal, shade, [(0, 0), (.115, .02), (.125, .24), (.19, .48), (.35, .78), (.38, .83)], direction)
    s.lathe(lampwhite, shade, [(.113, .11), (.12, .24), (.18, .48), (.34, .78), (.37, .828)], direction)
    s.lathe(lampemit, shade+direction*.807, [(0, 0), (.36, .002)], direction)
    for a in np.linspace(0, 2*math.pi, 9, endpoint=False):
        # Vent slots on the small rear shade housing.
        pos = shade + [.13*math.cos(a), .025, .13*math.sin(a)]
        s.tube(dark, [pos, pos+direction*.08], .009, 6)

    # Dense evergreen sprigs: individual tapered needles, laid under the baubles.
    rng = np.random.default_rng(24)
    def sprig(origin, direction, length):
        origin, direction = np.array(origin), np.array(direction)
        direction /= np.linalg.norm(direction)
        s.tube(bark, [origin, origin+direction*length], .011, 6)
        side = np.cross(direction, [0, 1, 0]); side /= np.linalg.norm(side)
        for t in np.linspace(.04, 1, 30):
            p = origin + direction*length*t
            for sign in [-1, 1]:
                for layer in [0, 1]:
                    n = .12 * (1-.45*t) * rng.uniform(.8, 1.3)
                    d = side*sign*.85 + direction*.40 + np.array([0, .4+layer*.7, 0])
                    # A three-face tapered needle preserves the tiny silhouette while
                    # avoiding the eight triangles of the old four-sided tube.
                    axis = d / np.linalg.norm(d)
                    u = np.cross(axis, [0, 1, 0]); u /= np.linalg.norm(u)
                    v = np.cross(axis, u)
                    ring = [p + .0055*(math.cos(a)*u+math.sin(a)*v)
                            for a in [0, 2*math.pi/3, 4*math.pi/3]]
                    s.add(pine[int(rng.integers(3))], trimesh.Trimesh(
                        [*ring, p+n*d], [[0,1,3],[1,2,3],[2,0,3]], process=False))
    for center in [(-2.35, .065, 1.20), (2.6, .055, 1.1), (.62, 1.11, .5)]:
        for a in np.linspace(-.4, 2*math.pi-.4, 10, endpoint=False):
            sprig(center, [math.cos(a), rng.uniform(-.01, .06), math.sin(a)], rng.uniform(.35, .7))
    # Several small pine cones nested into the greenery.
    for x, y, z in [(-2.0,.13,1.7), (2.53,.12,1.82), (2.9,.1,1.36)]:
        for row in range(6):
            for i in range(8):
                a = (i+row*.5)*math.pi/4
                r = .09*math.sin((row+1)*math.pi/8)
                s.sphere(bark, (x+r*math.cos(a), y+row*.035, z+r*math.sin(a)), (.045,.03,.025), detail=0)

    # Draped copper fairy-light cable, with tiny warm LED capsules along its length.
    def string(points, lights, floor=False):
        points = np.asarray(points, float)
        ts = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        ts /= ts[-1]
        curve = CubicSpline(ts, points, bc_type="natural")
        s.tube(brass, curve(np.linspace(0, 1, 160)), .006, 6)
        for t in np.linspace(.015, .985, lights):
            p = curve(t)
            d = rng.normal(size=3); d[1] = abs(d[1])+.5
            d /= np.linalg.norm(d)
            s.tube(brass, [p, p+d*.028], .009, 4)
            # Fewer facets on subpixel emitters; match the old emitting surface area.
            s.tube(floortips if floor else bulbglass, [p+d*.025, p+d*.074],
                   [.015*1.04, .009*1.04], 4)
            s.sphere(floorbulbs if floor else bulbs, p+d*.066, .013*1.104, detail=0)
    string([[-3.4,.07,1.9],[-2.85,.07,1.5],[-2.45,.09,2.15],[-1.5,.05,1.95],[-.8,.1,2.3],
            [.1,.08,2.1],[1,.08,2.25],[1.8,.09,1.92],[2.6,.1,2.1],[3.4,.09,1.6],[3.55,.12,.65]], 34, floor=True)
    # Follow the rotated plinth closely: the emissive capsules light the adjoining stone.
    tall = np.array([[-.81,1.74,-.65],[-.81,1.45,-.3],[-.81,.90,.35],[-.75,.54,.71],
                     [0,.52,.71],[.73,1.06,.71],[.79,1.7,.35],[.4,1.74,-.3],[-.4,1.74,-.5]])
    transform = trimesh.transformations.rotation_matrix(math.radians(40), [0,1,0])
    tall = trimesh.transform_points(tall, transform) + [-.85,0,.08]
    string(tall, 24)
    string([[.0,1.73,.0],[.38,1.19,.45],[1.05,1.10,1.1],[1.65,1.12,1.0],[1.8,.6,1.25],
            [1.5,.08,1.75],[.75,.07,1.9],[.58,.4,1.6]], 18)
    # Lamp's power cord on the floor.
    cord = CubicSpline(np.arange(6), [[-3.02,.03,2.1],[-3.5,.02,2.4],[-2.5,.02,2.9],
                      [-2.05,.02,2.7],[-2.3,.02,2.45],[-1.75,.02,2.6]])
    s.tube(dark, cord(np.linspace(0, 5, 100)), .012, 5)
    ASSETS.mkdir(parents=True, exist_ok=True)
    s.save(ASSETS / "holiday.gltf")
    # Keep the source checkout's static WebGPU viewer in sync with the packaged asset.
    web = ROOT.parent.parent / "src/visualizer/webgpu/assets/holiday"
    if web.parent.parent.is_dir():
        import shutil
        web.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ASSETS / "holiday.gltf", web / "holiday.gltf")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build", action="store_true", help="regenerate the glTF and exit")
    parser.add_argument("--demo", type=Path, default=DEMO, help="location of TDS pathtracer_demo.py")
    parser.add_argument("--watch", action="store_true", help="reload the interactive scene when the glTF changes")
    args, remaining = parser.parse_known_args()
    if args.build or not (ASSETS / "holiday.gltf").exists():
        build()
    if args.build:
        return
    import importlib.util
    spec = importlib.util.spec_from_file_location("pathtracer_demo", args.demo)
    demo = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(args.demo.parent))
    spec.loader.exec_module(demo)
    demo.MODELS["holiday"] = dict(build="holiday", credit="Holiday still life; Stanford bunny scan",
                                  camera=CAMERA, sky=None, lamp=LAMP, lamp_seen=True,
                                  tonemap="aces", exposure=1.0,
                                  settings=dict(specular_bounces=14, denoise_passes=3, firefly_clamp=20))
    def build_holiday(viewer):
        scene = json.loads((ASSETS / "holiday.gltf").read_text())
        return demo.build_cornell2026(viewer.p, viewer.r, viewer.offset("holiday"), scene)
    demo.Viewer.build_holiday = build_holiday
    if args.watch:
        active = dict(viewer=None, stamp=0)
        original_show, original_update = demo.Viewer.show, demo.FlyCamera.update
        def show(viewer, name):
            original_show(viewer, name)
            active.update(viewer=viewer, stamp=(ASSETS / "holiday.gltf").stat().st_mtime_ns)
        def update(fly):
            original_update(fly)
            viewer = active["viewer"]
            stamp = (ASSETS / "holiday.gltf").stat().st_mtime_ns
            if viewer is not None and viewer.name == "holiday" and stamp != active["stamp"]:
                try:
                    # Wait for a complete glTF when the builder is still writing it.
                    metadata = json.loads((ASSETS / "holiday.gltf").read_text())["extras"]["holiday"]
                except (json.JSONDecodeError, KeyError):
                    return
                demo.MODELS["holiday"].update(camera=metadata["camera"], lamp=metadata["lamp"])
                viewer.r.remove_all_instances()
                viewer.loaded.clear()
                viewer.show("holiday")
                fly.reset(viewer.camera)
                print("Holiday preview reloaded", flush=True)
        demo.Viewer.show, demo.FlyCamera.update = show, update
    # Use the demo's normal viewer, camera, interactive controls, and headless renderer.
    sys.argv = [str(args.demo), "holiday", "--width", "1024", "--height", "576",
                *(["--idle", "0"] if args.watch else []), *remaining]
    demo.main()


if __name__ == "__main__":
    main()
