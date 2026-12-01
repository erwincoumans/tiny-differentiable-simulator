"""Path-traced models from Morgan McGuire's Computer Graphics Archive (https://casual-effects.com/data).

pytinyopengl3 loads each model (OBJ, MTL and textures, with tinyobjloader and stb_image) and traces it with
TinyPathTracer (C++/CUDA, src/visualizer/opengl/tiny_path_tracer.h); the materials come from the .mtl files
(tiny_obj_shapes.h). The models are not part of this repository: each is downloaded on first use into
$TINY_CASUAL_EFFECTS_DIR, or ~/.cache/tinyopengl3/casual-effects, and reused from there.

    python pathtracer_casual_effects.py                   # a window: the cube, then the others from its menu
    python pathtracer_casual_effects.py sponza            # start with Crytek Sponza (78 MB download)
    python pathtracer_casual_effects.py cornell --variant CornellBox-Original
    CUDA_VISIBLE_DEVICES=1 python pathtracer_casual_effects.py cube --headless 64 --egl-device 1 --save cube.png

Controls: the menu at the top left (click a model), or N / B: next / previous model, 1 - 4: a model.
Free flight: W / S forward and back, A / D left and right, Q / E down and up (Shift: faster); left-drag looks
around, right-drag pans, the wheel moves forward and back. V: denoiser on/off; T: trace at 1, 0.75 or 0.5 of the
window's resolution; - / =: exposure; R: reset the camera; P: save a PNG; H: hide the menu.

Licenses: the cube is CC0 (Morgan McGuire); the Cornell box (Guedis Cardenas, Morgan McGuire, Michael Mara; from
Cornell University's data), Crytek Sponza (Frank Meinl, Crytek) and the Mori knob (Yasutoshi Mori) are CC BY 3.0:
credit them where renders are shown. --list prints each model's credit.
"""

import argparse
import math
import os
import shutil
import struct
import sys
import time
import urllib.request
import zipfile
import zlib

ARCHIVE = "https://casual-effects.com/g3d/data10"

#   Each model: its archive path and zip, the OBJ in it, the camera (pytinyopengl3's orbit camera: target,
#   distance, yaw, pitch in degrees, about the model's up axis y; the vertical field of view), the lights, the
#   tone mapping, and materials changed from the .mtl (by material name).
MODELS = {
    "cube": dict(
        path="common/model/cube", zip="cube.zip", obj="cube.obj",
        credit="Cube, (c) 2005 Morgan McGuire, CC0",
        # as the archive's icon: the cube from the side, a little above; its right face in the light (about 0.76 of
        # the texture's brightness), the top half as bright, the left face in the bluish sky's light only; the
        # background a gradient from orange at the top left to grey at the bottom right
        camera=dict(target=(0.12, 0.03, 0.10), distance=2.35, yaw=-122.0, pitch=-16.0, fov=40.0),
        sun=dict(direction=(0.91, 0.41, 0.0), radiance=(0.70, 0.70, 0.70), angle=1.0),
        sky=((0.17, 0.18, 0.20), (0.11, 0.12, 0.135), (0.06, 0.06, 0.065)),
        background=((0.863, 0.413, 0.163), (0.331, 0.194, 0.107), (0.331, 0.194, 0.107), (0.063, 0.063, 0.063)),
        tonemap="clamp", exposure=1.0),
    "cornell": dict(
        path="common/model/CornellBox", zip="CornellBox.zip", obj="CornellBox-Sphere.obj",
        credit="Cornell Box, (c) 2009 Morgan McGuire (Guedis Cardenas, Morgan McGuire, Michael Mara; Cornell "
               "University's data), CC BY 3.0",
        # as the archive's icon (Henrik Wann Jensen's render): from just outside the box, bright
        camera=dict(target=(0.0, 0.8, 0.0), distance=3.0, yaw=180.0, pitch=0.0, fov=39.0),
        lamp_from="light", sky=None, tonemap="clamp", exposure=2.5),
    "sponza": dict(
        path="common/model/crytek_sponza", zip="sponza.zip", obj="sponza.obj",
        credit="Crytek Sponza, (c) 2010 Frank Meinl, Crytek, CC BY 3.0",
        # as the archive's icon: from inside the courtyard, near one end, toward the lion; a high sun on its floor
        camera=dict(target=(-1200.0, 330.0, 150.0), distance=2050.0, yaw=-80.0, pitch=7.0, fov=62.0),
        sun=dict(direction=(0.35, 0.92, 0.18), radiance=(3.2, 3.0, 2.7), angle=0.8),
        sky=((0.75, 1.0, 1.5), (1.2, 1.28, 1.4), (0.5, 0.45, 0.4)),
        tonemap="aces", exposure=2.0),
    "mori_knob": dict(
        path="common/model/mori_knob", zip="mori_knob.zip", obj="testObj.obj",
        credit="Mori Knob, (c) Yasutoshi Mori, CC BY 3.0",
        camera=dict(target=(0.0, 0.0, 0.0), distance=1.75, yaw=15.0, pitch=-35.0, fov=38.0),
        lamp_from="Material", lamp_scale=12.0,
        sky=((0.55, 0.55, 0.55), (0.65, 0.65, 0.65), (0.30, 0.30, 0.30)),
        # the archive's preview shows a copper shell; the .mtl's is all but invisible glass (Ni 1.01)
        materials={"OuterMat": ("metal", (0.80, 0.36, 0.12), 0.15)},
        tonemap="aces", exposure=1.2),
    "fireplace_room": dict(
        path="research/model/fireplace_room", zip="fireplace_room.zip", obj="fireplace_room.obj",
        credit="Fireplace Room, (c) Wig42 (blendswap.com), CC BY 3.0",
        # lit by its window, an emissive plane (the .mtl's), as the archive's icon
        camera=dict(target=(0.0, 1.2, -1.0), distance=5.06, yaw=-71.6, pitch=-1.1, fov=60.0),
        sky=None, tonemap="aces", exposure=1.0),
    "living_room": dict(
        path="research/model/living_room", zip="living_room.zip", obj="living_room.obj",
        credit="Living Room, (c) 2012 Jay-Artist (blendswap.com), CC BY 3.0",
        # lit by its bay windows and a back wall, emissive planes (the .mtl's), as the archive's icon
        camera=dict(target=(0.2, 1.3, 1.0), distance=6.06, yaw=-172.4, pitch=-1.9, fov=60.0),
        sky=None, tonemap="aces", exposure=1.0),
    "bistro": dict(
        # 1.4 GB: the exterior and its textures, each zip unpacked into a folder of its name (the .mtl refers to
        # ..\BuildingTextures\ and so on)
        path="research/model/bistro", zip=["Exterior.zip", "BuildingTextures", "OtherTextures", "PropTextures"],
        obj="Exterior/exterior.obj",
        credit="Amazon Lumberyard Bistro, (c) 2017 Amazon Lumberyard, CC BY 4.0",
        # as NVIDIA's Bistro_Exterior_1 image: the corner of "Le Petit Coin" (centimeters), in the morning sun
        camera=dict(target=(-300.0, 120.0, 120.0), distance=850.0, yaw=84.0, pitch=-24.0, fov=55.0),
        sun=dict(direction=(-0.5, 0.7, -0.5), radiance=(3.0, 2.85, 2.6), angle=0.6),
        sky=((0.9, 1.2, 1.7), (1.3, 1.4, 1.5), (0.45, 0.42, 0.4)),
        tonemap="aces", exposure=1.1),
    # not from the archive: this repository's data/cornell (examples/opengl_pathtracer_cornell.cpp's scene)
    "cornell_vehicles": dict(
        local="cornell", build="cornell_vehicles",
        credit="Cornell box with a car (Ignition Labs, CC BY 3.0), a drone (NateGazzard, CC BY 3.0) and a "
               "spaceship (Quaternius, CC0): data/cornell/README.md",
        camera=dict(target=(2.78, 2.78, 2.78), distance=10.78, yaw=0.0, pitch=0.0, fov=40.0),
        lamp=((3.43, 5.54, 3.32), (-1.30, 0.0, 0.0), (0.0, 0.0, -1.05), (15.0, 15.0, 15.0)),
        sky=None, tonemap="clamp", exposure=1.0),
}
def data_dir():
    """This repository's data folder, or the copy pip installs with pytinydiffsim (pytinydiffsim_data)."""
    repo = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data"))
    if os.path.isdir(os.path.join(repo, "cornell")):
        return repo
    try:
        import pytinydiffsim_data
        return list(pytinydiffsim_data.__path__)[0]
    except ImportError:
        return repo


# -- downloads ------------------------------------------------------------------------------------------------


def cache_dir():
    return os.environ.get("TINY_CASUAL_EFFECTS_DIR") or os.path.join(os.path.expanduser("~"), ".cache",
                                                                     "tinyopengl3", "casual-effects")


def downloaded(name):
    return "local" in MODELS[name] or os.path.exists(os.path.join(cache_dir(), name, ".complete"))


def read_local_entry(zip_path, info):
    """An entry's data from its local header. Some of the archive's zips were edited in place: their central
    directory still describes an older version of a file (its CRC and size) than the one stored (cube.zip's
    default.png), which zipfile rejects ("Bad CRC-32") while unzip, which checks the local header, extracts."""
    with open(zip_path, "rb") as f:
        f.seek(info.header_offset)
        sig, _ver, flag, method, _t, _d, crc, csize, _usize, nlen, xlen = struct.unpack("<IHHHHHIIIHH", f.read(30))
        if sig != 0x04034B50:
            raise zipfile.BadZipFile(f"{info.filename}: no local header")
        f.seek(info.header_offset + 30 + nlen + xlen)
        if method == 0:
            data = f.read(csize)
        elif method == 8:
            d = zlib.decompressobj(-15)
            data = b""
            while not d.eof:
                chunk = f.read(1 << 16)
                if not chunk:
                    raise zipfile.BadZipFile(f"{info.filename}: truncated")
                data += d.decompress(chunk)
        else:
            raise zipfile.BadZipFile(f"{info.filename}: compression method {method}")
    if not flag & 8 and zlib.crc32(data) != crc:
        raise zipfile.BadZipFile(f"{info.filename}: bad CRC in its local header too")
    return data


def extract(zip_path, dest):
    root = os.path.realpath(dest)
    with zipfile.ZipFile(zip_path) as z:
        for info in z.infolist():
            target = os.path.realpath(os.path.join(dest, info.filename))
            if not target.startswith(root + os.sep):
                raise zipfile.BadZipFile(f"{info.filename}: outside the destination")
            if info.is_dir():
                os.makedirs(target, exist_ok=True)
                continue
            try:
                data = z.read(info)
            except zipfile.BadZipFile:
                data = read_local_entry(zip_path, info)
            os.makedirs(os.path.dirname(target), exist_ok=True)
            with open(target, "wb") as f:
                f.write(data)


def fetch(name):
    """The model's directory, downloaded and unpacked unless it already is."""
    model = MODELS[name]
    if "local" in model:
        return os.path.join(data_dir(), model["local"])
    dest = os.path.join(cache_dir(), name)
    if downloaded(name):
        return dest
    os.makedirs(cache_dir(), exist_ok=True)
    print(f"downloading {name} ({model['credit']})")
    if os.path.exists(dest):
        shutil.rmtree(dest)
    zips = model["zip"] if isinstance(model["zip"], list) else [model["zip"]]
    for z in zips:
        # one zip: unpacked into the model's folder; several: each into a folder named after it
        download_zip(f"{ARCHIVE}/{model['path']}/{z}", os.path.join(cache_dir(), name + "-" + os.path.basename(z)),
                     dest if len(zips) == 1 else os.path.join(dest, z[:-4] if z.endswith(".zip") else z))
    open(os.path.join(dest, ".complete"), "w").close()
    return dest


def download_zip(url, zip_path, dest):
    print(f"  {url}")
    #   The server refuses requests without an Accept header.
    request = urllib.request.Request(url, headers={"User-Agent": "tinyopengl3-example", "Accept": "*/*"})
    with urllib.request.urlopen(request) as response, open(zip_path + ".part", "wb") as out:
        total = int(response.headers.get("Content-Length") or 0)
        got, last = 0, 0.0
        while True:
            chunk = response.read(1 << 20)
            if not chunk:
                break
            out.write(chunk)
            got += len(chunk)
            if total >= 1 << 20 and time.time() - last > 0.5:
                print(f"\r  {got >> 20} / {total >> 20} MB", end="", flush=True)
                last = time.time()
    if total >= 1 << 20:
        print()
    os.replace(zip_path + ".part", zip_path)
    os.makedirs(dest, exist_ok=True)
    extract(zip_path, dest)
    os.remove(zip_path)


# -- the scene ------------------------------------------------------------------------------------------------


def perspective(fov_y_deg, aspect, near, far):
    f = 1.0 / math.tan(math.radians(fov_y_deg) * 0.5)
    m = [0.0] * 16
    m[0], m[5], m[10], m[11], m[14] = f / aspect, f, (far + near) / (near - far), -1.0, 2.0 * far * near / (near - far)
    return m


def srgb(c):
    return [12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055 for x in c]


class Viewer:
    """The window's scene: one model at a time. Each model is loaded once, its instances too; the others' are
    hidden (alpha 0, which neither the path tracer nor the rasterizer draws), so switching back is immediate.
    (renderer.remove_all_instances() would remove the shapes as well.)"""

    def __init__(self, p, app, variant=None):
        self.p, self.app, self.r, self.variant = p, app, app.renderer, variant
        self.loaded = {}    # model -> (its shapes, [(instance, color)])
        self.name = None
        self.camera = None

    def build_cornell_vehicles(self, directory):
        """The Cornell box (meters, y up), a glass sphere and three vehicles, as opengl_pathtracer_cornell.cpp
        places them: [(shape, instance, color)]."""
        p, r = self.p, self.r
        V, Q = p.TinyVector3f, p.TinyQuaternionf
        out = []
        for s in p.load_obj(self.app, os.path.join(directory, "cornell_box.obj")):
            out.append((s, r.register_graphics_instance(s.shape, V(0, 0, 0), Q(0, 0, 0, 1), V(*s.color),
                                                        V(1, 1, 1), 1.0, True), s.color))
        sphere = self.app.register_graphics_unit_sphere_shape(p.EnumSphereLevelOfDetail.SPHERE_LOD_HIGH, -1)
        r.set_shape_material(sphere, p.MATERIAL_GLASS, 1.5)
        out.append((None, r.register_graphics_instance(sphere, V(1.9, 0.9, 1.9), Q(0, 0, 0, 1), V(1, 1, 1),
                                                       V(1.8, 1.8, 1.8), 1.0, True), [1.0, 1.0, 1.0]))
        car = 220.0 / 489.44
        for obj, scale, yaw_deg, centre, at in [
                ("Lamborghini_Aventador.obj", car, 215.0, (-19.54, 58.82, -27.05), (430.0, 117.55 * car / 2, 128.0)),
                ("Drone.obj", 177.6, 205.0, (0.0, -0.06, -0.13), (153.0, 278.0, 305.0)),
                ("spaceship.obj", 170.0 / 73.37, 20.0, (0.0, 6.701, -6.153), (440.0, 466.0, 300.0))]:
            # the model's centre (model units) at `at` (Cornell units: 555 to the box), turned about y
            yaw, k = math.radians(yaw_deg), scale * 0.01
            cx, cy, cz = (c * k for c in centre)
            pos = (at[0] * 0.01 - cx * math.cos(yaw) - cz * math.sin(yaw), at[1] * 0.01 - cy,
                   at[2] * 0.01 + cx * math.sin(yaw) - cz * math.cos(yaw))
            q = Q(0, math.sin(yaw / 2), 0, math.cos(yaw / 2))
            for s in p.load_obj(self.app, os.path.join(directory, obj)):
                out.append((s, r.register_graphics_instance(s.shape, V(*pos), q, V(*s.color), V(k, k, k), 1.0,
                                                            True), s.color))
        return out

    def obj_file(self, name):
        obj = (self.variant + ".obj") if (self.variant and name == "cornell") else MODELS[name]["obj"]
        return os.path.join(fetch(name), obj)

    def show(self, name):
        p, r = self.p, self.r
        model = MODELS[name]
        V, Q = p.TinyVector3f, p.TinyQuaternionf
        if name not in self.loaded and "build" in model:
            t0 = time.time()
            built = getattr(self, "build_" + model["build"])(fetch(name))
            self.loaded[name] = ([s for s, _, _ in built if s is not None], [(i, c) for _, i, c in built])
            print(f"{name}: {len(built)} instances in {time.time() - t0:.1f} s")
        if name not in self.loaded:
            t0 = time.time()
            shapes = p.load_obj(self.app, self.obj_file(name))
            print(f"{name}: {len(shapes)} shapes in {time.time() - t0:.1f} s")
            kinds = {"lambertian": p.MATERIAL_LAMBERTIAN, "metal": p.MATERIAL_METAL, "glass": p.MATERIAL_GLASS}
            instances = []
            for s in shapes:
                color = s.color
                override = model.get("materials", {}).get(s.material_name)
                if override:
                    kind, albedo, param = override
                    r.set_shape_material(s.shape, kinds[kind], param)
                    color = srgb(albedo)
                instances.append((r.register_graphics_instance(s.shape, V(0, 0, 0), Q(0, 0, 0, 1), V(*color),
                                                               V(1, 1, 1), 1.0, True), color))
            self.loaded[name] = (shapes, instances)
        for other, (_, instances) in self.loaded.items():
            for instance, color in instances:
                r.write_single_instance_color_to_cpu(V(*color), 1.0 if other == name else 0.0, instance)
        r.write_transforms()
        shapes = self.loaded[name][0]

        tracer = r.path_tracer
        tracer.tonemap = p.TONEMAP_ACES if model.get("tonemap") == "aces" else p.TONEMAP_CLAMP
        tracer.exposure = model.get("exposure", 1.0)
        if "sun_and_sky" in model:
            tracer.set_default_lights(**model["sun_and_sky"])
        else:
            tracer.set_sky(*(model.get("sky") or ((0, 0, 0),) * 3))
            sun = model.get("sun")
            if sun:
                tracer.set_sun(sun["direction"], sun["radiance"], sun.get("angle", 1.5))
            else:
                tracer.disable_sun()
        if "lamp_from" in model:
            # that material's emissive quad, sampled as the lamp: its box's two longest sides, emitting down
            lamps = [s for s in shapes if s.material_name == model["lamp_from"]]
            lo = [min(s.bounds_min[a] for s in lamps) for a in range(3)]
            hi = [max(s.bounds_max[a] for s in lamps) for a in range(3)]
            emit = [e * model.get("lamp_scale", 1.0) for e in lamps[0].emission]
            for s in lamps:
                r.set_shape_material(s.shape, p.MATERIAL_EMISSIVE, 0.0, emit)
            tracer.set_lamp((lo[0], lo[1], lo[2]), (hi[0] - lo[0], 0, 0), (0, 0, hi[2] - lo[2]), emit)
        elif "lamp" in model:
            tracer.set_lamp(*model["lamp"])
        elif "sun_and_sky" not in model:
            tracer.disable_lamp()
        if "background" in model:
            tracer.set_background(*model["background"])
        else:
            tracer.disable_background()
        tracer.reset()
        self.name, self.camera = name, model["camera"]
        self.reset_camera()

    def reset_camera(self):
        camera, cam = self.camera, self.p.TinyCamera()
        cam.set_camera_up_axis(1)
        cam.set_camera_target_position(*camera["target"])
        cam.set_camera_distance(camera["distance"])
        cam.set_camera_yaw(camera["yaw"])
        cam.set_camera_pitch(camera["pitch"])
        self.r.set_camera(cam)


# -- the window -----------------------------------------------------------------------------------------------


class FlyCamera:
    """Free flight, as Metamorphysics' viewer_controls.FlyCamera: W / S / A / D move the eye along the view and
    across it, Q / E along the up axis (y), with inertia (a key accelerates, the eye coasts to rest after it), at
    speeds that follow the model's size; left-drag turns the view about the eye, right-drag pans, the wheel moves
    along the view. It drives pytinyopengl3's TinyCamera, which looks along (cos p sin y, sin p, cos p cos y) for a
    yaw y and a pitch p."""

    ACCELERATION = 0.8     # per second squared, times the model's scale
    TOP_SPEED = 0.8        # per second, times that scale (Shift: 2.5 times)
    COAST = 0.15           # s, the time constant with which the eye comes to rest
    LOOK = 0.25            # degrees per pixel dragged

    def __init__(self, p, app):
        self.p, self.app = p, app
        self.keys, self.velocity = set(), [0.0, 0.0, 0.0]
        self.drag, self.last_mouse, self.last_time = None, (0, 0), time.perf_counter()

    def reset(self, camera):
        self.yaw, self.pitch, self.scale = camera["yaw"], camera["pitch"], camera["distance"]
        f = self.forward()
        self.eye = [t - c * self.scale for t, c in zip(camera["target"], f)]
        self.velocity = [0.0, 0.0, 0.0]
        self.apply()

    def forward(self):
        y, p = math.radians(self.yaw), math.radians(self.pitch)
        return [math.cos(p) * math.sin(y), math.sin(p), math.cos(p) * math.cos(y)]

    def axes(self):
        f = self.forward()
        right = [-f[2], 0.0, f[0]]          # forward x up (y), flattened
        n = math.hypot(right[0], right[2]) or 1.0
        right = [right[0] / n, 0.0, right[2] / n]
        up = [right[1] * f[2] - right[2] * f[1], right[2] * f[0] - right[0] * f[2], right[0] * f[1] - right[1] * f[0]]
        return f, right, up

    def apply(self):
        cam = self.p.TinyCamera()
        cam.set_camera_up_axis(1)
        f = self.forward()
        cam.set_camera_target_position(*[e + c * self.scale for e, c in zip(self.eye, f)])
        cam.set_camera_distance(self.scale)
        cam.set_camera_yaw(self.yaw)
        cam.set_camera_pitch(self.pitch)
        self.app.renderer.set_camera(cam)

    def move(self, offset):
        self.eye = [e + o for e, o in zip(self.eye, offset)]

    def key(self, ch, down):
        (self.keys.add if down else self.keys.discard)(ch)

    def update(self):
        now = time.perf_counter()
        dt, self.last_time = min(now - self.last_time, 0.1), now
        push = [("d" in self.keys) - ("a" in self.keys), ("w" in self.keys) - ("s" in self.keys),
                ("e" in self.keys) - ("q" in self.keys)]
        v = self.velocity
        for a in range(3):
            if push[a]:
                braking = 2.0 if push[a] * v[a] < 0 else 1.0
                v[a] += push[a] * braking * self.ACCELERATION * self.scale * dt
            else:
                v[a] *= math.exp(-dt / self.COAST)
        fast = self.app.window.is_modifier_key_pressed(self.p.TINY_KEY_SHIFT)
        top = self.TOP_SPEED * self.scale * (2.5 if fast else 1.0)
        speed = math.sqrt(sum(x * x for x in v))
        if speed > top:
            v[:] = [x * top / speed for x in v]
        if speed < 1e-4 * self.scale and not any(push):
            v[:] = [0.0, 0.0, 0.0]
            return
        f, right, _ = self.axes()
        self.move([(right[a] * v[0] + f[a] * v[1] + (1.0 if a == 1 else 0.0) * v[2]) * dt for a in range(3)])
        self.apply()

    def button(self, button, down, x, y):
        self.drag = button if down else None
        self.last_mouse = (x, y)

    def mouse_move(self, x, y):
        dx, dy = x - self.last_mouse[0], y - self.last_mouse[1]
        self.last_mouse = (x, y)
        if self.drag == 0:      # look around, about the eye
            self.yaw -= dx * self.LOOK
            self.pitch = max(-89.0, min(89.0, self.pitch - dy * self.LOOK))
            self.apply()
        elif self.drag in (1, 2):   # pan
            _, right, up = self.axes()
            k = 0.002 * self.scale
            self.move([(-right[a] * dx + up[a] * dy) * k for a in range(3)])
            self.apply()

    def wheel(self, dx, dy):
        f = self.forward()
        self.move([c * dy * 0.05 * self.scale for c in f])
        self.apply()



class Menu:
    """A menu drawn with pytinyopengl3's text over the frame: the models (click one), the settings, the keys."""

    X, Y, LINE, WIDTH = 12, 10, 24, 300

    def __init__(self, app, viewer, tracer, names):
        self.app, self.viewer, self.tracer, self.names = app, viewer, tracer, names
        self.visible, self.fps = True, 0.0

    def lines(self):
        v, t = self.viewer, self.tracer
        out = [("Scenes (click, or N / B):", None)]
        for k, name in enumerate(self.names):
            note = "" if name in v.loaded or downloaded(name) else "   (downloads)"
            out.append((f"{'>' if name == v.name else ' '} {k + 1}  {name}{note}", name))
        out += [("", None),
                (f"V  denoiser: {'on' if t.denoise else 'off'}", None),
                (f"T  scale: {t.scale:g}  ({t.width}x{t.height})", None),
                (f"- =  exposure: {t.exposure:.2f}", None),
                ("WASD QE  fly    drag  look    R  camera", None),
                ("P  save PNG    H  hide menu", None),
                (f"{self.fps:.1f} FPS", None)]
        return out

    def draw(self):
        if not self.visible:
            return
        for k, (text, name) in enumerate(self.lines()):
            y = self.Y + (k + 1) * self.LINE    # text sits on its baseline
            color = [1.0, 0.85, 0.3, 1.0] if name and name == self.viewer.name else [1.0, 1.0, 1.0, 1.0]
            self.app.draw_text(text, self.X + 1, y + 1, 0.3, [0.0, 0.0, 0.0, 0.85])   # a shadow, on any background
            self.app.draw_text(text, self.X, y, 0.3, color)

    def model_at(self, x, y):
        if not self.visible or x > self.X + self.WIDTH:
            return None
        k = int((y - self.Y) // self.LINE)
        lines = self.lines()
        return lines[k][1] if 0 <= k < len(lines) else None

    def message(self, text):
        h = self.app.window.get_height()
        self.app.draw_text(text, self.X + 1, h // 2 + 1, 0.4, [0.0, 0.0, 0.0, 0.85])
        self.app.draw_text(text, self.X, h // 2, 0.4, [1.0, 1.0, 1.0, 1.0])


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("model", nargs="?", choices=list(MODELS), default="cube", help="the first model shown")
    parser.add_argument("--variant", help="cornell: another of the zip's OBJ files, such as CornellBox-Original")
    parser.add_argument("--width", type=int, default=1024)
    parser.add_argument("--height", type=int, default=768)
    parser.add_argument("--headless", type=int, default=0, metavar="FRAMES",
                        help="no window (EGL): render FRAMES frames, print the time per frame, then exit")
    parser.add_argument("--egl-device", type=int, default=0, help="with --headless, the EGL device (GPU)")
    parser.add_argument("--cuda-device", type=int, default=0, help="the CUDA device: the window's GPU")
    parser.add_argument("--save", default="", help="with --headless, save the last frame to this PNG")
    parser.add_argument("--raster", action="store_true", help="rasterize instead (to compare)")
    parser.add_argument("--vertex-mb", type=int, default=512,
                        help="the renderer's vertex buffer, in MB, for all the scenes loaded (bistro takes about 110); "
                             "above 512 MB the driver may keep it where CUDA maps it slowly, every frame")
    vsync = parser.add_mutually_exclusive_group()
    vsync.add_argument("--vsync", dest="vsync", action="store_true", default=None, help="synchronize to the display")
    vsync.add_argument("--no-vsync", dest="vsync", action="store_false", help="draw as fast as possible")
    parser.add_argument("--list", action="store_true", help="list the models and their credits")
    args = parser.parse_args()
    if args.list:
        for name, model in MODELS.items():
            where = "data/" + model["local"] if "local" in model else f"{ARCHIVE}/{model['path']}/{model['zip']}"
            print(f"{name:16} {where}\n                 {model['credit']}")
        return

    import pytinyopengl3 as p
    title = "casual-effects.com models | path tracer"
    if args.headless:
        app = p.TinyOpenGL3App(title, args.width, args.height, True, 2, args.egl_device,
                               maxShapeCapacityInBytes=args.vertex_mb << 20)
    else:
        app = p.TinyOpenGL3App(title, args.width, args.height, maxShapeCapacityInBytes=args.vertex_mb << 20)
        if args.vsync is not None:
            app.set_vsync(args.vsync)
    if not args.raster:
        app.renderer.enable_path_tracer(True, args.cuda_device)
    viewer = Viewer(p, app, args.variant)
    viewer.show(args.model)
    tracer = app.renderer.path_tracer

    def frame():
        app.renderer.update_camera(1)
        aspect = app.window.get_width() / max(1, app.window.get_height())
        near = viewer.camera["distance"] * 0.01
        app.renderer.projection_matrix = perspective(viewer.camera["fov"], aspect, near, near * 1e4)
        app.renderer.render_scene()
        if not args.raster and not app.renderer.path_tracing:
            raise SystemExit(f"path tracing failed: {tracer.last_error}")

    def save(path):
        from PIL import Image
        if args.raster:
            import numpy as np
            from OpenGL import GL
            w, h = app.window.get_width(), app.window.get_height()
            px = np.frombuffer(GL.glReadPixels(0, 0, w, h, GL.GL_RGB, GL.GL_UNSIGNED_BYTE), np.uint8)
            Image.fromarray(px.reshape(h, w, 3)[::-1]).save(path)
        else:
            Image.fromarray(tracer.read_pixels()[..., :3]).save(path)
        print(f"saved {path}")

    if args.headless:
        from OpenGL import GL
        t0, n0 = None, 0
        for i in range(args.headless):
            if i == min(16, args.headless - 1):
                GL.glFinish()
                t0, n0 = time.perf_counter(), i
            frame()
            if i == args.headless - 1 and args.save:
                save(args.save)
            app.swap_buffer()
        GL.glFinish()
        if t0 is not None and args.headless > n0 and not args.raster:
            print(f"{(time.perf_counter() - t0) / (args.headless - n0) * 1000:.2f} ms/frame at "
                  f"{tracer.width}x{tracer.height}")
        return

    names = list(MODELS)
    menu = Menu(app, viewer, tracer, names)
    fly = FlyCamera(p, app)
    fly.reset(viewer.camera)
    state = dict(save=False, switch=None)
    window = app.window
    previous = dict(key=window.get_keyboard_callback(), button=window.get_mouse_button_callback(),
                    move=window.get_mouse_move_callback(), wheel=window.get_wheel_callback())

    def on_key(key, down):
        if 0 < key < 128:
            fly.key(chr(key).lower(), down)
        if key == 27 and down:
            previous["key"](key, down)    # Esc: pytinyopengl3 closes the window
        if down and 0 <= key < 256:
            ch = chr(key).lower()
            i = names.index(viewer.name)
            if ch == "n":
                state["switch"] = names[(i + 1) % len(names)]
            elif ch == "b":
                state["switch"] = names[(i - 1) % len(names)]
            elif ch.isdigit() and 1 <= int(ch) <= min(9, len(names)):
                state["switch"] = names[int(ch) - 1]
            elif ch == "v":
                tracer.denoise = not tracer.denoise
            elif ch == "t":
                tracer.scale = {1.0: 0.75, 0.75: 0.5}.get(tracer.scale, 1.0)
            elif ch == "-":
                tracer.exposure = tracer.exposure / 1.25
            elif ch == "=":
                tracer.exposure = tracer.exposure * 1.25
            elif ch == "r":
                fly.reset(viewer.camera)
            elif ch == "p":
                state["save"] = True
            elif ch == "h":
                menu.visible = not menu.visible

    def on_button(button, down, x, y):
        name = menu.model_at(x, y) if (button == 0 and down) else None
        if name:
            state["switch"] = name      # a click on the menu is not the camera's
            return
        fly.button(button, down, x, y)

    window.set_keyboard_callback(on_key)
    window.set_mouse_button_callback(on_button)
    window.set_mouse_move_callback(fly.mouse_move)
    window.set_wheel_callback(fly.wheel)
    print(__doc__.split("Controls: ")[1].split("\n\n")[0])
    fps_t, fps_frames = time.perf_counter(), 0
    try:
        while not app.window.requested_exit():
            name, state["switch"] = state["switch"], None
            if name and name != viewer.name:
                menu.message(f"loading {name}{'' if downloaded(name) else ' (downloading it first)'} ...")
                app.swap_buffer()
                viewer.show(name)
                fly.reset(viewer.camera)
            fly.update()
            frame()
            if state["save"]:
                state["save"] = False
                save(os.path.abspath(f"{viewer.name}_{int(time.time())}.png"))
            menu.draw()
            app.swap_buffer()
            fps_frames += 1
            now = time.perf_counter()
            if now - fps_t >= 0.5:
                menu.fps = fps_frames / (now - fps_t)
                fps_t, fps_frames = now, 0
    finally:
        window.set_keyboard_callback(previous["key"])
        window.set_mouse_button_callback(previous["button"])
        window.set_mouse_move_callback(previous["move"])
        window.set_wheel_callback(previous["wheel"])


if __name__ == "__main__":
    sys.exit(main())
