"""Explore Cornell Box 2026, procedural scenes and Morgan McGuire's Computer Graphics Archive.

TinyPathTracer renders the archive models with pytinypathtracer headless or pytinyopengl3 in a window.
Downloads are cached in $TINY_CASUAL_EFFECTS_DIR or ~/.cache/tinyopengl3/casual-effects.
The built-in atrium and hotel generate their geometry, material textures and lights locally; their textures are
kept in $TINY_SCENE_CACHE or ~/.cache/tinyopengl3/scenes (made again when atrium_textures changes).

    python pathtracer_demo.py                   # Cornell Box 2026, then the others from its panel (H)
    python pathtracer_demo.py atrium            # the built-in marble atrium, framed at 16:9
    python pathtracer_demo.py hotel             # polished marble and a crystal sphere in the hotel lobby
    python pathtracer_demo.py sponza            # start with Crytek Sponza (78 MB download)
    python pathtracer_demo.py chess             # warp-optix's example_pathtracing scene (also in the panel)
    python pathtracer_demo.py holiday           # offline holiday still life (key 0)
    python pathtracer_demo.py cornell --variant CornellBox-Original
    python pathtracer_demo.py cornell2026      # Jakub Boksansky's slatted pendant scene (also key 8)
    python pathtracer_demo.py cornell2026 --camera wide --scale 1 --headless 192 --save wide.png --compare
    python pathtracer_demo.py chess --headless 64 --cuda-device 1 --save chess.png

Controls: H shows the panel (ImGui): the settings (the averaging, denoiser, anti-aliasing, lights, the buffers
to view, ...), the scenes (click one) and these keys. N / B: next / previous model, 1 - 9 / 0: a model.
Free flight: W / S forward and back, A / D left and right, Q / E down and up (Shift: faster); left-drag looks
around, right-drag pans (the wheel does nothing). V: denoiser on/off; T: trace at 0.5 (the default), 0.75 or 1
of the window's resolution; G: one GPU or two; - / =: exposure; R: reset the camera; C: print the camera (as a
model's camera entry, to paste into MODELS); P: save a PNG.
Y toggles temporal anti-aliasing. F cycles the four Cornell 2026 reference cameras.

With the camera and the scene still, the frames are averaged after half a second: the image settles and stops
changing (TAA alone keeps some noise moving: small lights shimmer). Moving anything starts it over.

With two GPUs (--second-gpu, on by default in a window when there is a second one), the second traces part of
each frame: they split the rows by their shading times and give the same image as one.

Licenses: the chess set is warp-optix's (Apache-2.0, pathtracer_chess.py); the Cornell box (Guedis Cardenas,
Morgan McGuire, Michael Mara; from Cornell University's data), Crytek Sponza (Frank Meinl, Crytek) and the Mori
knob (Yasutoshi Mori) are CC BY 3.0: credit them where renders are shown. --list prints each model's credit.
"""

import argparse
import math
import os
import shutil
import struct
import sys
import textwrap
import time
import urllib.request
import zipfile
import zlib

ARCHIVE = "https://casual-effects.com/g3d/data10"


#   A sphere light (warp-optix's, which camera rays do not see; nor do they see TinyPathTracer's lamp and sun) as
#   TinyPathTracer's sun, lighting `toward` as the sphere does: from the sphere's direction, as wide as it looks from
#   there (a white surface facing it reflects radiance * (radius / distance)^2).
def sphere_as_sun(center, radius, radiance, toward):
    d = [c - t for c, t in zip(center, toward)]
    distance = math.sqrt(sum(x * x for x in d))
    # (its disc, in reflections, as bright as the sphere)
    return dict(direction=d, radiance=[r * (radius / distance) ** 2 for r in radiance],
                angle=math.degrees(math.asin(radius / distance)), disk_scale=(distance / radius) ** 2)


#   Each model: its archive path and zip, the OBJ in it, the camera (pytinyopengl3's orbit camera: target,
#   distance, yaw, pitch in degrees, about the model's up axis y; the vertical field of view), the lights, the
#   tone mapping, and materials changed from the .mtl (by material name).
MODELS = {
    "holiday": dict(
        build="holiday", credit="Holiday still life; Stanford bunny from NVIDIA Warp (Apache-2.0)",
        sky=None, tonemap="aces", exposure=1.0, lamp_seen=True,
        settings=dict(specular_bounces=14, denoise_passes=3, firefly_clamp=20)),
    "cornell": dict(
        path="common/model/CornellBox", zip="CornellBox.zip", obj="CornellBox-Sphere.obj",
        credit="Cornell Box, (c) 2009 Morgan McGuire (Guedis Cardenas, Morgan McGuire, Michael Mara; Cornell "
               "University's data), CC BY 3.0",
        # as the archive's icon (Henrik Wann Jensen's render): from just outside the box, bright
        camera=dict(target=(0.0, 0.8, 0.0), distance=3.0, yaw=180.0, pitch=0.0, fov=39.0),
        lamp_from="light", sky=None, tonemap="clamp", exposure=2.5),
    "hotel": dict(
        build="hotel", credit="Hotel lobby variation of the procedural atrium",
        camera=dict(target=(6.983, 3.077, -12.095), distance=14, yaw=150, pitch=4.5, fov=58.7155),
        sky=None, tonemap="aces", exposure=.93),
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
    "cornell2026": dict(
        build="cornell2026", credit="Cornell Box 2026, Jakub Boksansky (Cornell University original), CC0",
        url="https://boksajak.github.io/files/cornell_box_2026",
        files=("Cornell_Box_2026_Slatted_Pendant.gltf", "Cornell_Striped_Studio_4K.exr"),
        # One display transform for all four published views.
        tonemap="clamp", exposure=0.48, contrast=1.18, saturation=0.85,
        settings=dict(specular_bounces=14, denoise_passes=2, firefly_clamp=20, taa_blend=0.14)),
    "atrium": dict(
        build="atrium", credit="Procedural marble atrium, reconstructed from the reference image",
        camera=dict(target=(6.89365, 4.03107, -11.94016), distance=14, yaw=150, pitch=10, fov=58.7155),
        sky=None, tonemap="clamp", exposure=1.0),
    "chess": dict(
        build="chess", credit="Procedural chess set, (c) 2026 NVIDIA, Apache-2.0 (warp-optix's example_pathtracing)",
        # as example_pathtracing.py --scene chess, but seen from (8.53, 7.75, 8.57), steeper and closer than its view
        # from (10, 6.7, 12.5) toward (0, 0.65, 0); its warm sphere light (radius 1.8, radiance 35 (1, 0.87, 0.7)) as
        # the lamp, a sphere, its cool one (radius 1.2, 15 (0.7, 0.85, 1)) as the sun, from the board's top, both seen
        # in reflections (lamp_seen; the sun's disc as bright as the sphere); its procedural sky as a gradient, fitted
        # to its radiance (by solid angle: a horizontal surface's light from it is within 1 %); its display: exposure
        # 0.68, c / (1 + max(c)), contrast 1.08, saturation 1.1.
        camera=dict(target=(-0.5346, -2.4204, -1.7962), distance=17.113, yaw=-138.84, pitch=-36.45, fov=40.0),
        lamp_sphere=((-3.0, 7.0, 2.0), 1.8, (35.0, 30.45, 24.5)), lamp_seen=True,
        sun=sphere_as_sun((4.0, 5.0, -3.0), 1.2, (10.5, 12.75, 15.0), (0.0, 0.2, 0.0)),
        sky=((0.288, 0.407, 0.688), (0.897, 0.996, 1.035), (0.776, 0.796, 0.825)),
        tonemap="reinhard", exposure=0.68, contrast=1.08, saturation=1.1),
}


# Menu order is independent of shortcuts: retain keys 1-9 and assign 0 to the holiday scene.
# Chess remains available through the panel and N/B.
MODEL_KEYS = dict(zip("0123456789", ("holiday", "cornell", "hotel", "sponza", "mori_knob",
                                      "fireplace_room", "living_room", "bistro", "cornell2026", "atrium")))
MODEL_SHORTCUTS = {name: key for key, name in MODEL_KEYS.items()}


# -- downloads ------------------------------------------------------------------------------------------------


def cache_dir():
    return os.environ.get("TINY_CASUAL_EFFECTS_DIR") or os.path.join(os.path.expanduser("~"), ".cache",
                                                                     "tinyopengl3", "casual-effects")


def scene_cache_dir():
    return os.environ.get("TINY_SCENE_CACHE") or os.path.join(os.path.expanduser("~"), ".cache", "tinyopengl3",
                                                              "scenes")


def downloaded(name):
    model = MODELS[name]
    if "files" in model:
        return all(os.path.isfile(os.path.join(cache_dir(), name, f)) for f in model["files"])
    return "build" in model or os.path.exists(os.path.join(cache_dir(), name, ".complete"))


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


def extract(zip_path, dest, on_progress=None, label=""):
    root = os.path.realpath(dest)
    with zipfile.ZipFile(zip_path) as z:
        infos = z.infolist()
        total = max(1, len(infos))
        last = 0.0
        for idx, info in enumerate(infos, 1):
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
            if on_progress and (idx == total or time.monotonic() - last > 0.1):
                last = time.monotonic()
                frac = idx / total
                on_progress(label or f"Extracting {os.path.basename(zip_path)}",
                            f"{idx} / {total} files ({frac * 100:.0f}%)", frac)


def fetch(name, on_progress=None):
    """The model's directory, downloaded and unpacked unless it already is."""
    model = MODELS[name]
    dest = os.path.join(cache_dir(), name)
    if downloaded(name):
        return dest
    os.makedirs(cache_dir(), exist_ok=True)
    print(f"downloading {name} ({model['credit']})")
    if "files" in model:
        os.makedirs(dest, exist_ok=True)
        files = model["files"]
        for k, filename in enumerate(files, 1):
            path = os.path.join(dest, filename)
            if not os.path.isfile(path):
                label = f"Downloading {name} ({k}/{len(files)}): {filename}"
                download_file(f"{model['url']}/{filename}", path, on_progress=on_progress, label=label)
        return dest
    if os.path.exists(dest):
        shutil.rmtree(dest)
    zips = model["zip"] if isinstance(model["zip"], list) else [model["zip"]]
    for k, z in enumerate(zips, 1):
        # one zip: unpacked into the model's folder; several: each into a folder named after it
        part = f" ({k}/{len(zips)})" if len(zips) > 1 else ""
        download_zip(f"{ARCHIVE}/{model['path']}/{z}", os.path.join(cache_dir(), name + "-" + os.path.basename(z)),
                     dest if len(zips) == 1 else os.path.join(dest, z[:-4] if z.endswith(".zip") else z),
                     on_progress=on_progress,
                     dl_label=f"Downloading {name}{part}: {os.path.basename(z)}",
                     ex_label=f"Extracting {name}{part}: {os.path.basename(z)}")
    open(os.path.join(dest, ".complete"), "w").close()
    return dest


def download_file(url, path, on_progress=None, label=""):
    print(f"  {url}")
    if on_progress:
        on_progress(label or f"Downloading {os.path.basename(path)}", "Connecting...", None)
    #   The server refuses requests without an Accept header.
    request = urllib.request.Request(url, headers={"User-Agent": "tinyopengl3-example", "Accept": "*/*"})
    with urllib.request.urlopen(request) as response, open(path + ".part", "wb") as out:
        total = int(response.headers.get("Content-Length") or 0)
        got, last_print, last_ui = 0, 0.0, 0.0
        while True:
            chunk = response.read(1 << 18)
            if not chunk:
                break
            out.write(chunk)
            got += len(chunk)
            now = time.monotonic()
            if total >= 1 << 20 and now - last_print > 0.5:
                print(f"\r  {got >> 20} / {total >> 20} MB", end="", flush=True)
                last_print = now
            if on_progress and now - last_ui > 0.08:
                last_ui = now
                if total > 0:
                    frac = min(1.0, got / total)
                    detail = f"{got / (1 << 20):.1f} / {total / (1 << 20):.1f} MB ({frac * 100:.0f}%)"
                else:
                    frac = None
                    detail = f"{got / (1 << 20):.1f} MB"
                on_progress(label or f"Downloading {os.path.basename(path)}", detail, frac)
    if total >= 1 << 20:
        print()
    if total and got != total:
        raise IOError(f"{url}: expected {total} bytes, received {got}")
    os.replace(path + ".part", path)


def download_zip(url, zip_path, dest, on_progress=None, dl_label="", ex_label=""):
    download_file(url, zip_path, on_progress=on_progress, label=dl_label)
    os.makedirs(dest, exist_ok=True)
    extract(zip_path, dest, on_progress=on_progress, label=ex_label)
    os.remove(zip_path)


# -- the scene ------------------------------------------------------------------------------------------------


def perspective(fov_y_deg, aspect, near, far):
    f = 1.0 / math.tan(math.radians(fov_y_deg) * 0.5)
    m = [0.0] * 16
    m[0], m[5], m[10], m[11], m[14] = f / aspect, f, (far + near) / (near - far), -1.0, 2.0 * far * near / (near - far)
    return m


def srgb(c):
    return [12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055 for x in c]


def atrium_textures(hotel):
    """Seamless albedo maps in sRGB. The meshes supply UVs in architectural units."""
    import numpy as np

    rng = np.random.default_rng(76)
    v, u = np.indices((512, 512), dtype=float) / 512

    def noise(nx, ny, x=u, y=v):
        grid = rng.uniform(-1, 1, (ny, nx))
        x, y = x * nx, y * ny
        ix, iy = np.floor(x).astype(int), np.floor(y).astype(int)
        fx, fy = x - ix, y - iy
        fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
        a = grid[iy % ny, ix % nx] * (1 - fx) + grid[iy % ny, (ix + 1) % nx] * fx
        b = grid[(iy + 1) % ny, ix % nx] * (1 - fx) + grid[(iy + 1) % ny, (ix + 1) % nx] * fx
        return a * (1 - fy) + b * fy

    def tint(rgb, value):
        return np.clip(np.array(rgb) * value[..., None], 0, 255).astype(np.uint8)

    fine = rng.normal(0, 0.022, u.shape)
    plaster = 0.98 + 0.018 * noise(6, 6) + 0.025 * noise(35, 32) + 0.024 * noise(95, 4) + fine
    # Fold several scales of noise into meandering mineral veins. Each floor
    # tile takes a different cut through the stone.
    tile = np.floor(4 * u) + 4 * np.floor(4 * v)
    x = u + tile * 0.273 + 0.13 * noise(4, 5) + 0.033 * noise(17, 15) + 0.008 * noise(68, 64)
    y = v + tile * 0.173 + 0.07 * noise(6, 4) + 0.027 * noise(24, 21) + 0.006 * noise(64, 69)
    layer = noise(9, 5, x, y) + 0.18 * noise(29, 19, x, y) + 0.045 * noise(75, 68)
    veins = np.exp(-8 * abs(layer)) + 0.45 * np.exp(-20 * abs(layer - 0.19))
    grout = (np.minimum(u % 0.25, v % 0.25) < 1 / 512)
    marble = 0.99 - 0.105 * veins + 0.037 * layer + fine - 0.03 * grout
    grain_u = u + 0.017 * noise(4, 3) + 0.003 * noise(15, 3)
    grain = (0.97 + 0.06 * noise(24, 2, grain_u, v) + 0.047 * noise(110, 4, grain_u, v)
             + 0.034 * noise(225, 6, grain_u, v) + fine)
    textures = dict(stone=tint((217, 218, 219), plaster), calcite=tint((249, 247, 242), plaster),
                wall=tint((142, 143, 145), plaster),
                floor=tint((228, 221, 212), marble), oak=tint((174, 148, 99), grain),
                walnut=tint((104, 72, 47), grain))
    if hotel:
        # Bookmatched Calacatta slabs with a broken grey vein and ochre inclusions.
        folded = abs(2 * u - 1)
        warp = (0.14 * noise(4, 4, folded, v) + 0.042 * noise(13, 11, folded, v)
                + 0.012 * noise(43, 32, folded, v) + 0.004 * noise(112, 93, folded, v))
        strata = 1.25 * folded - 1.85 * v + warp
        distance = abs((strata + 0.5) % 1 - 0.5)
        vein = np.exp(-distance * 32) + .40 * np.exp(-abs(distance - .044) * 85)
        ivory = tint((222, 215, 202), .985 + .042 * noise(6, 5, folded, v))
        gold = np.exp(-abs(distance - .070) * 110) * (.5 + .45 * noise(9, 8, folded, v))
        cutting = (np.minimum(u % .5, v % .5) < 1 / 512)
        textures["floor"] = np.clip(ivory - vein[..., None] * (98, 94, 82)
                                    - gold[..., None] * (28, 44, 61) - cutting[..., None] * 17, 0, 255).astype(np.uint8)
    return textures


def cached_atrium_textures(hotel):
    """atrium_textures(hotel), kept in scene_cache_dir() (making them takes about half a second): the file's name
    has a hash of atrium_textures' source, so that a change to it makes them again."""
    import hashlib
    import inspect
    import numpy as np
    key = hashlib.sha1(inspect.getsource(atrium_textures).encode()).hexdigest()[:12]
    path = os.path.join(scene_cache_dir(), f"{'hotel' if hotel else 'atrium'}-textures-{key}.npz")
    try:
        with np.load(path) as f:
            return {name: f[name] for name in f.files}
    except (OSError, ValueError, zipfile.BadZipFile):
        pass
    textures = atrium_textures(hotel)
    try:
        os.makedirs(scene_cache_dir(), exist_ok=True)
        with open(path + ".tmp", "wb") as f:
            np.savez(f, **textures)
        os.replace(path + ".tmp", path)
    except OSError as e:
        print(f"(the textures are not kept: {e})")
    return textures


class AtriumMesh:
    """Collect triangles by finish, so repeated coffers share one draw call per material."""

    def __init__(self):
        self.parts = {}

    def face(self, material, points, scale=3.0, along=None):
        a, b, c = points[:3]
        ab, ac = [v - u for u, v in zip(a, b)], [v - u for u, v in zip(a, c)]
        cross = (ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0])
        length = math.hypot(*cross)
        n = tuple(v / length for v in cross)
        axis = max(range(3), key=lambda i: abs(n[i]))
        # On vertical faces the grain runs up, on horizontal ones along the board.
        uv = ((2, 1), (0, 2), (0, 1))[axis]
        if uv[0] == along:
            uv = uv[::-1]
        vertices, indices = self.parts.setdefault(material, ([], []))
        start = len(vertices) // 9
        for pt in points:
            vertices.extend((*pt, 1., *n, pt[uv[0]] / scale, pt[uv[1]] / scale))
        for k in range(1, len(points) - 1):
            indices.extend((start, start + k, start + k + 1))

    def box(self, mat, x0, x1, y0, y1, z0, z1, along=None, bottom=None):
        def quad(points):
            self.face(mat, points, along=along)
        quad([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)])
        quad([(x1, y0, z0), (x0, y0, z0), (x0, y1, z0), (x1, y1, z0)])
        quad([(x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)])
        quad([(x1, y0, z1), (x1, y0, z0), (x1, y1, z0), (x1, y1, z1)])
        quad([(x0, y1, z1), (x1, y1, z1), (x1, y1, z0), (x0, y1, z0)])
        self.face(bottom or mat, [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)], along=along)

    def column(self, mat, x, z, radius, bottom, top, sides):
        ring = [(x + radius * math.cos(math.tau * k / sides),
                 z + radius * math.sin(math.tau * k / sides)) for k in range(sides)]
        for k, (ax, az) in enumerate(ring):
            bx, bz = ring[k - 1]
            self.face(mat, [(ax, bottom, az), (bx, bottom, bz), (bx, top, bz), (ax, top, az)])
        self.face(mat, [(a, top, b) for a, b in reversed(ring)])

    def sculpture(self):
        # The bottom latitude is a flat seat on the timber drum. Individual
        # quarried facets catch slightly different amounts of ceiling light.
        x, y, z, r = 7.84, 3.50, -11.56, 1.95
        def point(lat, lon):
            return (x + r * math.cos(lat) * math.cos(lon), y + r * math.sin(lat),
                    z + r * math.cos(lat) * math.sin(lon))
        rings = [math.radians(a) for a in range(-70, 90, 10)]
        for k in range(32):
            a, b = math.tau * k / 32, math.tau * (k + 1) / 32
            for low, high in zip(rings, rings[1:]):
                self.face("orb", [point(low, b), point(low, a), point(high, a), point(high, b)])
            self.face("orb", [point(rings[-1], b), point(rings[-1], a), (x, y + r, z)])
        self.face("orb", [point(rings[0], math.tau * k / 32) for k in range(32)])

    def upload(self, p, renderer, hotel, offset=(0.0, 0.0, 0.0)):
        textures = {name: renderer.register_texture(tex.ravel(), tex.shape[1], tex.shape[0], True)
                    for name, tex in cached_atrium_textures(hotel).items()}
        finishes = {"orb": ("calcite", (1, 1, 1)), "burgundy": ("stone", (.69, .46, .52)),
                    "amber": ("stone", (.87, .64, .38)), "green": ("stone", (.23, .53, .32)),
                    "reveal": ("oak", (.33, .35, .39)), "frame": ("oak", (.65, .60, .53))}
        emit = {"diffuser": (3.5, 3.55, 3.60), "diffuser_bright": (5.7, 5.65, 5.5),
                "rose_light": (1.04, .115, .225), "rose_edge": (.75, .082, .18), "rose_cove": (2.65, .38, .58),
                "amber_light": (2.7, 1.7, .83), "green_light": (.42, 1.7, .68),
                "gallery_light": (3.85, 3.86, 3.88), "cove_light": (12.5, 12.45, 12.4)}
        if hotel:
            finishes.update(brass=(None, (.91, .79, .58)), cable=(None, (.31, .29, .26)),
                            leather=("walnut", (.67, .56, .45)),
                            velvet=("stone", (.29, .38, .29)), foliage=("stone", (.22, .47, .32)),
                            soil=("walnut", (.28, .21, .18)), burgundy=("walnut", (.94, .89, .81)),
                            green=("stone", (.53, .57, .48)), frame=("walnut", (1., .96, .91)),
                            wall=("stone", (.59, .57, .54)))
            emit.update(diffuser=(3.65, 3.15, 2.62), diffuser_bright=(5.5, 4.88, 4.03),
                        rose_light=(1.8, .96, .46), rose_edge=(1.1, .59, .27), rose_cove=(2.4, 1.7, 1.18),
                        green_light=(1.8, 1.6, 1.14), opal=(4.6, 2.95, 1.58),
                        kick_light=(.52, .44, .33))
        V = p.TinyVector3f
        out = []
        for mat, (vertices, indices) in self.parts.items():
            tex, color = finishes.get(mat, (mat, (1., 1., 1.)))
            shape = renderer.register_shape(vertices, indices, textures.get(tex, -1), False)
            if mat == "polish":
                renderer.set_shape_material(shape, p.MATERIAL_GLASS, 1.)
            elif mat == "brass":
                renderer.set_shape_material(shape, p.MATERIAL_METAL, .18)
            elif mat in emit:
                renderer.set_shape_material(shape, p.MATERIAL_EMISSIVE, 0., emit[mat])
                color = tuple(min(1., v) for v in emit[mat])
            instance = renderer.register_graphics_instance(shape, V(*offset), p.TinyQuaternionf(0, 0, 0, 1),
                                                           V(*color), V(1, 1, 1), 1., True)
            out.append((None, instance, color))
        return out


HOTEL_SPHERE = ((7.84, 3.60, -11.56), 3.88)   # the hotel lobby's crystal sphere: centre, diameter (m)


def cornell_glass_sphere(p, app, center, diameter):
    renderer = app.renderer
    if hasattr(renderer, "register_unit_sphere"):
        shape = renderer.register_unit_sphere()
    else:
        shape = app.register_graphics_unit_sphere_shape(p.EnumSphereLevelOfDetail.SPHERE_LOD_HIGH, -1)
    renderer.set_shape_material(shape, p.MATERIAL_GLASS, 1.5)
    V = p.TinyVector3f
    white = (1., 1., 1.)
    instance = renderer.register_graphics_instance(shape, V(*center), p.TinyQuaternionf(0, 0, 0, 1),
                                                   V(*white), V(diameter, diameter, diameter), 1., True)
    return None, instance, white


def furnish_hotel(m):
    """The lobby fit-out, using the same shell and sightlines as the reference atrium."""
    box = m.box
    # Thin clear finish over the patterned stone. The tracer's index-one pane
    # transmits direct light and adds Fresnel reflections towards grazing angles.
    m.face("polish", [(-3, .009, 8), (19.5, .009, 8), (19.5, .009, -27), (-3, .009, -27)])
    for x in (1.90, 2.02, 13.60, 13.72):
        box("brass", x, x + .026, .010, .014, -26.95, 8)
    # Bronze collars, gallery handrail and walnut joinery.
    for z in (-7.86, -11.6, -15.35, -19.1, -22.85, -26.5):
        m.column("brass", 1.015, z, .413, .018, .14, 36)
        m.column("brass", 1.015, z, .413, 4.13, 4.29, 36)
    for x in range(2, 15):
        box("brass", x, x + .035, 5.43, 6.15, -17.97, -17.93)
    box("brass", 1.63, 14.3, 6.14, 6.19, -17.99, -17.91)
    for z in range(-17, -11):
        box("brass", 14.17, 14.21, 5.43, 6.15, z, z + .035)
    box("brass", 14.15, 14.23, 6.14, 6.19, -17.99, -12)

    # Framed walnut panels with pairs of opal sconces.
    for z in (-10.8, -8.4, -6, -3.6, -1.2, 1.2, 3.6, 6):
        box("walnut", 19.39, 19.49, .14, 10.3, z - 1.18, z + 1.18)
        box("brass", 19.374, 19.39, .14, 10.3, z - 1.16, z - 1.13)
        box("brass", 19.36, 19.39, 5.0, 6.38, z - .15, z + .15)
        for offset in (-.085, .085):
            m.column("opal", 19.31, z + offset, .045, 5.08, 6.30, 12)
    for z in (-24, -13.2, -8.9, -4.6, -.3):
        box("brass", -2.99, -2.9, 1.48, 2.4, z - .17, z + .17)
        m.column("opal", -2.85, z, .09, 1.56, 2.32, 16)

    # A floating ring chandelier frames the orb; its illuminated undersides
    # are also visible in the marble and the crystal.
    cx, cz = 7.84, -11.56
    for radius, y in [(2.1, 7.50), (1.26, 6.94)]:
        for k in range(80):
            a, b = math.tau * k / 80, math.tau * (k + 1) / 80
            def arc(r, h, angle):
                return (cx + r * math.cos(angle), h, cz + r * math.sin(angle))
            inside = radius - .10
            m.face("brass", [arc(radius, y, b), arc(radius, y, a), arc(radius, y + .11, a), arc(radius, y + .11, b)])
            m.face("brass", [arc(inside, y, a), arc(inside, y, b), arc(inside, y + .11, b), arc(inside, y + .11, a)])
            m.face("brass", [arc(inside, y + .11, a), arc(inside, y + .11, b), arc(radius, y + .11, b), arc(radius, y + .11, a)])
            m.face("opal", [arc(inside, y, b), arc(inside, y, a), arc(radius, y, a), arc(radius, y, b)])
        for k in range(3):
            angle = math.tau * k / 3 + .45
            # A satin sheath and a two-pixel silhouette at the lobby entrance
            # keep the suspension legible as the subpixel camera samples move.
            m.column("cable", cx + radius * math.cos(angle), cz + radius * math.sin(angle), .030, y + .11, 11.05, 16)

    # Honed stone counter, reeded timber front, and an illuminated toe kick.
    box("calcite", 1.64, 6.56, .012, .25, -25.51, -24.70)
    box("walnut", 1.6, 6.6, .25, 1.18, -25.55, -24.45)
    # Recess a broad, low-radiance diffuser behind the lip so both the light
    # and its marble reflection cover several pixels from the lobby entrance.
    box("walnut", 1.6, 6.6, .14, .25, -24.53, -24.45)
    m.face("kick_light", [(1.68, .025, -24.695), (6.52, .025, -24.695),
                          (6.52, .165, -24.695), (1.68, .165, -24.695)])
    for k in range(46):
        x = 1.62 + k * .108
        box("oak", x, x + .065, .14, 1.11, -24.46, -24.40)
    box("calcite", 1.48, 6.72, 1.14, 1.26, -25.62, -24.34)
    for x in (2.15, 5.85):
        m.column("brass", x, -24.96, .11, 1.26, 1.31, 24)
        m.column("brass", x, -24.96, .028, 1.31, 1.60, 16)
        m.column("opal", x, -24.96, .18, 1.60, 1.74, 32)

    # Moss velvet banquettes with separate piped cushions and a recessed brass base.
    for x, z in [(2.72, -5.1), (10.15, -5.45), (11.15, -22.6)]:
        box("brass", x + .16, x + 2.12, .018, .14, z - .79, z - .12)
        box("leather", x, x + 2.28, .14, .31, z - .91, z)
        for k in range(3):
            left = x + k * .76 + .015
            box("velvet", left, left + .732, .31, .48, z - .72, z - .018)
            box("velvet", left, left + .732, .34, .84, z - .91, z - .725)
        box("leather", x - .065, x + .045, .27, .66, z - .91, z - .035)
        box("leather", x + 2.24, x + 2.35, .27, .66, z - .91, z - .035)
    # Splayed palm fronds break up the straight gallery lines.
    for px, pz in [(1.83, -16.6), (12.85, -8.15), (7.5, -24.5)]:
        m.column("brass", px, pz, .30, .015, .52, 36)
        m.column("soil", px, pz, .286, .52, .525, 32)
        for leaf in range(12):
            az = leaf * 2.40
            reach = .57 + .18 * math.sin(leaf * 5.12)
            rise = .83 + .34 * math.cos(leaf * 1.49)
            def frond(t, width):
                d = reach * t * t
                return (px + d * math.cos(az) - width * math.sin(az), .51 + rise * math.sin(2.05 * t),
                        pz + d * math.sin(az) + width * math.cos(az))
            for k in range(7):
                t, u = k / 7, (k + 1) / 7
                w0, w1 = .07 * math.sin(math.pi * t), .07 * math.sin(math.pi * u)
                corners = [frond(t, -w0), frond(u, -w1), frond(u, w1), frond(t, w0)]
                if k == 0:
                    corners.pop()
                if k == 6:
                    corners.pop(2)
                m.face("foliage", corners)


def build_atrium(p, app, hotel=False, offset=(0.0, 0.0, 0.0)):
    """Reconstruct the reference atrium in meters, with Y up and the rear portal at negative Z."""
    m = AtriumMesh()
    box = m.box
    m.face("floor", [(-3, 0, 8), (19.5, 0, 8), (19.5, 0, -27), (-3, 0, -27)], scale=6.5)
    box("wall", -3, 19.5, 0, 11.25, 8, 8.2)
    box("wall", -3, 19.5, 11.1, 11.3, -27, 8)

    # Back wall and deep rose hall. The glazing sits above a short flight of stairs.
    box("wall", -3, .35, 0, 11.1, -27.3, -27)
    box("wall", 10.74, 19.5, 0, 11.1, -27.3, -27)
    box("wall", .35, 10.74, 9.04, 11.1, -27.3, -27)
    for x in (.35, 10.24):
        box("frame", x, x + .5, 0, 9.04, -27.55, -26.98)
    box("frame", .85, 10.24, 8.57, 9.04, -27.55, -26.98)
    box("burgundy", .33, .85, 0, 8.6, -35, -27.55)
    box("burgundy", 10.24, 10.75, 0, 8.6, -35, -27.55)
    box("burgundy", .35, 10.74, 8.58, 8.75, -35, -27.5)
    box("burgundy", .35, 10.74, -.2, 0, -35, -27)
    box("burgundy", .35, 10.74, 0, 8.6, -35.3, -35)
    box("burgundy", .85, 10.24, 8.20, 8.60, -27.55, -27.44)
    m.face("rose_cove", [(.86, 8.20, -27.56), (10.21, 8.20, -27.56),
                         (10.21, 8.57, -27.56), (.86, 8.57, -27.56)])
    for k in range(4):
        box("burgundy", 1.6, 9.42, 0, (k + 1) * .36, -35, -28.55 - k * .78)
    for col in range(6):
        for row in range(6):
            x, y = 1.15 + col * 1.25, 1.48 + row * 1.15
            m.face("rose_edge", [(x, y, -34.96), (x + 1.18, y, -34.96),
                                  (x + 1.18, y + 1.08, -34.96), (x, y + 1.08, -34.96)])

            m.face("rose_light", [(x + .06, y + .06, -34.955), (x + 1.12, y + .06, -34.955),
                                  (x + 1.12, y + 1.02, -34.955), (x + .06, y + 1.02, -34.955)])

    # Side walls have openings at both gallery and ground level.
    box("wall", -3.25, -3, 0, 11.1, -27, -20.15)
    box("wall", -3.25, -3, 0, 11.1, -16.7, 8)
    box("wall", -3.25, -3, 3.38, 11.1, -20.15, -16.7)
    box("frame", -3.27, -3.02, 0, 3.38, -20.15, -16.7)
    box("frame", -3.02, -3.01, 0, 3.14, -19.97, -16.88)
    for za, zb in [(-27, -20.9), (-16.4, -15.05), (-12.35, 8)]:
        box("wall", 19.5, 19.8, 0, 11.1, za, zb)
    box("wall", 19.5, 19.8, 3.18, 11.1, -20.9, -16.4)
    box("wall", 19.5, 19.8, 0, 5.42, -15.05, -12.35)
    box("wall", 19.5, 19.8, 8.03, 11.1, -15.05, -12.35)
    for za, zb, bottom, top, end, finish, light in [
            (-20.9, -16.4, 0, 3.18, 21.75, "amber", "amber_light"), (-15.05, -12.35, 5.42, 8.03, 20.70, "green", "green_light")]:
        box("frame", 19.48, 20.05, bottom, top, za, za + .18)
        box("frame", 19.48, 20.05, bottom, top, zb - .18, zb)
        box("frame", 19.48, 20.05, top - .18, top, za + .18, zb - .18)
        box(finish, 19.5, end, bottom - .12, bottom, za, zb)
        box(finish, 20.05, end, bottom, top, za, za + .18)
        box(finish, 20.05, end, bottom, top, zb - .18, zb)
        box(finish, 19.8, end, top, top + .1, za, zb)
        box(finish, end, end + .1, bottom, top, za, zb)
        m.face(light, [(end - .82, top - .04, za + .2), (end - .08, top - .04, za + .2),
                       (end - .08, top - .04, zb - .2), (end - .82, top - .04, zb - .2)])

    box("stone", -3, 1.62, 4.30, 5.43, -27, -7.35)
    box("calcite", 1.62, 19.5, 4.30, 5.43, -20.7, -17.9)
    box("calcite", 14.12, 19.5, 4.30, 5.43, -17.9, -12.0)
    box("stone", 14.61, 19.5, 4.30, 5.43, -12, -11.04)
    # Linear fixtures on the inside fascia throw a grazing light across the
    # sculpture. A cove along the landing washes the wall above the ramp.
    m.face("gallery_light", [(1.625, 4.65, -17.85), (1.625, 4.65, -7.50),
                             (1.625, 5.12, -7.50), (1.625, 5.12, -17.85)])

    for z in (-7.86, -11.6, -15.35, -19.1, -22.85, -26.5):
        m.column("stone", 1.015, z, .395, 0, 4.30, 10)
    for z in (-12.35, -16.95, -20.3):
        box("stone", 14.12, 14.67, 0, 4.3, z - .31, z + .31)

    # A solid inclined access ramp joins the upper landing on the right.
    # The narrow outer cheek rises above the walking surface.
    for x0, x1, foot in [(14.61, 14.83, .08), (14.83, 19.5, -1.45)]:
        for x in (x0, x1):
            face = [(x, 0, -11.04), (x, 0, foot), (x, 5.43, -11.04)]
            m.face("stone", face if x == x0 else face[::-1])
        m.face("stone", [(x0, 0, foot), (x1, 0, foot), (x1, 5.43, -11.04), (x0, 5.43, -11.04)])

    # Wall-facing strips in stone channels, level on the landing and pitched on the ramp.
    for za, ya, zb, yb in [(-17.88, 5.43, -11.04, 5.43), (-11.04, 5.43, -1.45, 0)]:
        for x, material in [(15.07, "stone"), (15.15, "cove_light")]:
            m.face(material, [(x, ya, za), (x, yb, zb), (x, yb + .22, zb), (x, ya + .22, za)])
        m.face("stone", [(15.07, ya + .22, za), (15.07, yb + .22, zb),
                         (15.15, yb + .22, zb), (15.15, ya + .22, za)])

    box("stone", 5.49, 10.16, 0, .39, -13.82, -9.31)
    box("stone", 6.04, 9.61, .39, .79, -13.27, -9.86)
    m.column("walnut", 7.84, -11.56, .63, .79, 1.70, 16)
    if hotel:
        furnish_hotel(m)
    else:
        m.sculpture()
        for x, z in [(2.91, -5.22), (10.12, -5.08), (3.23, -21.64), (10.66, -22.74)]:
            box("oak", x + .27, x + 1.61, 0, .065, z - .56, z - .21)
            box("oak", x, x + 1.88, .065, .497, z - .77, z)

    # Three bays across. Deep timber reveals occlude the edges of the luminous
    # panels at grazing angles. Narrow mullions split each diffuser into four.
    for i in range(4):
        x = 1.68 + 4 * i
        box("reveal", x, x + .8, 10.15, 11.06, -24.42, 8.38, along=2, bottom="oak")
    for i in range(3):
        x = 2.48 + 4 * i
        for j in range(9):
            z = -24.42 + 4 * j
            box("reveal", x, x + 3.2, 10.15, 11.06, z, z + .8, along=0, bottom="oak")
            if j == 8:
                break
            za, zb = z + .8, z + 4
            m.face("diffuser_bright" if j in (1, 2) else "diffuser", [(x, 11.05, za), (x + 3.2, 11.05, za), (x + 3.2, 11.05, zb), (x, 11.05, zb)])
            box("stone", x + 1.565, x + 1.635, 11.02, 11.045, za, zb)
            box("stone", x, x + 3.2, 11.02, 11.045, za + 1.565, za + 1.635)
    built = m.upload(p, app.renderer, hotel, offset)
    if hotel:
        center, diameter = HOTEL_SPHERE
        built.append(cornell_glass_sphere(p, app, [c + o for c, o in zip(center, offset)], diameter))
    return built


CORNELL_VIEWS = ("front", "wide", "detail", "caustics")


def compare_cornell(view, pixels):
    """Compare the displayed RGB bytes at the published resolution, without resampling."""
    import numpy as np
    from PIL import Image

    folder = os.path.join(cache_dir(), "cornell2026", "references")
    filename = f"render_{view}.png"
    path = os.path.join(folder, filename)
    if not os.path.isfile(path):
        os.makedirs(folder, exist_ok=True)
        download_file(f"{MODELS['cornell2026']['url']}/{filename}", path)
    with Image.open(path) as image:
        reference = np.asarray(image.convert("RGB"), dtype=np.float32)
    if pixels.shape != reference.shape:
        raise ValueError(f"Expected {reference.shape} RGB pixels for {path}, got {pixels.shape}")
    error = pixels - reference
    mse = np.mean(error**2, dtype=np.float64)
    psnr = 10 * math.log10(255**2 / mse) if mse else math.inf
    print(f"{view} vs {path}\n  RGB MAE {np.abs(error).mean():.2f} / 255, PSNR {psnr:.2f} dB")


def cornell_cameras(scene):
    """The four published views are root nodes with column-major glTF transforms, looking along local -Z."""
    cameras = {}
    for node in scene["nodes"]:
        if "camera" not in node or not node["name"].startswith("camera_"):
            continue
        m = node["matrix"]
        x, y, z = (-v for v in m[8:11])
        fov = scene["cameras"][node["camera"]]["perspective"]["yfov"]
        distance = 4.0 if node["name"] == "camera_front" else 1.0
        cameras[node["name"][7:]] = dict(target=[m[i+12] - distance * m[i+8] for i in range(3)],
                                          distance=distance, yaw=math.degrees(math.atan2(x, z)),
                                          pitch=math.degrees(math.asin(y)), fov=math.degrees(fov))
    return cameras


def film_reflectance(f0, film):
    """Tabulate the constant-thickness coating vs. the cosine of the microfacet incidence angle.

    Belcour and Barla (2017), using the two interference orders and the Fourier
    fit of the color matching functions from KHR_materials_iridescence.
    https://github.com/KhronosGroup/glTF/tree/main/extensions/2.0/Khronos/KHR_materials_iridescence
    """
    import numpy as np

    n = film["iridescenceIor"]
    thickness = film["iridescenceThicknessMaximum"]  # no thickness map
    cosine = np.linspace(0, 1, 256)[:, None]
    transmitted = np.sqrt(1 - (1 - cosine**2) / n**2)
    base = np.asarray(f0)
    metal_ior = (1 + np.sqrt(base)) / (1 - np.sqrt(np.minimum(base, 0.99999)))

    def fresnel(a, b, c):
        normal = ((a - b) / (a + b))**2
        return normal + (1 - normal) * (1 - c)**5

    outer = fresnel(1, n, cosine)
    inner = fresnel(n, metal_ior, transmitted)
    product = np.clip(outer * inner, 0, 0.99999)
    returned = inner * (1 - outer)**2 / (1 - product)
    rgb = outer + returned
    # Gaussian lobes of X, Y, Z and a second X lobe, in inverse metres.
    amplitude = np.array([5.4856, 4.4201, 5.2481, .97470]) * 1e-13
    frequency = np.array([1.681, 1.7953, 2.2084, 2.2399]) * 1e6
    variance = np.array([4.3278, 9.3046, 6.6121, 4.5282]) * 1e9
    weights = amplitude * np.sqrt(2 * np.pi * variance) / 1.0685e-7
    to_rgb = np.array([[3.24045, -0.96927, 0.05564], [-1.53714, 1.87601, -0.20403],
                       [-0.49853, 0.04156, 1.05723]])
    for order in (1, 2):
        phase = order * 4 * np.pi * n * thickness * 1e-9 * transmitted
        waves = weights * np.exp(-variance * phase**2) * np.cos(frequency * phase)
        waves[:, 0] += waves[:, 3]
        sign = np.where(metal_ior >= n, -1., 1.)
        rgb += 2 * (returned + outer - 1) * (sign * np.sqrt(product))**order * (waves[:, :3] @ to_rgb)
    uncoated = base + (1 - base) * (1 - cosine)**5
    return np.clip(uncoated + film["iridescenceFactor"] * (rgb - uncoated), 0, 1).astype("f")


def build_cornell2026(p, renderer, offset, scene):
    """Load the slatted pendant glTF. Its meshes are root nodes with position and rotation,
    and its attributes, indices and PNGs are packed in one embedded buffer."""
    import base64
    import io
    import numpy as np
    from PIL import Image

    uri = scene.pop("buffers")[0]["uri"]
    data = memoryview(base64.b64decode(uri.split(",", 1)[1]))
    del uri

    def view(index):
        v = scene["bufferViews"][index]
        start = v.get("byteOffset", 0)
        return data[start:start + v["byteLength"]]

    def array(index):
        a = scene["accessors"][index]
        dtype = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[a["componentType"]]
        return np.frombuffer(view(a["bufferView"]), dtype, offset=a.get("byteOffset", 0)).reshape(a["count"], -1)

    textures = {}

    def texture(info):
        if not info:
            return -1
        source = scene["textures"][info["index"]]["source"]
        if source not in textures:
            image = Image.open(io.BytesIO(view(scene["images"][source]["bufferView"]))).convert("RGB")
            # glTF's v=0 already addresses the top row.
            textures[source] = renderer.register_texture(np.asarray(image), image.width, image.height, False)
        return textures[source]

    def upload(primitive):
        attrs = primitive["attributes"]
        positions = array(attrs["POSITION"])
        vertices = np.empty((len(positions), 9), dtype=np.float32)
        vertices[:, :3], vertices[:, 3] = positions, 1
        vertices[:, 4:7], vertices[:, 7:] = array(attrs["NORMAL"]), array(attrs["TEXCOORD_0"])
        indices = array(primitive["indices"]).astype(np.int32).ravel()

        material = scene["materials"][primitive["material"]]
        ext = material.get("extensions", {})
        pbr = material["pbrMetallicRoughness"]
        color = srgb(pbr["baseColorFactor"][:3])
        tex = texture(pbr.get("baseColorTexture"))
        shape = renderer.register_shape(vertices, indices, tex, True)
        roughness = pbr["roughnessFactor"]
        normal = material.get("normalTexture", {})
        aniso = ext.get("KHR_materials_anisotropy", {})
        surface = dict(normal_texture=texture(normal), normal_scale=normal.get("scale", 1),
                       roughness_texture=texture(pbr.get("metallicRoughnessTexture")), roughness=roughness)
        if normal or aniso:
            surface.update(tangents=array(attrs["TANGENT"]), anisotropy=aniso.get("anisotropyStrength", 0),
                           rotation=aniso.get("anisotropyRotation", 0))
        if "KHR_materials_iridescence" in ext:
            surface["film"] = film_reflectance(pbr["baseColorFactor"][:3], ext["KHR_materials_iridescence"])
        if "KHR_materials_volume" in ext:
            volume = ext["KHR_materials_volume"]
            surface["absorption"] = -np.log(volume["attenuationColor"]) / volume["attenuationDistance"]
        fuzz = 2 * roughness ** 2
        if "emissiveFactor" in material:
            surface["single_sided_emission"] = not material.get("doubleSided", False)
            strength = ext["KHR_materials_emissive_strength"]["emissiveStrength"]
            emission = [c * strength for c in material["emissiveFactor"]]
            renderer.set_shape_material(shape, p.MATERIAL_EMISSIVE, 0, emission)
        elif "KHR_materials_transmission" in ext:
            renderer.set_shape_material(shape, p.MATERIAL_GLASS, ext["KHR_materials_ior"]["ior"])
        elif pbr["metallicFactor"] >= 0.5:
            renderer.set_shape_material(shape, p.MATERIAL_METAL, fuzz)
        else:
            renderer.set_shape_material(shape, p.MATERIAL_LAMBERTIAN, 0)
            if roughness < 0.5 or material["name"].startswith("Glazed_Ceramic"):
                renderer.set_shape_coat(shape, 0.04, fuzz)
        renderer.set_shape_surface(shape, **surface)
        return shape, color

    out = []
    V, Q = p.TinyVector3f, p.TinyQuaternionf
    for i in scene["scenes"][scene["scene"]]["nodes"]:
        node = scene["nodes"][i]
        if "mesh" in node:
            pos = V(*[x + o for x, o in zip(node["translation"], offset)])
            for primitive in scene["meshes"][node["mesh"]]["primitives"]:
                shape, color = upload(primitive)
                instance = renderer.register_graphics_instance(shape, pos, Q(*node["rotation"]), V(*color),
                                                               V(1, 1, 1), 1.0, True)
                out.append((None, instance, color))
    return out


class Viewer:
    """The window's scene: one model at a time. Each model is loaded once, its instances too; the others' are
    hidden (alpha 0, which neither the path tracer nor the rasterizer draws), so switching back is immediate.
    (renderer.remove_all_instances() would remove the shapes as well.)"""

    def __init__(self, p, app, variant=None, camera="front", on_progress=None):
        self.p, self.app, self.r, self.variant = p, app, app.renderer, variant
        self.on_progress = on_progress
        self.cornell_view = camera
        self.restore_settings = {}
        self.loaded = {}    # model -> (its shapes, [(instance, color)])
        self.offsets = {}   # model -> where it is placed (added to its positions, lamp and camera; default: 0)
        self.name = None
        self.camera = None

    def offset(self, name):
        return tuple(self.offsets.get(name, (0.0, 0.0, 0.0)))

    def build_atrium(self):
        return build_atrium(self.p, self.app, offset=self.offset("atrium"))

    def build_hotel(self):
        return build_atrium(self.p, self.app, hotel=True, offset=self.offset("hotel"))

    def build_cornell2026(self):
        import json
        try:
            import OpenEXR
        except ImportError as exc:
            raise SystemExit("Cornell 2026 needs OpenEXR. Run python -m pip install 'OpenEXR>=3.3'") from exc
        name = "cornell2026"
        directory = fetch(name, on_progress=self.on_progress)
        if self.on_progress:
            self.on_progress(f"Loading {name}", "Parsing glTF and HDR environment...", None)
        gltf, exr = MODELS[name]["files"]
        with open(os.path.join(directory, gltf), "rb") as f:
            scene = json.load(f)
        self.cornell_cameras = cornell_cameras(scene)
        with OpenEXR.File(os.path.join(directory, exr)) as f:
            self.studio = self.r.path_tracer.register_environment(f.channels()["RGB"].pixels)
        return build_cornell2026(self.p, self.r, self.offset(name), scene)

    def build_holiday(self):
        """Load the same embedded-buffer glTF used by the static WebGPU viewer."""
        import json
        asset = os.path.join(os.path.dirname(__file__), "assets", "holiday", "holiday.gltf")
        with open(asset, encoding="utf-8") as f:
            scene = json.load(f)
        metadata = scene["extras"]["holiday"]
        MODELS["holiday"].update(camera=metadata["camera"], lamp=metadata["lamp"],
                                 exposure=metadata.get("exposure", 1.0))
        return build_cornell2026(self.p, self.r, self.offset("holiday"), scene)

    def build_chess(self):
        """warp-optix's chess set (pathtracer_chess.py): [(None, instance, color)]."""
        if __package__:     # (installed: pytinydiffsim_examples)
            from . import pathtracer_chess
        else:
            import pathtracer_chess
        scene = pathtracer_chess.TinyChessScene()
        pathtracer_chess.build_chess_scene(scene)
        # (the wood's shine: its specular reflection, a coat, set_shape_coat; subtle: at grazing angles a quarter of
        # a dielectric's)
        return scene.upload(self.p, self.r, self.offset("chess"), coat_grazing=0.25)

    def obj_file(self, name):
        obj = (self.variant + ".obj") if (self.variant and name == "cornell") else MODELS[name]["obj"]
        return os.path.join(fetch(name, on_progress=self.on_progress), obj)

    def show(self, name):
        p, r = self.p, self.r
        model = MODELS[name]
        V, Q = p.TinyVector3f, p.TinyQuaternionf
        if name not in self.loaded and "build" in model:
            t0 = time.time()
            if self.on_progress:
                self.on_progress(f"Loading {name}", "Building scene geometry...", None)
            built = getattr(self, "build_" + model["build"])()
            self.loaded[name] = ([s for s, _, _ in built if s is not None], [(i, c) for _, i, c in built])
            print(f"{name}: {len(built)} instances in {time.time() - t0:.1f} s")
        if name not in self.loaded:
            t0 = time.time()
            obj_path = self.obj_file(name)
            if self.on_progress:
                self.on_progress(f"Loading {name}", "Parsing OBJ meshes and textures...", None)
            # a downloaded model's parsed shapes are kept next to it: the next runs read them, not the OBJ
            shapes = p.load_obj(self.app, obj_path, cache_dir=cache_dir() if "zip" in model else "")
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
                instances.append((r.register_graphics_instance(s.shape, V(*self.offset(name)), Q(0, 0, 0, 1),
                                                               V(*color),
                                                               V(1, 1, 1), 1.0, True), color))
            self.loaded[name] = (shapes, instances)
        for other, (_, instances) in self.loaded.items():
            for instance, color in instances:
                r.write_single_instance_color_to_cpu(V(*color), 1.0 if other == name else 0.0, instance)
        r.write_transforms()
        shapes = self.loaded[name][0]

        tracer = r.path_tracer
        for key, value in self.restore_settings.items():
            setattr(tracer, key, value)
        self.restore_settings.clear()
        for key, value in model.get("settings", {}).items():
            self.restore_settings[key] = getattr(tracer, key)
            setattr(tracer, key, value)
        tonemaps = dict(aces=p.TONEMAP_ACES, reinhard=getattr(p, "TONEMAP_REINHARD", p.TONEMAP_ACES))
        tracer.tonemap = tonemaps.get(model.get("tonemap"), p.TONEMAP_CLAMP)
        tracer.exposure = model.get("exposure", 1.0)
        if hasattr(tracer, "contrast"):   # (after the tonemapping, in sRGB)
            tracer.contrast = model.get("contrast", 1.0)
            tracer.saturation = model.get("saturation", 1.0)
        if "sun_and_sky" in model:
            tracer.set_default_lights(**model["sun_and_sky"])
        else:
            if name == "cornell2026":
                tracer.set_environment(self.studio)
            else:
                tracer.set_sky(*(model.get("sky") or ((0, 0, 0),) * 3))
            sun = model.get("sun")
            if sun and "disk_scale" in sun:
                tracer.set_sun(sun["direction"], sun["radiance"], sun.get("angle", 1.5), sun["disk_scale"])
            elif sun:
                tracer.set_sun(sun["direction"], sun["radiance"], sun.get("angle", 1.5))
            else:
                tracer.disable_sun()
        if "lamp_from" in model:
            # that material's emissive quad, sampled as the lamp: its box's two longest sides, emitting down
            lamps = [s for s in shapes if s.material_name == model["lamp_from"]]
            o = self.offset(name)
            lo = [min(s.bounds_min[a] for s in lamps) + o[a] for a in range(3)]
            hi = [max(s.bounds_max[a] for s in lamps) + o[a] for a in range(3)]
            emit = [e * model.get("lamp_scale", 1.0) for e in lamps[0].emission]
            for s in lamps:
                r.set_shape_material(s.shape, p.MATERIAL_EMISSIVE, 0.0, emit)
            tracer.set_lamp((lo[0], lo[1], lo[2]), (hi[0] - lo[0], 0, 0), (0, 0, hi[2] - lo[2]), emit)
        elif "lamp" in model:
            corner, edge_u, edge_v, radiance = model["lamp"]
            # (lamp_seen: reflections show it, the scene having no emissive shape in its place)
            seen = dict(seen_in_reflections=True) if model.get("lamp_seen") else {}
            tracer.set_lamp([c + o for c, o in zip(corner, self.offset(name))], edge_u, edge_v, radiance, **seen)
        elif "lamp_sphere" in model:
            center, radius, radiance = model["lamp_sphere"]
            tracer.set_lamp_sphere([c + o for c, o in zip(center, self.offset(name))], radius, radiance,
                                   seen_in_reflections=bool(model.get("lamp_seen")))
        elif "sun_and_sky" not in model:
            tracer.disable_lamp()
        if "background" in model:
            tracer.set_background(*model["background"])
        else:
            tracer.disable_background()
        tracer.reset()
        self.name = name
        self.reset_camera()

    def reset_camera(self):
        camera = self.cornell_cameras[self.cornell_view] if self.name == "cornell2026" else MODELS[self.name]["camera"]
        target = [t + o for t, o in zip(camera["target"], self.offset(self.name))]
        self.camera = dict(camera, target=target)
        cam = self.p.TinyCamera()
        cam.set_camera_up_axis(1)
        cam.set_camera_target_position(*target)
        cam.set_camera_distance(camera["distance"])
        cam.set_camera_yaw(camera["yaw"])
        cam.set_camera_pitch(camera["pitch"])
        self.r.set_camera(cam)


# -- the window -----------------------------------------------------------------------------------------------


class FlyCamera:
    """Free flight, as Metamorphysics' viewer_controls.FlyCamera: W / S / A / D move the eye along the view and
    across it, Q / E along the up axis (y), with inertia (a key accelerates, the eye coasts to rest after it), at
    speeds that follow the model's size; left-drag turns the view about the eye, a little behind the mouse (it
    reaches the mouse's speed in a few frames and settles as soon after it stops), right-drag pans, the wheel moves
    along the view. It drives pytinyopengl3's TinyCamera, which looks along (cos p sin y, sin p, cos p cos y) for a
    yaw y and a pitch p."""

    ACCELERATION = 0.8     # per second squared, times the model's scale
    TOP_SPEED = 0.8        # per second, times that scale (Shift: 2.5 times)
    COAST = 0.15           # s, the time constant with which the eye comes to rest
    LOOK = 0.25            # degrees per pixel dragged
    LOOK_LAG = 0.03        # s, the time constant with which the view follows the mouse (0: at once)

    def __init__(self, p, app):
        self.p, self.app = p, app
        self.keys, self.velocity = set(), [0.0, 0.0, 0.0]
        self.drag, self.last_mouse, self.last_time = None, (0, 0), time.perf_counter()

    def reset(self, camera):
        self.yaw, self.pitch, self.scale = camera["yaw"], camera["pitch"], camera["distance"]
        self.look = [self.yaw, self.pitch]     # where the mouse has turned the view to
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

    def entry(self, offset, fov):
        """The camera as a model's camera entry (less the model's offset), to paste into MODELS."""
        t = [e + c * self.scale - o for e, c, o in zip(self.eye, self.forward(), offset)]
        return (f"camera=dict(target=({t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}), distance={self.scale:.5g}, "
                f"yaw={self.yaw:.2f}, pitch={self.pitch:.2f}, fov={fov:g}),")

    def key(self, ch, down):
        (self.keys.add if down else self.keys.discard)(ch)

    def update(self):
        now = time.perf_counter()
        dt, self.last_time = min(now - self.last_time, 0.1), now
        turned = self.turn(dt)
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
            if turned:
                self.apply()
            return
        f, right, _ = self.axes()
        self.move([(right[a] * v[0] + f[a] * v[1] + (1.0 if a == 1 else 0.0) * v[2]) * dt for a in range(3)])
        self.apply()

    def turn(self, dt):
        """The view toward where the mouse turned it, in dt: the remaining turn times 1 - exp(-dt / LOOK_LAG),
        all of it once under a thousandth of a degree (the camera then stands exactly still: the path tracer
        averages its frames). Whether it turned."""
        dy, dp = self.look[0] - self.yaw, self.look[1] - self.pitch
        if dy == 0.0 and dp == 0.0:
            return False
        if abs(dy) < 1e-3 and abs(dp) < 1e-3:
            self.yaw, self.pitch = self.look
        else:
            k = 1.0 - math.exp(-dt / self.LOOK_LAG) if self.LOOK_LAG > 0 else 1.0
            self.yaw += dy * k
            self.pitch += dp * k
        return True

    def button(self, button, down, x, y):
        self.drag = button if down else None
        self.last_mouse = (x, y)

    def mouse_move(self, x, y):
        dx, dy = x - self.last_mouse[0], y - self.last_mouse[1]
        self.last_mouse = (x, y)
        if self.drag == 0:      # look around, about the eye (update() turns the view)
            self.look[0] -= dx * self.LOOK
            self.look[1] = max(-89.0, min(89.0, self.look[1] - dy * self.LOOK))
        elif self.drag in (1, 2):   # pan
            _, right, up = self.axes()
            k = 0.002 * self.scale
            self.move([(-right[a] * dx + up[a] * dy) * k for a in range(3)])
            self.apply()

    def wheel(self, dx, dy):
        f = self.forward()
        self.move([c * dy * 0.05 * self.scale for c in f])
        self.apply()



# the panel's help page (H): "## title" heads a section, "key\twhat it does" goes in two columns
HELP = """## Scenes
N / B\tthe next or the previous scene
1 - 9, 0\ta scene (or click one in the scenes page)

## Free flight
W / S\tforward, back
A / D\tleft, right
Q / E\tdown, up
Shift\tfaster
left-drag\tlook around
right-drag\tpan
R\treset the camera
C\tprint the camera (a model's camera entry)

## Path tracer
V\tdenoiser on or off
Y\ttemporal anti-aliasing on or off
F\tcycle Cornell 2026 reference cameras
T\ttrace at 0.5 (the default), 0.75 or 1 of the window's resolution
G\tone GPU or two
- / =\texposure
P\tsave a PNG
H\tthis panel
Esc\tquit

With the camera and the scene still, the frames are averaged after half a second: the image settles and stops \
changing. Moving anything starts it over.

## Models
""" + "\n".join(f"{name}: {model['credit']}" for name, model in MODELS.items())


def message(app, text):
    """text over the frame, at the left, halfway down (a scene loading, say)"""
    h = app.window.get_height()
    app.draw_text(text, 13, h // 2 + 1, 0.4, [0.0, 0.0, 0.0, 0.85])   # a shadow, on any background
    app.draw_text(text, 12, h // 2, 0.4, [1.0, 1.0, 1.0, 1.0])


STARTUP = "Startup Wait"
CHAR_WIDTH = 64 * 0.36     # about, at text size 1: there is no text measure in the bindings


def text_lines(text, width, size):
    """text wrapped to lines of about width pixels at this text size"""
    chars = max(16, int(width / (CHAR_WIDTH * size)))
    return [line for part in text.split("\n") for line in (textwrap.wrap(part, chars) or [""])] if text else []


def draw_progress(app, title, heading, detail="", fraction=None, banner="", bar=True):
    """A white loading screen: banner (such as STARTUP) over a card that says what it waits for: heading, a progress
    bar (fraction; None: an indeterminate one, which moves as long as this is called; bar False: none) and detail.
    Draws a frame and so pumps the window's events: raises KeyboardInterrupt if the window was closed."""
    if app.window.requested_exit():
        raise KeyboardInterrupt("Window closed during loading")
    app.set_background_color(1.0, 1.0, 1.0)    # swap_buffer clears the next frame to it
    w, h = max(320, app.window.get_width()), max(200, app.window.get_height())
    card_w = min(760, max(300, int(w * 0.6)))
    pad = 24
    heading_lines = text_lines(heading, card_w - 2 * pad, 0.34)
    detail_lines = text_lines(detail, card_w - 2 * pad, 0.28)
    bar_h = 20 if bar else 0
    card_h = pad + 22 * len(heading_lines) + (16 + bar_h if bar else 0) + 12 + 18 * len(detail_lines) + pad
    x0 = (w - card_w) * 0.5
    y0 = (h - card_h) * 0.5 + (32 if banner else 0)
    bar_x0, bar_x1 = x0 + pad, x0 + card_w - pad
    bar_y0 = y0 + pad + 22 * len(heading_lines) + 8
    bar_y1 = bar_y0 + bar_h
    if banner:
        size = 0.6
        bx = max(12, int((w - len(banner) * CHAR_WIDTH * size) * 0.5))
        app.draw_text(banner, bx, int(y0 - 64), size, [0.1, 0.1, 0.1, 1.0])
    if hasattr(app, "draw_rect"):
        app.draw_rect(x0 - 1, y0 - 1, x0 + card_w + 1, y0 + card_h + 1, [0.80, 0.82, 0.86, 1.0])
        app.draw_rect(x0, y0, x0 + card_w, y0 + card_h, [0.97, 0.97, 0.98, 1.0])
        if bar:
            app.draw_rect(bar_x0, bar_y0, bar_x1, bar_y1, [0.87, 0.89, 0.92, 1.0])
            bar_w = bar_x1 - bar_x0
            if fraction is not None:
                fill = max(0.0, min(1.0, float(fraction)))
                if fill > 0.0:
                    app.draw_rect(bar_x0, bar_y0, bar_x0 + bar_w * fill, bar_y1, [0.20, 0.50, 0.90, 1.0])
            else:
                phase = (time.monotonic() * 0.65) % 1.0
                seg = bar_w * 0.28
                sx0 = bar_x0 + phase * (bar_w - seg)
                app.draw_rect(sx0, bar_y0, sx0 + seg, bar_y1, [0.20, 0.50, 0.90, 1.0])
    y = y0 + pad
    for line in heading_lines:
        app.draw_text(line, int(bar_x0), int(y), 0.34, [0.08, 0.09, 0.11, 1.0])
        y += 22
    y = (bar_y1 + 16) if bar else y + 12
    for line in detail_lines:
        app.draw_text(line, int(bar_x0), int(y), 0.28, [0.30, 0.33, 0.40, 1.0])
        y += 18
    pct = f" ({fraction * 100:.0f}%)" if (bar and fraction is not None) else ""
    app.window.set_window_title(f"{title}  |  {heading}{pct}")
    app.swap_buffer()
    app.set_background_color(0.95, 0.95, 0.95)    # TinyOpenGL3App's own, for --raster


def splash(app, frames=4):
    """The window white with STARTUP at once (else it stays black, as if the demo had hung), until the loading
    screens. A few frames: the window may not be mapped (or its first buffers shown) at the first swap, and the
    first frame is cleared to the previous background color (both buffers become white)."""
    app.set_background_color(1.0, 1.0, 1.0)    # swap_buffer clears the next frame to it
    size = 0.6
    for _ in range(frames):
        w, h = app.window.get_width(), app.window.get_height()
        x = max(12, int((w - len(STARTUP) * CHAR_WIDTH * size) * 0.5))    # about centered
        app.draw_text(STARTUP, x, h // 2, size, [0.1, 0.1, 0.1, 1.0])
        app.swap_buffer()
    app.set_background_color(0.95, 0.95, 0.95)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("model", nargs="?", choices=list(MODELS), help="the first model shown (default cornell2026)")
    parser.add_argument("--variant", help="cornell: another of the zip's OBJ files, such as CornellBox-Original")
    parser.add_argument("--camera", choices=CORNELL_VIEWS, default="front",
                        help="cornell2026: choose a camera from the glTF")
    parser.add_argument("--compare", action="store_true",
                        help="compare a headless 1920x1080 cornell2026 render with the author's PNG")
    parser.add_argument("--no-taa", action="store_true", help="disable temporal AA and camera jitter (Y)")
    parser.add_argument("--environment-rotation", type=float, default=0, help="rotate the HDR sky in degrees")
    parser.add_argument("--sky-scale", type=float, default=1, help="scale the sky's radiance")
    parser.add_argument("--width", type=int)
    parser.add_argument("--height", type=int)
    parser.add_argument("--headless", type=int, default=0, metavar="FRAMES",
                        help="render FRAMES on CUDA without a window or GL, print the time per frame, then exit")
    parser.add_argument("--egl-device", type=int, default=0, help="EGL device for --headless --raster only")
    parser.add_argument("--cuda-device", type=int, default=None,
                        help="CUDA device index (default: in a window, the GPU that displays it, else 0)")
    parser.add_argument("--second-gpu", type=int, default=None, metavar="CUDA_DEVICE",
                        help="a second CUDA device that traces part of each frame (-1: none; default: in a window, "
                             "the other of devices 0 and 1, if there is one)")
    parser.add_argument("--save", default="", help="with --headless, save the last frame to this PNG")
    parser.add_argument("--raster", action="store_true", help="rasterize instead (to compare)")
    parser.add_argument("--vertex-mb", type=int, default=512,
                        help="the renderer's vertex buffer, in MB, for all the scenes loaded (bistro takes about 110); "
                             "above 512 MB the driver may keep it where CUDA maps it slowly, every frame")
    # without --vsync, it draws as fast as it traces: vsync is turned off (the driver's own default is often on)
    vsync = parser.add_mutually_exclusive_group()
    vsync.add_argument("--vsync", dest="vsync", action="store_true", default=False,
                       help="synchronize to the display, at its refresh rate (such as 60 FPS); without it, as fast "
                            "as it traces")
    vsync.add_argument("--no-vsync", dest="vsync", action="store_false", help=argparse.SUPPRESS)  # the default
    parser.add_argument("--idle", type=float, default=60.0, metavar="SECONDS",
                        help="pause tracing when the view stays unchanged for this many seconds in a window "
                             "(default %(default)g). Use 0 to keep tracing continuously.")
    parser.add_argument("--scale", type=float,
                        help="the fraction of the window's resolution traced, upscaled over time to the window's "
                             "(default 0.5, or 1 with --compare)")
    parser.add_argument("--list", action="store_true", help="list the models and their credits")
    args = parser.parse_args()
    if args.model is None:
        args.model = "cornell" if args.variant else "cornell2026"
    if args.scale is None:
        args.scale = 1.0 if args.compare else 0.5
    size = (1280, 720) if args.model in ("atrium", "hotel", "chess", "holiday") else (1024, 768)
    if args.model == "cornell2026":
        size = (1920, 1080)
    if args.width is None:
        args.width = size[0]
    if args.height is None:
        args.height = size[1]
    if args.compare and (args.model != "cornell2026" or args.headless <= 0 or args.raster
                         or (args.width, args.height) != (1920, 1080)):
        parser.error("--compare requires cornell2026 --headless FRAMES at 1920x1080 with path tracing")
    if args.list:
        for name, model in MODELS.items():
            where = model.get("url", "built in")
            if "path" in model:
                where = f"{ARCHIVE}/{model['path']}/{model['zip']}"
            print(f"{name:16} {where}\n                 {model['credit']}")
        return

    cuda_only = args.headless > 0 and not args.raster
    if args.headless < 0:
        parser.error("--headless expects a positive frame count")
    if cuda_only:
        import pytinypathtracer as p
    else:
        import pytinyopengl3 as p
    try:
        import pytinyopengl3_nvrtc
    except ImportError:
        pytinyopengl3_nvrtc = None

    def ensure_kernels(on_progress=None):
        # the path tracer's kernels: the wheels ship them compiled for the GPU; else a PyPI release's cubin of them
        # (if one has this build's kernels), else NVRTC compiles them (if it is missing, offer to pip install it)
        if pytinyopengl3_nvrtc and not pytinyopengl3_nvrtc.ensure(cuda_device=args.cuda_device, backend=p,
                                                                  on_progress=on_progress):
            raise SystemExit("The path tracer needs NVRTC to compile its kernels (--raster rasterizes instead).")

    if args.headless and args.cuda_device is None:
        args.cuda_device = 0
    if not args.raster and args.headless:
        ensure_kernels()
    title = "TinyPathTracer"
    if cuda_only:
        app = p.TinyHeadlessApp(args.width, args.height, args.cuda_device)
    elif args.headless:
        app = p.TinyOpenGL3App(title, args.width, args.height, True, 2, args.egl_device,
                               maxShapeCapacityInBytes=args.vertex_mb << 20)
    else:
        app = p.TinyOpenGL3App(title, args.width, args.height, maxShapeCapacityInBytes=args.vertex_mb << 20)
        if not app.set_vsync(args.vsync):
            print(f"could not turn vsync {'on' if args.vsync else 'off'} (the driver's setting applies)")
        splash(app)
        # Trace on the GPU that displays the window: from another, every frame goes through it (5 FPS instead of
        # 170 in the Cornell box, from an RTX 3090 Ti to the 3090 that displays the window)
        display = p.cuda_gl_devices() if hasattr(p, "cuda_gl_devices") else []
        if args.cuda_device is None:
            args.cuda_device = display[0] if display else 0
            if display:
                print(f"tracing on CUDA device {args.cuda_device}, which displays the window")
        elif display and args.cuda_device not in display and not args.raster:
            print(f"warning: CUDA device {args.cuda_device} does not display the window (CUDA device "
                  f"{display[0]} does): each frame goes through it, which is much slower. --cuda-device "
                  f"{display[0]} traces there (the default).", flush=True)
    on_progress = None
    banner = dict(text=STARTUP)     # over the loading screens until the first frame
    if not args.headless:
        on_progress = lambda heading, detail="", frac=None: draw_progress(app, title, heading, detail, frac,
                                                                          banner["text"])
        if not args.raster:
            ensure_kernels(on_progress)
    if not args.raster and not cuda_only:
        app.renderer.enable_path_tracer(True, args.cuda_device)
    viewer = Viewer(p, app, args.variant, args.camera, on_progress=on_progress)
    viewer.show(args.model)
    tracer = app.renderer.path_tracer
    second = args.second_gpu
    if second is None:
        second = 1 - args.cuda_device if (not args.headless and args.cuda_device in (0, 1)) else -1
    tracer.second_device = second  # tried at the first frame; one GPU if it is not there
    tracer.scale = args.scale
    tracer.taa = not args.no_taa
    tracer.environment_rotation = args.environment_rotation
    tracer.sky_scale = args.sky_scale

    def frame():
        app.renderer.update_camera(1)
        aspect = (args.width / args.height if cuda_only else
                  app.window.get_width() / max(1, app.window.get_height()))
        near = viewer.camera["distance"] * 0.01
        app.renderer.projection_matrix = perspective(viewer.camera["fov"], aspect, near, near * 1e4)
        app.renderer.render_scene()
        if not args.raster and not app.renderer.path_tracing:
            raise SystemExit(f"path tracing failed: {tracer.last_error}")

    def save(path, pixels=None):
        from PIL import Image
        if args.raster:
            import numpy as np
            px = np.asarray(p.ReadPixelBuffer(app).rgba, np.uint8)    # the framebuffer, bottom row first
            h = app.window.get_height()
            Image.fromarray(px.reshape(h, -1, 4)[::-1, :, :3]).save(path)
        else:
            if pixels is None:
                pixels = tracer.read_pixels()[..., :3]
            Image.fromarray(pixels).save(path)
        print(f"saved {path}")

    if args.headless:
        finish = tracer.synchronize if cuda_only else p.gl_finish
        t0, n0 = None, 0
        for i in range(args.headless):
            if i == min(16, args.headless - 1):
                finish()
                t0, n0 = time.perf_counter(), i
            frame()
            if args.raster and i == args.headless - 1 and args.save:
                save(args.save)
            if not cuda_only:
                app.swap_buffer()
        finish()
        if t0 is not None and args.headless > n0 and not args.raster:
            print(f"{(time.perf_counter() - t0) / (args.headless - n0) * 1000:.2f} ms/frame at "
                  f"{tracer.width}x{tracer.height}, traced at {tracer.trace_width}x{tracer.trace_height}")
        if cuda_only and (args.save or args.compare):
            pixels = tracer.read_pixels()[..., :3]
            if args.save:
                save(args.save, pixels)
            if args.compare:
                compare_cornell(args.camera, pixels)
        return

    names = list(MODELS)
    fly = FlyCamera(p, app)
    fly.reset(viewer.camera)
    state = dict(save=False, switch=None, input=False, changed=False)
    window = app.window
    previous = dict(key=window.get_keyboard_callback(), button=window.get_mouse_button_callback(),
                    move=window.get_mouse_move_callback(), wheel=window.get_wheel_callback())

    def on_key(key, down):
        state["input"] = state["changed"] = True     # (keys fly, switch scenes, change settings)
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
            elif ch in MODEL_KEYS:
                state["switch"] = MODEL_KEYS[ch]
            elif ch == "v":
                tracer.denoise = not tracer.denoise
            elif ch == "y":
                tracer.taa = not tracer.taa
            elif ch == "f" and viewer.name == "cornell2026":
                next_view = (CORNELL_VIEWS.index(viewer.cornell_view) + 1) % len(CORNELL_VIEWS)
                viewer.cornell_view = CORNELL_VIEWS[next_view]
                viewer.reset_camera()
                fly.reset(viewer.camera)
                tracer.reset()
                print(f"Cornell 2026 camera: {viewer.cornell_view}", flush=True)
            elif ch == "t":
                tracer.scale = {0.5: 0.75, 0.75: 1.0}.get(tracer.scale, 0.5)
            elif ch == "g":
                tracer.second_device = -1 if tracer.second_device >= 0 else (second if second >= 0 else
                                                                            1 - args.cuda_device)
            elif ch == "-":
                tracer.exposure = tracer.exposure / 1.25
            elif ch == "=":
                tracer.exposure = tracer.exposure * 1.25
            elif ch == "r":
                fly.reset(viewer.camera)
            elif ch == "c":
                print(f"{viewer.name}: {fly.entry(viewer.offset(viewer.name), viewer.camera['fov'])}", flush=True)
            elif ch == "p":
                state["save"] = True

    def noted(callback):
        """callback, noting that there was input (it wakes the idle loop, below)."""
        def call(*args):
            state["input"] = True
            return callback(*args)
        return call

    def on_move(x, y):
        # (moving the mouse draws a frame only when it changes something: a drag turns or pans, or the panel)
        if fly.drag is not None or (panel is not None and panel.want_capture_mouse):
            state["input"] = True
        fly.mouse_move(x, y)

    panel = None
    window.set_keyboard_callback(on_key)
    window.set_mouse_button_callback(noted(fly.button))
    window.set_mouse_move_callback(on_move)
    window.set_wheel_callback(lambda dx, dy: None)    # (the wheel does nothing here)
    # the panel (H): settings, scenes, help; in front of the callbacks above (the mouse over it is not the camera's)
    panel = p.TinyPathTracerPanel(app) if hasattr(p, "TinyPathTracerPanel") else None
    if panel:
        panel.set_help(HELP)
        # The panel keeps its key (H) from on_key, so a key is noted here, in front of the panel's callback: H
        # shows the panel even while idling (below), which stops while the panel shows.
        window.set_keyboard_callback(noted(window.get_keyboard_callback()))
    hint = "  |  'H'elp" if panel else ""      # (at the end of the title)
    window.set_window_title(title + hint)
    print(__doc__.split("Controls: ")[1].split("\n\n")[0])
    if not args.raster and hasattr(p, "path_tracer_compile_message"):
        # The first frame loads the kernels, or compiles them with NVRTC (about a minute, the first time): the
        # path tracer prints that it does, and it shows here too, in a frame drawn twice (both buffers).
        devices = [args.cuda_device]
        if second >= 0 and p.path_tracer_cubin_names(second) != p.path_tracer_cubin_names(args.cuda_device):
            devices.append(second)      # (another architecture, which compiles its own)
        lines = [line for line in map(p.path_tracer_compile_message, devices) if line]
        if lines:
            for _ in range(2):
                draw_progress(app, title, "Compiling the path tracer's kernels", "\n".join(lines), None,
                              banner["text"], bar=False)
    fps_t, fps_frames = time.perf_counter(), 0
    # Idling (--idle): once the view (the camera, the scene, the window's size; a key or the settings panel) has not
    # changed for --idle seconds, nothing is traced: the loop handles the window's events and sleeps between them,
    # keeping the last image, until there is input (which draws a frame: the camera may move). Not while the panel
    # shows: it traces on, every frame (ImGui needs frames to handle the mouse).
    idle = dict(view=None, since=time.perf_counter(), drawn=False)
    try:
        while not app.window.requested_exit():
            now = time.perf_counter()
            view = (tuple(fly.eye), fly.yaw, fly.pitch, viewer.name, window.get_width(), window.get_height())
            if panel and state["input"] and (panel.want_capture_mouse or panel.want_capture_keyboard):
                state["changed"] = True     # (the panel's settings)
            if view != idle["view"] or state["changed"]:
                idle["view"], idle["since"], state["changed"] = view, now, False
            resting = args.idle > 0 and now - idle["since"] >= args.idle and not (panel and panel.visible)
            if resting and idle["drawn"] and not state["input"]:
                window.pump_messages()
                time.sleep(1 / 60)
                fps_t, fps_frames = time.perf_counter(), 0     # (the frame rate counts from when it draws again)
                continue
            state["input"] = False
            if resting and not idle["drawn"]:
                window.set_window_title(f"{title}  |  idle{hint}")
            idle["drawn"] = resting
            if panel:
                k = panel.take_choice()
                if k >= 0:
                    state["switch"] = names[k]
            name, state["switch"] = state["switch"], None
            if name and name != viewer.name:
                if on_progress:
                    on_progress(f"Loading {name}",
                                "" if downloaded(name) else "Preparing download...", None)
                else:
                    message(app, f"loading {name}{'' if downloaded(name) else ' (downloading it first)'} ...")
                    app.swap_buffer()
                viewer.show(name)
                fly.reset(viewer.camera)
                window.set_window_title(title + hint)
            fly.update()
            frame()
            banner["text"] = ""     # (started)
            if state["save"]:
                state["save"] = False
                save(os.path.abspath(f"{viewer.name}_{int(time.time())}.png"))
            if panel:
                camera = f" / {viewer.cornell_view}" if viewer.name == "cornell2026" else ""
                panel.set_status(f"scene: {viewer.name}{camera}")
                panel.set_choices("scenes", [f"{MODEL_SHORTCUTS.get(n, ' ')}  {n}" + ("" if n in viewer.loaded or downloaded(n)
                                                                      else "   (downloads)")
                                             for k, n in enumerate(names)], names.index(viewer.name))
                panel.draw()
            app.swap_buffer()
            fps_frames += 1
            now = time.perf_counter()
            if now - fps_t >= 1.0 and not idle["drawn"]:
                fps = fps_frames / (now - fps_t)
                gpus = f"{tracer.gpu_count} GPU{'s' if tracer.gpu_count > 1 else ''}"
                window.set_window_title(f"{title}  |  {fps:.0f} FPS  |  {gpus}{hint}")
                fps_t, fps_frames = now, 0
    finally:
        if panel:
            panel.close()
        window.set_keyboard_callback(previous["key"])
        window.set_mouse_button_callback(previous["button"])
        window.set_mouse_move_callback(previous["move"])
        window.set_wheel_callback(previous["wheel"])


if __name__ == "__main__":
    sys.exit(main())
