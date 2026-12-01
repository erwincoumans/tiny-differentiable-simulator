"""Tiled path tracing: one scene in many tiles, each through a camera of its own, path traced in one pass.

    python -m pytinydiffsim_examples.pathtracer_tiled              # the Bistro in 4 x 4 tiles
    python pathtracer_tiled.py sponza --tiles 6x4
    python pathtracer_tiled.py --headless 64 --egl-device 1 --save tiles.png

The tiles are pytinyopengl3's TinyViewportTile, as render_scene_tiled() rasterizes them (and
OpenGLUrdfVisualizer.render_tiled(), as reinforcement learning uses them): a rectangle of the window, a view
and a projection matrix each, and the instances the tile shows (visual_instances; none listed: all of them,
here). With the path tracer on, render_scene_tiled() traces them: one BVH for all tiles, whose rays skip the
instances their tile does not show. Only the tiles in view are traced.

The tiles move as Metamorphysics' tiled viewers do (mechanical_clock --world-times, yam_tiles): the wheel zooms
about the pointer (with inertia), a middle-drag pans, a click glides into a tile, F (or Home) shows them all.
The tile under the mouse flies: W / S / A / D / Q / E move it (Shift: faster), a left-drag turns it, a
right-drag pans it; R puts it back. T: path tracer or rasterizer; H: the settings panel; Esc: quit. The models
are the demo's (pathtracer_demo.py), downloaded on first use.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pathtracer_demo as demo  # noqa: E402  (the models, their cameras, the fly camera)

COAST, GLIDE = 0.15, 0.25   # s: the zoom's and the pan's time constant to rest; the glide into a clicked tile
CLICK_PX = 5                # a press that moves less is a click


class TileNavigation:
    """The view of the tiles (Metamorphysics' mechanical_clock_tiles.TileNavigation): its top left corner (x, y, in
    tiles) and the tiles across the window (k); the wheel zooms about the pointer with inertia (exact exponential
    decay: the same travel at any frame rate), a drag pans, a click glides into a tile."""

    def __init__(self, columns, rows, count, aspect, size):
        self.columns, self.rows, self.count, self.aspect = columns, rows, count, aspect
        self.size = size        # the window's, in pixels
        self.anchor = (0.5, 0.5)
        self.dragging = False
        self.fit()

    def ky(self, k=None):
        """The tiles down the window, for k across."""
        return (self.k if k is None else k) * self.size[1] / max(1, self.size[0]) * self.aspect

    def fit(self):
        self.k = max(self.columns, self.rows / self.ky(1)) * 1.08
        self.x, self.y = self.columns / 2 - self.k / 2, self.rows / 2 - self.ky() / 2
        self.vz = 0.0
        self.target = None

    def focus(self, index):
        self.target = (index % self.columns + 0.5, index // self.columns + 0.5, max(1.0, 1 / self.ky(1)) * 1.04)
        self.vz = 0.0

    def tile_at(self, fx, fy):
        """The tile at fx, fy (fractions of the window), or None."""
        col, row = math.floor(self.x + fx * self.k), math.floor(self.y + fy * self.ky())
        index = row * self.columns + col
        return index if 0 <= col < self.columns and 0 <= row < self.rows and index < self.count else None

    def zoom(self, dy, fx, fy):
        self.anchor = (fx, fy)
        self.vz -= math.copysign(math.log(1.25) / COAST, dy)
        self.target = None

    def pan(self, dx, dy):
        self.x -= dx / self.size[0] * self.k
        self.y -= dy / self.size[1] * self.ky()
        self.target = None

    def move(self, dt):
        if self.target is not None:
            tx, ty, tk = self.target
            a = 1 - math.exp(-dt / GLIDE)
            cx, cy = self.x + self.k / 2, self.y + self.ky() / 2
            k = math.exp(math.log(self.k) + (math.log(tk) - math.log(self.k)) * a)
            cx, cy = cx + (tx - cx) * a, cy + (ty - cy) * a
            if abs(math.log(k / tk)) < 1e-3 and math.hypot(cx - tx, cy - ty) < 1e-3:
                k, cx, cy, self.target = tk, tx, ty, None
            self.k = k
            self.x, self.y = cx - k / 2, cy - self.ky() / 2
            return
        if self.vz:
            decay = math.exp(-dt / COAST)
            k = min(max(self.k * math.exp(self.vz * COAST * (1 - decay)), 0.35), max(self.columns, self.rows) * 2)
            ax, ay = self.anchor
            gx, gy = self.x + ax * self.k, self.y + ay * self.ky()
            self.x, self.y = gx - ax * k, gy - ay * self.ky(k)
            self.k, self.vz = k, self.vz * decay
            if abs(self.vz) < 1e-3:
                self.vz = 0.0
        cx = min(max(self.x + self.k / 2, 0), self.columns)
        cy = min(max(self.y + self.ky() / 2, 0), self.rows)
        self.x, self.y = cx - self.k / 2, cy - self.ky() / 2

    def rect(self, index):
        """Tile index's card in pixels (x, y from the top left, width, height), inset from its cell of the grid."""
        width = self.size[0]
        tw = width / self.k
        th = tw / self.aspect
        col, row = index % self.columns, index // self.columns
        x, y = (col - self.x) * tw, (row - self.y) * th
        inset = min(max(tw * 0.02, 1.0), 8.0)
        return x + inset, y + inset, max(1.0, tw - 2 * inset), max(1.0, th - 2 * inset)


class TileCamera(demo.FlyCamera):
    """The demo's fly camera for one tile: it keeps a view matrix instead of setting the renderer's camera."""

    def apply(self):
        cam = self.p.TinyCamera()
        cam.set_camera_up_axis(1)
        f = self.forward()
        cam.set_camera_target_position(*[e + c * self.scale for e, c in zip(self.eye, f)])
        cam.set_camera_distance(self.scale)
        cam.set_camera_yaw(self.yaw)
        cam.set_camera_pitch(self.pitch)
        self.view = cam.get_camera_view_matrix()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("model", nargs="?", choices=list(demo.MODELS), default="bistro")
    parser.add_argument("--tiles", default="4x4", help="columns x rows")
    parser.add_argument("--tile-aspect", type=float, default=16 / 9, help="a tile's width / height")
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--height", type=int, default=900)
    parser.add_argument("--headless", type=int, default=0, metavar="FRAMES",
                        help="no window (EGL): render FRAMES frames, print the time per frame, then exit")
    parser.add_argument("--egl-device", type=int, default=0, help="with --headless, the EGL device (GPU)")
    parser.add_argument("--cuda-device", type=int, default=0, help="the CUDA device: the window's GPU")
    parser.add_argument("--save", default="", help="with --headless, save the last frame to this PNG")
    args = parser.parse_args()
    cols, rows = (max(1, int(v)) for v in args.tiles.lower().split("x"))
    n = cols * rows

    import pytinyopengl3 as p
    try:
        import pytinyopengl3_nvrtc
        pytinyopengl3_nvrtc.ensure()
    except ImportError:
        pass
    title = "Tiled path tracing"
    if args.headless:
        app = p.TinyOpenGL3App(title, args.width, args.height, True, 2, args.egl_device,
                               maxShapeCapacityInBytes=512 << 20)
    else:
        app = p.TinyOpenGL3App(title, args.width, args.height, maxShapeCapacityInBytes=512 << 20)
        demo.splash(app, "Please wait a little while loading assets")
    app.set_background_color(0.11, 0.12, 0.14)     # (between the tiles' cards)
    app.renderer.enable_path_tracer(True, args.cuda_device)
    viewer = demo.Viewer(p, app)
    viewer.show(args.model)
    home = dict(viewer.camera)

    # each tile's camera: the model's, turned a little more for each tile
    def home_of(k):
        spread = 9.0 * (k - (n - 1) / 2)
        return dict(home, yaw=home["yaw"] + spread, pitch=home["pitch"] - 3.0 * ((k // cols) - (rows - 1) / 2))

    cams = []
    for k in range(n):
        c = TileCamera(p, app)
        c.reset(home_of(k))
        cams.append(c)
    tiles = [p.TinyViewportTile() for _ in range(n)]
    for t in tiles:
        t.visual_instances = []     # all of the scene in every tile
    nav = TileNavigation(cols, rows, n, args.tile_aspect, (max(1, app.window.get_width()), max(1, app.window.get_height())))
    clock = dict(last=time.perf_counter())

    def frame():
        """The tiles in view, traced (render_scene_tiled): their cards' rectangles (OpenGL's: from the bottom
        left), cameras and projections; the ones out of view are not traced."""
        w, h = app.window.get_width(), app.window.get_height()
        nav.size = (max(1, w), max(1, h))
        now = time.perf_counter()
        nav.move(min(now - clock["last"], 0.05))
        clock["last"] = now
        near = home["distance"] * 0.01
        shown = []
        for k, (c, t) in enumerate(zip(cams, tiles)):
            x, y, tw, th = nav.rect(k)
            if x >= w or y >= h or x + tw <= 0 or y + th <= 0:
                continue
            c.update()
            t.view_matrix = c.view
            x0, y0, x1, y1 = round(x), round(y), round(x + tw), round(y + th)
            t.viewport_dims = [x0, h - y1, max(1, x1 - x0), max(1, y1 - y0)]
            t.projection_matrix = list(demo.perspective(home["fov"], tw / th, near, near * 1e4))
            shown.append(t)
        if shown:
            app.renderer.render_scene_tiled(shown, p.DEFAULT_RENDERMODE)
        return w, h

    if args.headless:
        from OpenGL import GL
        t0 = None
        for i in range(args.headless):
            if i == min(16, args.headless - 1):
                GL.glFinish()
                t0, n0 = time.perf_counter(), i
            frame()
            if i == args.headless - 1 and args.save:
                import numpy as np
                from PIL import Image
                w, h = app.window.get_width(), app.window.get_height()
                px = np.frombuffer(GL.glReadPixels(0, 0, w, h, GL.GL_RGBA, GL.GL_UNSIGNED_BYTE), np.uint8)
                Image.fromarray(px.reshape(h, w, 4)[::-1, :, :3]).save(args.save)
                print(f"saved {args.save}")
            app.swap_buffer()
        GL.glFinish()
        if t0 is not None and args.headless > n0:
            print(f"{(time.perf_counter() - t0) / (args.headless - n0) * 1000:.2f} ms/frame, {n} tiles")
        return 0

    # The tile under the mouse gets the keys, a left-drag (turn: from CLICK_PX on, so that a click turns
    # nothing) and a right-drag (pan); a left click glides into it, a middle-drag pans the tiles, the wheel zooms
    # them. A drag stays with what it started on.
    state = dict(mouse=(0.0, 0.0), gesture=None)

    def fraction(x, y):
        return x / max(1, nav.size[0]), y / max(1, nav.size[1])

    def tile_under(x, y):
        return nav.tile_at(*fraction(x, y))

    def focused():
        g = state["gesture"]
        if g and g["tile"] is not None and g["camera"]:
            return g["tile"]
        return tile_under(*state["mouse"])

    window = app.window
    previous = dict(key=window.get_keyboard_callback(), button=window.get_mouse_button_callback(),
                    move=window.get_mouse_move_callback(), wheel=window.get_wheel_callback())

    def on_key(key, down):
        k = focused()
        if 0 < key < 128 and k is not None:
            cams[k].key(chr(key).lower(), down)
        if key == 27 and down:
            previous["key"](key, down)    # Esc: pytinyopengl3 closes the window
        if down and (key == p.TINY_KEY_HOME or (0 < key < 128 and chr(key).lower() == "f")):
            nav.fit()
        elif down and 0 < key < 128:
            ch = chr(key).lower()
            if ch == "r" and k is not None:
                cams[k].reset(home_of(k))
            elif ch == "t":
                app.renderer.enable_path_tracer(not app.renderer.path_tracing, args.cuda_device)

    def on_button(button, down, x, y):
        state["mouse"] = (x, y)
        if down:
            k = tile_under(x, y)
            camera = k is not None and button in (0, 2)     # left: turn, right: pan (the tile's camera); middle: tiles
            state["gesture"] = dict(button=button, press=(x, y), moved=0.0, tile=k, camera=camera, started=False)
            if camera and button == 2:
                cams[k].button(2, True, x, y)
                state["gesture"]["started"] = True
            nav.dragging = button == 1
            nav.vz = 0.0
            nav.target = None
            return
        g = state["gesture"]
        if not g or g["button"] != button:
            return
        if g["started"]:
            cams[g["tile"]].button(g["button"], False, x, y)
        elif button == 0 and g["moved"] < CLICK_PX:     # a click: glide into the tile
            k = tile_under(x, y)
            if k is not None:
                nav.focus(k)
        state["gesture"] = None
        nav.dragging = False

    def on_move(x, y):
        last = state["mouse"]
        state["mouse"] = (x, y)
        g = state["gesture"]
        if not g:
            return
        g["moved"] = max(g["moved"], math.hypot(x - g["press"][0], y - g["press"][1]))
        if g["camera"]:
            if not g["started"] and g["moved"] >= CLICK_PX:     # a drag after all: the tile's camera turns from here
                cams[g["tile"]].button(0, True, x, y)
                g["started"] = True
            if g["started"]:
                cams[g["tile"]].mouse_move(x, y)
        elif g["button"] == 1:
            nav.pan(x - last[0], y - last[1])

    def on_wheel(dx, dy):
        if dy:
            nav.zoom(dy, *fraction(*state["mouse"]))

    window.set_keyboard_callback(on_key)
    window.set_mouse_move_callback(on_move)
    window.set_mouse_button_callback(on_button)
    window.set_wheel_callback(on_wheel)
    panel = p.TinyPathTracerPanel(app) if hasattr(p, "TinyPathTracerPanel") else None
    if panel:
        panel.set_help("## The tiles\nwheel\tzoom about the pointer\nmiddle-drag\tpan\nclick\tglide into a tile\n"
                       "F, Home\tall of them\n\n"
                       "## The tile under the mouse\nW / S\tforward, back\nA / D\tleft, right\nQ / E\tdown, up\n"
                       "Shift\tfaster\nleft-drag\tturn\nright-drag\tpan\nR\tits camera back\n\n"
                       "## All\nT\tpath tracer or rasterizer\nH\tthis panel\nEsc\tquit\n\n"
                       f"{n} tiles, each its own camera; the ones in view are path traced in one pass "
                       "(render_scene_tiled).")

    def outline(k, h):
        """A 2-pixel frame around tile k (the one the mouse flies)."""
        from OpenGL import GL
        x, y, tw, th = nav.rect(k)
        x0, y0, x1, y1 = round(x), round(y), round(x + tw), round(y + th)
        GL.glEnable(GL.GL_SCISSOR_TEST)
        for r in ((x0, h - y1, x1 - x0, 2), (x0, h - y0 - 2, x1 - x0, 2), (x0, h - y1, 2, y1 - y0),
                  (x1 - 2, h - y1, 2, y1 - y0)):
            GL.glScissor(*r)
            GL.glClearBufferfv(GL.GL_COLOR, 0, (1.0, 0.8, 0.3, 1.0))
        GL.glDisable(GL.GL_SCISSOR_TEST)

    fps_t, fps_frames = time.perf_counter(), 0
    try:
        while not window.requested_exit():
            w, h = frame()
            k = focused()
            if k is not None:
                outline(k, h)
            if panel:
                panel.set_status(f"{args.model}: {n} tiles" + (f", the mouse's: {k + 1}" if k is not None else ""))
                panel.draw()
            app.swap_buffer()
            fps_frames += 1
            now = time.perf_counter()
            if now - fps_t >= 1.0:
                mode = "path traced" if app.renderer.path_tracing else "rasterized"
                window.set_window_title(f"{title}  |  {fps_frames / (now - fps_t):.0f} FPS  |  {n} tiles, {mode}"
                                        "  |  wheel: zoom, middle-drag: pan, click: into a tile  |  H: settings, help")
                fps_t, fps_frames = now, 0
    finally:
        if panel:
            panel.close()
        window.set_keyboard_callback(previous["key"])
        window.set_mouse_button_callback(previous["button"])
        window.set_mouse_move_callback(previous["move"])
        window.set_wheel_callback(previous["wheel"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
