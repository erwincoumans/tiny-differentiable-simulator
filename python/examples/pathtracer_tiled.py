"""Tiled path tracing: one scene in a grid of tiles, each through a camera of its own, path traced in one pass.

    python -m pytinydiffsim_examples.pathtracer_tiled              # the Bistro in 3 x 3 tiles
    python pathtracer_tiled.py sponza --tiles 4x3
    python pathtracer_tiled.py --headless 64 --egl-device 1 --save tiles.png

The tiles are pytinyopengl3's TinyViewportTile, as render_scene_tiled() rasterizes them (and
OpenGLUrdfVisualizer.render_tiled(), as reinforcement learning uses them): a rectangle of the window, a view
and a projection matrix each, and the instances the tile shows (visual_instances; none listed: all of them,
here). With the path tracer on, render_scene_tiled() traces them: one BVH for all tiles, whose rays skip the
instances their tile does not show.

The tile under the mouse flies: W / S / A / D / Q / E move it (Shift: faster), a left-drag turns it, a
right-drag pans it, the wheel moves it along its view; R puts it back. T: path tracer or rasterizer; H: the
settings panel; Esc: quit. The models are the demo's (pathtracer_demo.py), downloaded on first use.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pathtracer_demo as demo  # noqa: E402  (the models, their cameras, the fly camera)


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
    parser.add_argument("--tiles", default="3x3", help="columns x rows")
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--height", type=int, default=900)
    parser.add_argument("--headless", type=int, default=0, metavar="FRAMES",
                        help="no window (EGL): render FRAMES frames, print the time per frame, then exit")
    parser.add_argument("--egl-device", type=int, default=0, help="with --headless, the EGL device (GPU)")
    parser.add_argument("--cuda-device", type=int, default=0, help="the CUDA device: the window's GPU")
    parser.add_argument("--save", default="", help="with --headless, save the last frame to this PNG")
    args = parser.parse_args()
    cols, rows = (max(1, int(v)) for v in args.tiles.lower().split("x"))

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
    app.renderer.enable_path_tracer(True, args.cuda_device)
    viewer = demo.Viewer(p, app)
    viewer.show(args.model)
    home = dict(viewer.camera)
    n = cols * rows

    # each tile's camera: the model's, turned a little more for each tile
    def home_of(k):
        spread = 12.0 * (k - (n - 1) / 2)
        return dict(home, yaw=home["yaw"] + spread, pitch=home["pitch"] - 3.0 * ((k // cols) - (rows - 1) / 2))

    cams = []
    for k in range(n):
        c = TileCamera(p, app)
        c.reset(home_of(k))
        cams.append(c)

    tiles = [p.TinyViewportTile() for _ in range(n)]
    for t in tiles:
        t.visual_instances = []     # all of the scene in every tile

    def layout():
        """The tiles' rectangles (OpenGL's: from the bottom left) and projections for the window's size."""
        w, h = app.window.get_width(), app.window.get_height()
        tw, th = w // cols, h // rows
        near = home["distance"] * 0.01
        for k, t in enumerate(tiles):
            col, row = k % cols, k // cols
            t.viewport_dims = [col * tw, h - (row + 1) * th, tw, th]
            t.projection_matrix = list(demo.perspective(home["fov"], tw / max(1, th), near, near * 1e4))
        return w, h, tw, th

    def frame():
        for c, t in zip(cams, tiles):
            c.update()
            t.view_matrix = c.view
        layout()
        app.renderer.render_scene_tiled(tiles, p.DEFAULT_RENDERMODE)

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

    # the tile under the mouse gets the keys and the mouse (a drag stays with the tile it started in)
    state = dict(focus=0, drag=None, mouse=(0.0, 0.0))

    def tile_at(x, y):
        w, h = app.window.get_width(), app.window.get_height()
        col = min(cols - 1, max(0, int(x * cols / max(1, w))))
        row = min(rows - 1, max(0, int(y * rows / max(1, h))))
        return row * cols + col

    window = app.window
    previous = dict(key=window.get_keyboard_callback(), button=window.get_mouse_button_callback(),
                    move=window.get_mouse_move_callback(), wheel=window.get_wheel_callback())

    def on_key(key, down):
        cam = cams[state["focus"]]
        if 0 < key < 128:
            cam.key(chr(key).lower(), down)
        if key == 27 and down:
            previous["key"](key, down)    # Esc: pytinyopengl3 closes the window
        if down and 0 < key < 128:
            ch = chr(key).lower()
            if ch == "r":
                cam.reset(home_of(state["focus"]))
            elif ch == "t":
                app.renderer.enable_path_tracer(not app.renderer.path_tracing, args.cuda_device)

    def on_move(x, y):
        state["mouse"] = (x, y)
        if state["drag"] is None:
            state["focus"] = tile_at(x, y)
        cams[state["focus"]].mouse_move(x, y)

    def on_button(button, down, x, y):
        if down:
            state["focus"] = state["drag"] = tile_at(x, y)
        cams[state["focus"]].button(button, down, x, y)
        if not down:
            state["drag"] = None

    def on_wheel(dx, dy):
        cams[state["focus"]].wheel(dx, dy)

    window.set_keyboard_callback(on_key)
    window.set_mouse_move_callback(on_move)
    window.set_mouse_button_callback(on_button)
    window.set_wheel_callback(on_wheel)
    panel = p.TinyPathTracerPanel(app) if hasattr(p, "TinyPathTracerPanel") else None
    if panel:
        panel.set_help("## The tile under the mouse\nW / S\tforward, back\nA / D\tleft, right\nQ / E\tdown, up\n"
                       "Shift\tfaster\nleft-drag\tturn\nright-drag\tpan\nwheel\tforward, back\nR\tits camera back\n\n"
                       "## All\nT\tpath tracer or rasterizer\nH\tthis panel\nEsc\tquit\n\n"
                       f"{n} tiles, each its own camera, path traced in one pass (render_scene_tiled).")

    def outline(k, w, h, tw, th):
        """A 2-pixel frame around tile k (the one the mouse flies)."""
        from OpenGL import GL
        col, row = k % cols, k // cols
        x, y = col * tw, h - (row + 1) * th
        GL.glEnable(GL.GL_SCISSOR_TEST)
        for r in ((x, y, tw, 2), (x, y + th - 2, tw, 2), (x, y, 2, th), (x + tw - 2, y, 2, th)):
            GL.glScissor(*r)
            GL.glClearBufferfv(GL.GL_COLOR, 0, (1.0, 0.8, 0.3, 1.0))
        GL.glDisable(GL.GL_SCISSOR_TEST)

    fps_t, fps_frames = time.perf_counter(), 0
    try:
        while not window.requested_exit():
            frame()
            w, h, tw, th = layout()
            outline(state["focus"], w, h, tw, th)
            if panel:
                panel.set_status(f"{args.model}: {n} tiles, the mouse's: {state['focus'] + 1}")
                panel.draw()
            app.swap_buffer()
            fps_frames += 1
            now = time.perf_counter()
            if now - fps_t >= 1.0:
                mode = "path traced" if app.renderer.path_tracing else "rasterized"
                window.set_window_title(f"{title}  |  {fps_frames / (now - fps_t):.0f} FPS  |  {n} tiles, {mode}"
                                        "  |  H: settings, help")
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
