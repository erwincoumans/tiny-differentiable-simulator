"""Hello, path tracer: a few of pytinyopengl3's shapes, path traced with CUDA by TinyPathTracer.

    python -m pytinydiffsim_examples.pathtracer_hello          # or: tinyopengl3-pathtracer-hello
    python pathtracer_hello.py --headless 64 --egl-device 1 --save hello.png

T toggles between the path tracer and pytinyopengl3's rasterizer, G between one GPU and two (in a window, a
second GPU traces part of each frame by default, if there is one), H shows the settings panel (ImGui); the mouse
moves pytinyopengl3's camera. With the camera still, the frames are averaged: the image settles. The
path tracer needs an NVIDIA GPU (the window's), its driver, and NVRTC: the CUDA toolkit, or
pip install "pytinydiffsim[cuda]" (asked for when missing). Without them, render_scene() rasterizes and says why.
"""

import argparse
import math
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--width", type=int, default=1024)
    parser.add_argument("--height", type=int, default=768)
    parser.add_argument("--headless", type=int, default=0, metavar="FRAMES",
                        help="no window (EGL): render FRAMES frames, then exit")
    parser.add_argument("--egl-device", type=int, default=0, help="with --headless, the EGL device (GPU)")
    parser.add_argument("--cuda-device", type=int, default=0, help="the CUDA device: the window's GPU")
    parser.add_argument("--second-gpu", type=int, default=None, metavar="CUDA_DEVICE",
                        help="a second CUDA device that traces part of each frame (-1: none; default: in a window, "
                             "the other of devices 0 and 1, if there is one)")
    parser.add_argument("--save", default="", help="with --headless, save the last frame to this PNG")
    args = parser.parse_args()

    import pytinyopengl3 as p
    try:
        import pytinyopengl3_nvrtc
        pytinyopengl3_nvrtc.ensure()  # if NVRTC is missing, offers to pip install it (else this rasterizes)
    except ImportError:
        pass
    if args.headless:
        app = p.TinyOpenGL3App("hello, path tracer", args.width, args.height, True, 2, args.egl_device)
    else:
        app = p.TinyOpenGL3App("hello, path tracer", args.width, args.height)
    r = app.renderer
    V, Q = p.TinyVector3f, p.TinyQuaternionf

    # a checker texture (rows top-down) on the ground, repeated 8 times
    n, check = 64, 8
    texels = [200 if ((x // check) + (y // check)) % 2 == 0 else 90 for y in range(n) for x in range(n) for _ in range(3)]
    checker = r.register_texture(texels, n, n, True)
    ground = app.register_cube_shape(8, 0.1, 8, checker, 8)
    box = app.register_cube_shape(0.4, 0.4, 0.4, -1, 1)
    # spheres with a plain white texture: without one, pytinyopengl3 gives them a green and white one
    white = r.register_texture([255] * (4 * 4 * 3), 4, 4, True)
    ball, metal, glass = (app.register_graphics_unit_sphere_shape(p.EnumSphereLevelOfDetail.SPHERE_LOD_HIGH, white)
                          for _ in range(3))
    # materials are per shape: Lambertian unless set
    r.set_shape_material(metal, p.MATERIAL_METAL, 0.05)    # fuzz
    r.set_shape_material(glass, p.MATERIAL_GLASS, 1.5)     # index of refraction

    identity = Q(0, 0, 0, 1)
    r.register_graphics_instance(ground, V(0, -0.1, 0), identity, V(1, 1, 1), V(1, 1, 1), 1.0, True)
    for k in range(8):
        a = 2 * math.pi * k / 8
        color = V(0.5 + 0.5 * math.cos(a), 0.5 + 0.5 * math.cos(a + 2.1), 0.5 + 0.5 * math.cos(a + 4.2))
        r.register_graphics_instance(box, V(3 * math.cos(a), 0.4, 3 * math.sin(a)),
                                     Q(0, math.sin(a / 2), 0, math.cos(a / 2)), color, V(1, 1, 1), 1.0, True)
    r.register_graphics_instance(ball, V(-1.2, 0.5, 0.6), identity, V(0.9, 0.3, 0.2), V(1, 1, 1), 1.0, True)
    r.register_graphics_instance(metal, V(0.2, 0.7, -0.6), identity, V(0.95, 0.95, 0.95), V(1.4, 1.4, 1.4), 1.0,
                                 True)
    r.register_graphics_instance(glass, V(1.4, 0.6, 0.8), identity, V(1, 1, 1), V(1.2, 1.2, 1.2), 1.0, True)
    r.write_transforms()

    r.enable_path_tracer(True, args.cuda_device)   # render_scene() traces from now on
    tracer = r.path_tracer                         # its settings: scale, exposure, denoise, lights, ...
    second = args.second_gpu
    if second is None:
        second = 1 - args.cuda_device if (not args.headless and args.cuda_device in (0, 1)) else -1
    tracer.second_device = second                  # a second GPU traces part of each frame (if it is there)

    cam = p.TinyCamera()
    cam.set_camera_up_axis(1)
    cam.set_camera_distance(5.5)
    cam.set_camera_pitch(-18)
    cam.set_camera_yaw(35)
    cam.set_camera_target_position(0, 0.5, 0)
    r.set_camera(cam)

    def frame():
        r.update_camera(1)
        r.render_scene()

    if args.headless:
        for k in range(args.headless):
            frame()
            if k == args.headless - 1 and args.save:
                from PIL import Image
                Image.fromarray(tracer.read_pixels()[..., :3]).save(args.save)
                print(f"saved {args.save}")
            app.swap_buffer()
        return 0

    previous = app.window.get_keyboard_callback()

    def on_key(key, down):
        if down and key in (ord("t"), ord("T")):
            r.enable_path_tracer(not r.path_tracing, args.cuda_device)
        if down and key in (ord("g"), ord("G")):
            tracer.second_device = -1 if tracer.second_device >= 0 else (second if second >= 0 else
                                                                        1 - args.cuda_device)
        previous(key, down)

    app.window.set_keyboard_callback(on_key)
    panel = p.TinyPathTracerPanel(app)   # H: the path tracer's settings (in front of the callbacks: set them first)
    panel.set_help("## Keys\nT\tthe path tracer or the rasterizer\nG\tone GPU or two\nH\tthis panel\n"
                   "Esc\tquit\n\n## Mouse (with Ctrl or Alt)\nleft-drag\tturn about the target\nmiddle-drag\tpan\n"
                   "right-drag\tzoom\nwheel\tzoom (no key needed)\n\n"
                   "With the camera still, the frames are averaged after half a second: the image settles.")
    app.window.set_window_title("hello, path tracer  |  H: settings, help")
    fps_t, fps_frames = time.perf_counter(), 0
    try:
        while not app.window.requested_exit():
            frame()
            panel.draw()
            app.swap_buffer()
            fps_frames += 1
            now = time.perf_counter()
            if now - fps_t >= 1.0:   # the frame rate in the title, each second
                mode = (f"{tracer.gpu_count} GPU" + ("s" if tracer.gpu_count > 1 else "")) if r.path_tracing else "rasterizer"
                app.window.set_window_title(f"hello, path tracer  |  {fps_frames / (now - fps_t):.0f} FPS  |  {mode}"
                                            "  |  H: settings, help")
                fps_t, fps_frames = now, 0
    finally:
        panel.close()
        app.window.set_keyboard_callback(previous)
    return 0


if __name__ == "__main__":
    sys.exit(main())
