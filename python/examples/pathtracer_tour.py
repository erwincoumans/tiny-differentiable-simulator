"""Record the four Cornell Box 2026 cameras as a continuous 4K tour with FFmpeg.

    python pathtracer_tour.py tour.mp4
    python pathtracer_tour.py tour.mp4 --devices 0 1
"""

import argparse
import math
import multiprocessing
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

if __package__:
    from . import pathtracer_demo as demo
else:
    import pathtracer_demo as demo


# Seconds to the next view. Give the turn around the glass extra time.
FLIGHTS = (10, 10, 16)


def pose(cameras, index, u=0.):
    """Eye, yaw, pitch, vertical FOV and orbit distance at a normalized time."""
    def unpack(name):
        cam = cameras[name]
        yaw, pitch = math.radians(cam["yaw"]), math.radians(cam["pitch"])
        forward = (math.cos(pitch) * math.sin(yaw), math.sin(pitch), math.cos(pitch) * math.cos(yaw))
        eye = tuple(t - cam["distance"] * d for t, d in zip(cam["target"], forward))
        return eye, cam["yaw"], cam["pitch"], cam["fov"], cam["distance"]

    start = unpack(demo.CORNELL_VIEWS[index])
    if u == 0:
        return start
    end = unpack(demo.CORNELL_VIEWS[index + 1])
    # Ease to zero speed and acceleration at both ends. Turn along the short arc.
    t = u**3 * (10 + u * (6*u - 15))
    s = 1 - t
    if index == 2:
        # Cross above the glass, then descend along its left face.
        a, b = (.56, .95, 1.18), (-.59, .59, .91)
        eye = tuple(s**3*x + 3*t*s*s*y + 3*t*t*s*z + t**3*w for x, y, z, w in zip(start[0], a, b, end[0]))
    else:
        eye = tuple(s*x + t*y for x, y in zip(start[0], end[0]))
    yaw = start[1] + t * math.remainder(end[1] - start[1], 360)
    return (eye, yaw, *(s*x + t*y for x, y in zip(start[2:], end[2:])))


def render_clips(args, folder, device, indices):
    import pytinypathtracer as p

    app = p.TinyHeadlessApp(args.width, args.height, device)
    viewer = demo.Viewer(p, app)
    viewer.show("cornell2026")
    fly = demo.FlyCamera(p, app)
    renderer, tracer = app.renderer, app.renderer.path_tracer
    tracer.scale = 1.
    tracer.converge_after = 0.
    tracer.denoise_passes = 3
    tracer.specular_bounces = 16
    tracer.taa = True

    def draw(index, u, samples):
        fly.eye, fly.yaw, fly.pitch, fov, fly.scale = pose(viewer.cornell_cameras, index, u)
        fly.apply()
        renderer.update_camera(1)
        near = fly.scale * .01
        renderer.projection_matrix = demo.perspective(fov, args.width / args.height, near, near * 1e4)
        for _ in range(samples):
            renderer.render_scene()
            if not renderer.path_tracing:
                raise RuntimeError(tracer.last_error)
        return tracer.read_pixels()

    for index in indices:
        name = demo.CORNELL_VIEWS[index]
        tracer.reset()
        print(f"GPU {device} settling {name}", flush=True)
        first = draw(index, 0., args.settle)
        count = FLIGHTS[index] * args.fps if index < len(FLIGHTS) else 0
        # Encode one converged image for the entire pause. Only the flights
        # advance the camera and the sampling sequence.
        filters = (f"scale=out_color_matrix=bt709,format=yuv420p,"
                   f"tpad=start_mode=clone:start={args.hold * args.fps - 1}")
        codec = (["-c:v", "h264_nvenc", "-gpu", str(device), "-preset", "p7", "-tune", "hq",
                  "-rc", "vbr", "-cq", "13", "-b:v", "0"] if args.encoder == "h264_nvenc" else
                 ["-c:v", "libx264", "-preset", "medium", "-crf", "14"])
        cmd = ["ffmpeg", "-v", "error", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgba",
               "-video_size", f"{args.width}x{args.height}", "-framerate", str(args.fps), "-i", "-",
               "-vf", filters, *codec, "-colorspace", "bt709", "-color_primaries", "bt709",
               "-color_trc", "bt709", "-g", str(2 * args.fps), str(folder / f"{index}.mp4")]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
            encoder.stdin.write(first)
            for frame in range(1, count + 1):
                encoder.stdin.write(draw(index, frame / (count + 1), args.samples))
                if frame % (args.fps * 2) == 0:
                    print(f"GPU {device} {name} flight {frame}/{count}", flush=True)
        if encoder.returncode:
            raise subprocess.CalledProcessError(encoder.returncode, cmd)
        print(f"GPU {device} finished {name}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("output", type=Path)
    parser.add_argument("--devices", type=int, nargs="+", default=[0], help="one or two CUDA devices")
    parser.add_argument("--width", type=int, default=3840)
    parser.add_argument("--height", type=int, default=2160)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument("--hold", type=int, default=10, help="seconds at each camera")
    parser.add_argument("--settle", type=int, default=384, help="frames accumulated for each stop")
    parser.add_argument("--samples", type=int, default=2, help="frames traced at each moving pose")
    parser.add_argument("--encoder", choices=("h264_nvenc", "libx264"), default="h264_nvenc")
    args = parser.parse_args()
    if not shutil.which("ffmpeg"):
        parser.error("FFmpeg is required to encode the tour")
    if len(args.devices) > 2 or len(set(args.devices)) != len(args.devices):
        parser.error("choose one or two distinct CUDA devices")
    if min(args.fps, args.hold, args.samples, args.settle, args.width, args.height) < 1 or args.width % 2 or args.height % 2:
        parser.error("use positive dimensions and durations with even width and height")
    # Download once before starting independent renderers, one per GPU.
    demo.fetch("cornell2026")
    with tempfile.TemporaryDirectory(dir=args.output.parent) as temp:
        folder = Path(temp).resolve()
        if len(args.devices) == 1:
            render_clips(args, folder, args.devices[0], range(4))
        else:
            with multiprocessing.get_context("spawn").Pool(2) as pool:
                pool.starmap(render_clips, [(args, folder, args.devices[0], (0, 1)),
                                          (args, folder, args.devices[1], (2, 3))])
        playlist = folder / "clips.txt"
        playlist.write_text("".join(f"file '{i}.mp4'\n" for i in range(4)))
        movie = folder / "tour.mp4"
        subprocess.run(["ffmpeg", "-v", "error", "-nostdin", "-f", "concat", "-i", str(playlist),
                        "-c", "copy", "-movflags", "+faststart", str(movie)], check=True)
        os.replace(movie, args.output)
    print(f"Saved {args.output.resolve()}")


if __name__ == "__main__":
    main()
