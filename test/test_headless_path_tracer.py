"""Run with unittest. Set TDS_TEST_CUDA=1 to trace, TDS_TEST_EGL_DEVICE=N for parity."""

import os
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np
import pytinypathtracer as pt


def scene(p, renderer):
    camera = p.TinyCamera()
    camera.set_camera_up_axis(2)
    camera.set_camera_distance(1.4)
    camera.set_camera_target_position(0, 0, 0)
    camera.set_camera_pitch(0)
    camera.set_camera_yaw(0)
    renderer.set_camera(camera)
    renderer.update_camera(2)
    v, q = p.TinyVector3f, p.TinyQuaternionf(0, 0, 0, 1)
    colors = np.array([[[255, 0, 0], [255, 255, 0]], [[0, 255, 0], [0, 0, 255]]], np.uint8)
    tex = renderer.register_texture(colors.ravel(), 2, 2, True)
    verts = np.array([[x, 0, z, 1, 0, -1, 0, (x+1)/2, (z+1)/2]
                      for x, z in ((-1, -1), (1, -1), (1, 1), (-1, 1))], np.float32)
    tri = np.array([0, 1, 2, 0, 2, 3], np.int32)
    a = renderer.register_shape(verts.ravel(), tri, tex, True)
    # Seven vertices leave the buffer one float short of a float4 boundary.
    # The instance arrays that follow must still be aligned.
    b = renderer.register_shape(verts[:3].ravel(), tri[:3], -1, True)
    ids = []
    for shape, x in [(a, -0.8), (b, 0), (a, 0.8)]:
        ids.append(renderer.register_graphics_instance(
            shape, v(x, 0, 0), q, v(1, 1, 1), v(0.35, 1, 0.35), 1.0, True))
    renderer.write_transforms()
    renderer.path_tracer.view = p.VIEW_ALBEDO
    renderer.path_tracer.converge = False
    return ids, verts


def render(renderer):
    renderer.render_scene()
    assert renderer.path_tracing, renderer.path_tracer.last_error
    return renderer.path_tracer.read_pixels()


class HeadlessTests(unittest.TestCase):
    def test_invalid_buffers(self):
        r = pt.TinyHeadlessRenderer(128, 96)
        self.assertEqual(r.path_tracer.read_pixels().size, 0)
        with self.assertRaises(ValueError):
            pt.TinyHeadlessRenderer(0, 10)
        with self.assertRaises(ValueError):
            r.register_texture([0, 1], 1, 1, False)
        with self.assertRaises(IndexError):
            r.register_shape([0.] * 27, [0, 1, 3])
        with self.assertRaises(RuntimeError):
            r.write_instance_transforms_to_cpu([0], [[0, 0]], [[0, 0, 0, 1]])
        with self.assertRaises(ValueError):
            r.path_tracer.register_environment(np.zeros((2, 2, 4)))
        with self.assertRaises(IndexError):
            r.path_tracer.set_environment(0)
        with self.assertRaises(ValueError):
            r.set_shape_surface(0, normal_texture=0)
        with self.assertRaises(ValueError):
            r.set_shape_surface(0, tangents=np.zeros((4, 3)))

    @unittest.skipUnless(os.getenv("TDS_TEST_CUDA") == "1", "requires a CUDA device")
    def test_hdr_environment(self):
        r = pt.TinyHeadlessRenderer(256, 192)
        scene(pt, r)
        t = r.path_tracer
        t.view, t.tonemap, t.exposure = pt.VIEW_IMAGE, pt.TONEMAP_CLAMP, 0.25
        sky = np.full((4, 16, 3), [0.25, 1., 4.], np.float32)
        sky[:, :8] = 0
        t.set_environment(t.register_environment(sky))
        # The bright half of the sky is linear HDR. Keep its blue channel
        # through the exposure adjustment, then encode the result as sRGB.
        np.testing.assert_allclose(render(r)[1, 1, :3], [71, 137, 255], atol=1)
        t.environment_rotation = 180
        np.testing.assert_array_equal(render(r)[1, 1, :3], [0, 0, 0])
        t.environment_rotation = 0
        t.set_sky(*[(0, 0, 0)] * 3)
        np.testing.assert_array_equal(render(r)[1, 1, :3], [0, 0, 0])

    @unittest.skipUnless(os.getenv("TDS_TEST_CUDA") == "1", "requires a CUDA device")
    def test_normal_map_and_jitter(self):
        r = pt.TinyHeadlessRenderer(256, 192)
        scene(pt, r)
        t = r.path_tracer
        t.view, t.scale, t.taa = pt.VIEW_NORMAL, 1., False
        flat = render(r)
        tex = r.register_texture([255, 128, 255], 1, 1, False)
        r.set_shape_surface(0, normal_texture=tex, tangents=[[1, 0, 0, 1]] * 4)
        tilted = render(r)
        # The tangent-space direction (1, 0, 1) tilts the normal 45 degrees.
        np.testing.assert_allclose(tilted[96, 80, :3], [238, 107, 188], atol=1)
        np.testing.assert_array_equal(tilted[96, 144], flat[96, 144])
        np.testing.assert_array_equal(tilted, render(r))
        t.taa = True
        self.assertTrue(any(np.any(render(r) != tilted) for _ in range(4)))

    @unittest.skipUnless(os.getenv("TDS_TEST_CUDA") == "1", "requires a CUDA device")
    def test_metal_film(self):
        r = pt.TinyHeadlessRenderer(256, 192)
        scene(pt, r)
        t = r.path_tracer
        t.view, t.tonemap, t.exposure = pt.VIEW_IMAGE, pt.TONEMAP_CLAMP, 1.
        t.scale, t.taa, t.denoise = 1., False, False
        t.set_environment(t.register_environment(np.ones((2, 4, 3), np.float32)))
        r.set_shape_material(0, pt.MATERIAL_METAL, 0)
        # A nearly smooth GGX mirror with a synthetic film, red at grazing
        # incidence and blue at normal incidence, reflecting a white sky.
        r.set_shape_surface(0, roughness=.001, tangents=[[1, 0, 0, 1]] * 4,
                            anisotropy=.01, film=[[1, 0, 0], [0, 0, 1]])
        row = render(r)[96]
        self.assertGreater(row[68, 0], row[80, 0])
        self.assertLess(row[68, 2], row[80, 2])
        self.assertEqual(row[80, 1], 0)
        self.assertGreater(row[80, 2], 230)

    def test_obj_loader_without_viewer(self):
        app = pt.TinyHeadlessApp(128, 96)
        obj = Path(__file__).resolve().parents[1] / "data/cornell/cornell_box.obj"
        parts = pt.load_obj(app, str(obj))
        self.assertTrue(parts)
        self.assertTrue(any(s.material == pt.MATERIAL_EMISSIVE for s in parts))

    @unittest.skipUnless(os.getenv("TDS_TEST_CUDA") == "1", "requires a CUDA device")
    def test_no_graphics_libraries(self):
        # Use a clean interpreter even if another test imported a viewer.
        env = os.environ.copy()
        for name in ("DISPLAY", "WAYLAND_DISPLAY", "EGL_PLATFORM"):
            env.pop(name, None)
        code = """
import runpy, sys
from pathlib import Path
m = runpy.run_path(sys.argv[1])
r = m['pt'].TinyHeadlessRenderer(128, 96)
m['scene'](m['pt'], r)
assert m['render'](r).shape == (96, 128, 4)
assert 'pytinyopengl3' not in sys.modules
maps = Path('/proc/self/maps')
if maps.exists():
    forbidden = ('libEGL.', 'libGL.', 'libGLX.', 'libOpenGL.', 'libX11.', 'libwayland-', 'libglfw.')
    libs = {Path(line.split()[-1]).name for line in maps.read_text().splitlines()}
    assert not any(lib.startswith(forbidden) for lib in libs), libs
"""
        subprocess.run([sys.executable, "-c", code, __file__], env=env, check=True)

    @unittest.skipUnless(os.getenv("TDS_TEST_CUDA") == "1", "requires a CUDA device")
    def test_transforms_and_deformation(self):
        r = pt.TinyHeadlessRenderer(256, 192)
        ids, verts = scene(pt, r)
        first = render(r)
        self.assertEqual(first.dtype, np.uint8)
        self.assertGreater(np.ptp(first[:, :, 0]), 100)
        r.write_instance_transforms_to_cpu([ids[1]], [[0., 0., 0.85]], [[0., 0., 0., 1.]])
        moved = render(r)
        self.assertGreater(np.count_nonzero(first != moved), 1000)
        verts[:, 2] *= 0.1
        r.update_shape(0, verts)
        self.assertGreater(np.count_nonzero(render(r) != moved), 1000)
        r.path_tracer.scale = 0.5
        self.assertEqual(render(r).shape, first.shape)
        self.assertEqual(r.path_tracer.trace_width, 128)

    @unittest.skipUnless("TDS_TEST_EGL_DEVICE" in os.environ, "optional EGL reference")
    def test_viewer_equivalence(self):
        import pytinyopengl3 as gl
        app = gl.TinyOpenGL3App("Parity", 256, 192, False, 2, int(os.environ["TDS_TEST_EGL_DEVICE"]))
        app.set_up_axis(2)
        app.renderer.enable_path_tracer(True, 0)
        scene(gl, app.renderer)
        ref = render(app.renderer)
        r = pt.TinyHeadlessRenderer(256, 192)
        scene(pt, r)
        np.testing.assert_array_equal(render(r), ref)


if __name__ == "__main__":
    unittest.main()
