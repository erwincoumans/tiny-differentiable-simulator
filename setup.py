#
# Copyright 2020 Google LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from setuptools import find_packages
from setuptools.command.build_py import build_py
from sys import platform as _platform
import sys
import glob
import os

from distutils.core import setup
from distutils.extension import Extension
from distutils.util import get_platform
from glob import glob

# monkey-patch for parallel compilation
import multiprocessing
import multiprocessing.pool


def parallelCCompile(self,
                     sources,
                     output_dir=None,
                     macros=None,
                     include_dirs=None,
                     debug=0,
                     extra_preargs=None,
                     extra_postargs=None,
                     depends=None):
    # those lines are copied from distutils.ccompiler.CCompiler directly
    macros, objects, extra_postargs, pp_opts, build = self._setup_compile(
        output_dir, macros, include_dirs, sources, depends, extra_postargs)
    cc_args = self._get_cc_args(pp_opts, debug, extra_preargs)
    # parallel code
    N = 2 * multiprocessing.cpu_count()  # number of parallel compilations
    try:
        # On Unix-like platforms attempt to obtain the total memory in the
        # machine and limit the number of parallel jobs to the number of Gbs
        # of RAM (to avoid killing smaller platforms like the Pi)
        mem = os.sysconf('SC_PHYS_PAGES') * os.sysconf('SC_PAGE_SIZE')  # bytes
    except (AttributeError, ValueError):
        # Couldn't query RAM; don't limit parallelism (it's probably a well
        # equipped Windows / Mac OS X box)
        pass
    else:
        mem = max(1, int(round(mem / 1024 ** 3)))  # convert to Gb
        N = min(mem, N)

    def _single_compile(obj):
        try:
            src, ext = build[obj]
        except KeyError:
            return
        newcc_args = cc_args
        if _platform == "darwin":
            if src.endswith('.cpp') or src.endswith('.cc'):
                newcc_args = cc_args + ["-mmacosx-version-min=10.15", "-std=c++17", "-stdlib=libc++"]
            elif src.endswith('.mm'):
                newcc_args = cc_args + ["-mmacosx-version-min=10.15", "-std=c++17", "-stdlib=libc++", "-fobjc-arc"]
        self._compile(obj, src, ext, newcc_args, extra_postargs, pp_opts)

    # convert to list, imap is evaluated on-demand
    pool = multiprocessing.pool.ThreadPool(N)
    list(pool.imap(_single_compile, objects))
    return objects


import distutils.ccompiler
import distutils.unixccompiler

distutils.ccompiler.CCompiler.compile = parallelCCompile
if '.mm' not in distutils.unixccompiler.UnixCCompiler.src_extensions:
    distutils.unixccompiler.UnixCCompiler.src_extensions.append('.mm')

# see http://stackoverflow.com/a/8719066/295157
import os

platform = get_platform()
print(platform)

CXX_FLAGS = ''
if _platform != "win32":
    CXX_FLAGS += '-fpermissive '
CXX_FLAGS += '-D_USE_MATH_DEFINES '
CXX_FLAGS += '-DUSE_EIGEN '



# libraries += [current_python]

libraries = []
include_dirs = ['src', '.','python', 'third_party/eigen3', 'third_party/tinyxml2/include', 'third_party/pybind11/include']

pytinyopengl3_libraries = []
pytinyopengl3_include_dirs = ['src', 'third_party/tinyobjloader', 'third_party/tinyxml2/include']

try:
    import numpy

    NP_DIRS = [numpy.get_include()]
except:
    print("numpy is disabled. getCameraImage maybe slower.")
else:
    print("numpy is enabled.")
    CXX_FLAGS += '-DPYBULLET_USE_NUMPY '
    for d in NP_DIRS:
        print("numpy_include_dirs = %s" % d)
    include_dirs += NP_DIRS

sources = ["third_party/tinyxml2/tinyxml2.cpp"]

path_tracer_sources = [
    "src/visualizer/metal/tiny_path_tracer.mm" if _platform == "darwin" else "src/visualizer/cuda/tiny_path_tracer.cpp",
    "src/visualizer/tiny_camera.cpp",
    "src/visualizer/tiny_obj_shapes.cpp",
    "third_party/stb_image/stb_image.cpp",
    "third_party/tinyobjloader/tiny_obj_loader.cc",
]

pytinyopengl3_sources = ["python/pytinyopengl3.cc",\
"src/visualizer/opengl/tiny_font_stash.cpp",\
"src/visualizer/opengl/tiny_fonts.cpp",\
"src/visualizer/opengl/tiny_gl_instancing_renderer.cpp",\
"src/visualizer/opengl/tiny_gl_primitive_renderer.cpp",\
"src/visualizer/opengl/tiny_gl_render_to_texture.cpp",\
"src/visualizer/opengl/tiny_glfw_opengl_window.cpp",\
"src/visualizer/opengl/tiny_wayland_opengl_window.cpp",\
"src/visualizer/opengl/tiny_load_shader.cpp",\
"src/visualizer/opengl/tiny_open_sans.cpp",\
"src/visualizer/opengl/tiny_opengl_fontstashcallbacks.cpp",\
"src/visualizer/opengl/tiny_opengl3_app.cpp",\
"src/visualizer/opengl/tiny_path_tracer_gl.cpp",\
"src/visualizer/opengl/tiny_path_tracer_panel.cpp",\
"third_party/dear_imgui/imgui.cpp",\
"third_party/dear_imgui/imgui_draw.cpp",\
"third_party/dear_imgui/imgui_widgets.cpp",\
"third_party/dear_imgui/opengl3/imgui_impl_opengl3.cpp",\
"src/visualizer/opengl/utils/tiny_logging.cpp",\
"third_party/stb_image/stb_image_write.cpp",\
"third_party/glad/gl.c",\
"third_party/tinyxml2/tinyxml2.cpp",\
]



if _platform == "linux" or _platform == "linux2":
    print("linux")
    libraries = ['dl', 'pthread', 'stdc++fs']
    CXX_FLAGS += '-D_LINUX '
    CXX_FLAGS += '-DTINY_USE_EGL '
    CXX_FLAGS += '-DGLEW_STATIC '
    CXX_FLAGS += '-DGLEW_INIT_OPENGL11_FUNCTIONS=1 '
    CXX_FLAGS += '-DGLEW_DYNAMIC_LOAD_ALL_GLX_FUNCTIONS=1 '
    CXX_FLAGS += '-DDYNAMIC_LOAD_X11_FUNCTIONS '

    CXX_FLAGS += '-DHAS_SOCKLEN_T '
    CXX_FLAGS += '-fno-inline-functions-called-once '
    CXX_FLAGS += '-fvisibility=hidden '
    CXX_FLAGS += '-fvisibility-inlines-hidden '
    CXX_FLAGS += '-std=c++1z '
    CXX_FLAGS += '-Wno-sign-compare '
    CXX_FLAGS += '-Wno-reorder '
    CXX_FLAGS += '-Wno-unused-local-typedefs '
    CXX_FLAGS += '-Wno-unused-variable '
    CXX_FLAGS += '-Wno-unused-but-set-variable '
    pytinyopengl3_libraries += ['dl','pthread']
    pytinyopengl3_sources += ["src/visualizer/opengl/tiny_x11_opengl_window.cpp",\
      "src/visualizer/opengl/tiny_egl_opengl_window.cpp",\
      "third_party/glad/egl.c",\
      "third_party/glad/glx.c"]


elif _platform == "win32":
    print("win32!")
    libraries = ['User32', 'kernel32']
    CXX_FLAGS += '-DWIN32 '
    CXX_FLAGS += '-DNOMINMAX '
    CXX_FLAGS += '-DGLEW_STATIC '
    CXX_FLAGS += '/std:c++17 '
    CXX_FLAGS += '/bigobj '
    
    pytinyopengl3_libraries = ['Ws2_32', 'Winmm', 'User32', 'Opengl32', 'kernel32', 'glu32', 'Gdi32', 'Comdlg32']
 
    pytinyopengl3_sources += ["src/visualizer/opengl/tiny_win32_opengl_window.cpp",\
    "src/visualizer/opengl/tiny_win32_window.cpp"]
    
elif _platform == "darwin":
    print("darwin!")
    os.environ['LDFLAGS'] = '-framework Cocoa -mmacosx-version-min=10.15 -stdlib=libc++ -framework OpenGL -framework Metal -framework Foundation'
    CXX_FLAGS += '-DB3_NO_PYTHON_FRAMEWORK '
    CXX_FLAGS += '-DHAS_SOCKLEN_T '
    CXX_FLAGS += '-D_DARWIN '
    CXX_FLAGS += '-mmacosx-version-min=10.15 '
    #    CXX_FLAGS += '-framework Cocoa '
    pytinyopengl3_sources += ["src/visualizer/opengl/tiny_mac_opengl_window.cpp",\
       "src/visualizer/opengl/tiny_mac_opengl_window_objc.m"]
    
else:
    print("bsd!")
    libraries = ['GL', 'GLEW', 'pthread']
    os.environ['LDFLAGS'] = '-L/usr/X11R6/lib'
    CXX_FLAGS += '-D_BSD '
    CXX_FLAGS += '-I/usr/X11R6/include '
    CXX_FLAGS += '-DHAS_SOCKLEN_T '
    CXX_FLAGS += '-fno-inline-functions-called-once'

setup_py_dir = os.path.dirname(os.path.realpath(__file__))

# the URDF files, meshes and textures of the data directory, installed as the
# pytinydiffsim_data package (searched by tds_bake for relative URDF paths)
need_files = []
datadir = "data"

hh = setup_py_dir + "/" + datadir

for root, dirs, files in os.walk(hh):
    for fn in files:
        ext = os.path.splitext(fn)[1][1:]
        if (ext and ext in 'yaml png gif jpg urdf sdf obj txt mtl dae off stl STL xml '.split(
        )) or fn == 'LICENSE':
            fn = root + "/" + fn
            need_files.append(fn[1 + len(hh):])

print("found resource files: %i" % len(need_files))

extensions = []

CXX_FLAGS_TDS = CXX_FLAGS + '-DENABLE_TEST_ENVS ' + '-DNOMINMAX '

# the extensions are rebuilt when a header of src, or of the example
# environments with their generated kernels, changes: setuptools only compares
# the times of their sources
header_depends = (glob("src/**/*.hpp", recursive=True) +
                  glob("src/**/*.h", recursive=True) +
                  glob("src/**/*.mm", recursive=True) +
                  glob("examples/environments/*.h") +
                  glob("examples/kernels/*/generated/*.h"))

pytinydiffsim_ext = Extension(
    "pytinydiffsim",
    sources=sources+["python/pytinydiffsim.cc"],
    depends=header_depends,
    libraries=libraries,
    
    extra_compile_args=CXX_FLAGS_TDS.split(),
    include_dirs=include_dirs + ["."])

extensions.append(pytinydiffsim_ext)

pytinydiffsim_dual_ext = Extension(
    "pytinydiffsim_dual",
    sources=sources+["python/pytinydiffsim_dual.cc"],
    libraries=libraries,
    extra_compile_args=CXX_FLAGS.split(),
    include_dirs=include_dirs + ["."])

#extensions.append(pytinydiffsim_dual_ext)

if os.path.exists("third_party/CppAD/include"):
    platform_include_dirs = []
    if _platform == "win32":
      platform_include_dirs=["third_party/patches/CppADCodeGenWindows/include"]
    if _platform == "linux" or _platform == "linux2":
      platform_include_dirs=["third_party/patches/CppADCodeGenLinux/include"]
    if _platform == "darwin":
      platform_include_dirs=["third_party/patches/CppADCodeGenOSXIntel/include"]
    pytinydiffsim_ad_ext = Extension(
        "pytinydiffsim_ad",
        sources=sources+["python/pytinydiffsim_ad.cc"],
        depends=header_depends,
        libraries=libraries,
        extra_compile_args=CXX_FLAGS.split(),
        include_dirs=include_dirs + platform_include_dirs + [".",
                  "third_party/CppADCodeGen/include",
                  "third_party/CppAD/include" ])
      
    extensions.append(pytinydiffsim_ad_ext)

    # the generator and loader of the kernels of the tds_bake package, without
    # the built-in G1 and laikago kernels of the CMake build
    pytinykernels_ext = Extension(
        "pytinykernels",
        sources=["python/pytinykernels.cc",
                 "python/pytinykernels_codegen.cc",
                 "third_party/tinyxml2/tinyxml2.cpp"],
        depends=header_depends,
        libraries=["dl"] if _platform.startswith("linux") else [],
        extra_compile_args=CXX_FLAGS.split() + [
            "-DTDS_KERNELS_CODEGEN", "-DUSE_CPPAD", "-DUSE_CPPAD_CODEGEN"],
        include_dirs=include_dirs + platform_include_dirs + [
            "third_party/nlohmann/include",
            "third_party/CppADCodeGen/include",
            "third_party/CppAD/include"])
    extensions.append(pytinykernels_ext)
else:
    print("Skipping pytinydiffsim_ad extension since CppAD is missing.")

# The path tracer's kernels compiled for each GPU architecture (cubins), with
# src/visualizer/cuda/tools/tiny_path_tracer_cubins.cpp. build_manylinux_wheels.sh ships them in a package of their
# own, pytinydiffsim-cubins (python/cubins_package), which the wheels require when $PYTINYDIFFSIM_REQUIRE_CUBINS is
# set (see setup() below), and which both renderers find when imported. Or they are built into both extensions
# when $TINY_PATH_TRACER_CUBINS names their folder: the assembler's .incbin copies them in, from a file generated
# here, a table of their names (see tiny_path_tracer_kernels.h), data and sizes. Its symbols hold a hash of each
# cubin's content, so that ccache sees a changed cubin. Without them, the path tracer compiles its kernels with NVRTC
# at run time.
path_tracer_macros = []
cubin_dir = os.environ.get("TINY_PATH_TRACER_CUBINS")
if cubin_dir and _platform.startswith("linux"):
    import hashlib
    cubins = sorted(glob(os.path.join(os.path.abspath(cubin_dir), "pathtracer-*-sm_*.cubin")))
    if not cubins:
        raise SystemExit("TINY_PATH_TRACER_CUBINS=%s has no pathtracer-*-sm_*.cubin" % cubin_dir)
    lines = ["// generated by setup.py: the path tracer's cubins, built in (see tiny_path_tracer_kernels.h)",
             '#include "visualizer/cuda/tiny_path_tracer_kernels.h"']
    entries = []
    for path in cubins:
        with open(path, "rb") as f:
            symbol = "tiny_pt_cubin_" + hashlib.sha256(f.read()).hexdigest()[:24]
        lines.append('extern "C" const unsigned char %s[];' % symbol)
        lines.append('__asm__(".pushsection .rodata\\n.balign 64\\n.globl %s\\n.hidden %s\\n%s:\\n'
                     '.incbin \\"%s\\"\\n.popsection\\n");' % (symbol, symbol, symbol, path))
        entries.append('    {"%s", %s, %d},' % (os.path.basename(path), symbol, os.path.getsize(path)))
    lines += ["extern const TinyPtEmbeddedCubin tiny_pt_embedded_cubins[] = {"] + entries + \
             ["    {nullptr, nullptr, 0}};", ""]
    generated = os.path.join(setup_py_dir, "build", "tiny_path_tracer_cubins.cpp")
    os.makedirs(os.path.dirname(generated), exist_ok=True)
    with open(generated, "w") as f:
        f.write("\n".join(lines))
    path_tracer_sources.append(os.path.relpath(generated, setup_py_dir))
    path_tracer_macros.append(("TINY_PT_EMBEDDED_CUBINS", "1"))
    print("TinyPathTracer: %d cubins built in (%s)" % (len(cubins), cubin_dir))

pytinyopengl3_ext = Extension(
    "pytinyopengl3",
    sources=pytinyopengl3_sources + path_tracer_sources,
    depends=header_depends + ["python/tiny_path_tracer_bindings.h"],
    define_macros=path_tracer_macros,
    libraries=pytinyopengl3_libraries,
    extra_compile_args=CXX_FLAGS.split(),
    include_dirs=pytinyopengl3_include_dirs + [
        ".", "third_party/pybind11/include", 
        "third_party/optionalX11",
        "third_party/glad",
        "third_party/dear_imgui",
        "third_party",
    ])
# Build only the CUDA extension on compute nodes without graphics headers.
headless_ext = Extension(
    "pytinypathtracer",
    sources=["python/pytinypathtracer.cc",
             "src/visualizer/cuda/tiny_headless_renderer.cpp"] + path_tracer_sources,
    depends=header_depends + ["python/tiny_path_tracer_bindings.h"],
    define_macros=path_tracer_macros,
    libraries=["dl", "pthread"] if _platform.startswith("linux") else [],
    extra_compile_args=[flag for flag in CXX_FLAGS.split()
                        if not any(tag in flag for tag in ("EGL", "GLEW", "GLX", "X11"))],
    include_dirs=["src", "third_party", "third_party/tinyobjloader", "third_party/pybind11/include"])
if os.environ.get("TDS_HEADLESS_ONLY") == "1":
    extensions = [headless_ext]
else:
    extensions.extend([pytinyopengl3_ext, headless_ext])

VERSION = '0.9.20'
install_requires = ['numpy', 'pillow', 'OpenEXR>=3.3']
# The path tracer's cubins (see above): the release wheels require them ($PYTINYDIFFSIM_REQUIRE_CUBINS), and so do
# builds from the sdist (which has a PKG-INFO), whose kernels are those of its version's cubins. Not on macOS, which
# has no CUDA.
if os.environ.get("PYTINYDIFFSIM_REQUIRE_CUBINS") or os.path.exists(os.path.join(setup_py_dir, "PKG-INFO")):
    install_requires.append('pytinydiffsim-cubins==' + VERSION + '; platform_system != "Darwin"')

class BuildPy(build_py):
    """Keep coop's NVRTC source next to its code generator in installed wheels, and leave tds_bake's unit tests
    (test_*.py) out of them: they stay in the source tree and the sdist (python -m tds_bake.test_... from there)."""
    def find_package_modules(self, package, package_dir):
        modules = super().find_package_modules(package, package_dir)
        if package == "tds_bake":
            modules = [m for m in modules if not m[1].startswith("test_")]
        return modules

    def run(self):
        super().run()
        dest = os.path.join(self.build_lib, "tds_bake", "coop")
        self.mkpath(dest)
        self.copy_file("src/newton/newton_kernel.h", dest)


setup(
    cmdclass={"build_py": BuildPy},
    name='pytinydiffsim',
    version=VERSION,
    description=
    'Tiny Differentiable Physics Library for Robotics Simulation and Reinforcement Learning',
    long_description=(
        "Tiny Differentiable Physics Library for Robotics Simulation and Reinforcement Learning.\n\n"
        "Run tinyopengl3-pathtracer on an NVIDIA GPU to explore Cornell Box 2026. "
        "The viewer downloads the glTF and HDR environment on first use and caches them for offline use. "
        "Run tinyopengl3-tour tour.mp4 to record the four-camera 4K tour with FFmpeg.\n\n"
        "Cornell Box 2026 by Jakub Boksansky (CC0)\nhttps://boksajak.github.io/blog/CornellBox2026"
    ),
    long_description_content_type="text/plain",
    url='https://github.com/google-research/tiny-differentiable-simulator',
    author='Eric Heiden, David Millard, Erwin Coumans',
    author_email='erwincoumans@google.com',
    license='Apache License 2.0',
    platforms='any',
    keywords=[
        'physics simulation', 'optimal control', 
        'robotics', 'collision detection', 'opengl',
        'reinforcement learning'
    ],
    install_requires=install_requires,
    ext_modules=extensions,
    classifiers=[
        'Development Status :: 5 - Production/Stable',
        'License :: OSI Approved :: zlib/libpng License',
        'Operating System :: Microsoft :: Windows', 'Operating System :: POSIX :: Linux',
        'Operating System :: MacOS', 'Intended Audience :: Science/Research',
        "Programming Language :: Python", 'Programming Language :: Python :: 2.7',
        'Programming Language :: Python :: 3.4', 'Programming Language :: Python :: 3.5',
        'Programming Language :: Python :: 3.6', 'Programming Language :: Python :: 3.7',
        'Programming Language :: Python :: 3.8', 'Topic :: Games/Entertainment :: Simulation',
        'Topic :: Scientific/Engineering :: Artificial Intelligence',
        'Framework :: Robot Framework'
    ],
    # python/examples is installed as pytinydiffsim_examples (python -m pytinydiffsim_examples lists them)
    package_dir={'': 'python', 'pytinydiffsim_data': datadir, 'pytinydiffsim_examples': 'python/examples'},
    py_modules=['pytinyopengl3_imgui', 'pytinyopengl3_nvrtc'],
    # cuda: NVRTC for pytinyopengl3's path tracer where no CUDA toolkit is installed (it also needs an NVIDIA
    # driver); the build itself needs no CUDA
    # Keep the examples extra for existing install commands. The default
    # Cornell Box 2026 viewer needs Pillow and OpenEXR on a plain install.
    extras_require={'imgui': ['imgui>=2.0,<3', 'PyOpenGL>=3.1'], 'cuda': ['nvidia-cuda-nvrtc-cu12'],
                    'examples': []},
    packages=[x for x in find_packages('python', exclude=['examples', 'examples.*'])] +
             ['pytinydiffsim_data', 'pytinydiffsim_examples'],
    package_data={'pytinydiffsim_data': need_files,
                  'pytinydiffsim_examples': ['*.vxl', 'voxels/*.py', 'whole_body_control/*.py',
                                             'whole_body_control/*.pt', 'assets/holiday/*.gltf',
                                             'assets/holiday/sources/*']},
    entry_points={'console_scripts': [
        'tinyopengl3-pathtracer = pytinydiffsim_examples.pathtracer_demo:main',
        'tinyopengl3-tour = pytinydiffsim_examples.pathtracer_tour:main',
        'pytinydiffsim-examples = pytinydiffsim_examples.__main__:main',
    ]})
