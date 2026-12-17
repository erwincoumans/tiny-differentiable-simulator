# pytinydiffsim-cubins: the CUDA kernels of pytinyopengl3's path tracer (pytinydiffsim), compiled ahead of time for
# each GPU architecture (cubins), so that it need not compile them with NVRTC at run time (about a minute).
# build_manylinux_wheels.sh compiles them into pytinydiffsim_cubins/ and builds this with pytinydiffsim's version
# ($PYTINYDIFFSIM_VERSION), which its wheels require. One pure wheel serves every Python version and platform: the
# cubins run on the GPU.
import glob
import os

from setuptools import setup

here = os.path.dirname(os.path.abspath(__file__))
if not glob.glob(os.path.join(here, "pytinydiffsim_cubins", "pathtracer-*-sm_*.cubin")):
    raise SystemExit("pytinydiffsim_cubins/ has no pathtracer-*-sm_*.cubin: build_manylinux_wheels.sh compiles them")

setup(
    name="pytinydiffsim-cubins",
    version=os.environ["PYTINYDIFFSIM_VERSION"],
    description="The CUDA kernels of pytinydiffsim's path tracer, compiled for each GPU architecture (cubins)",
    long_description="The CUDA kernels of pytinyopengl3's path tracer (pytinydiffsim), compiled ahead of time for "
                     "each GPU architecture of CUDA 13 (cubins), which pytinyopengl3 loads instead of compiling "
                     "them with NVRTC. They need an NVIDIA driver for CUDA 13 or later.",
    long_description_content_type="text/plain",
    url="https://github.com/google-research/tiny-differentiable-simulator",
    author="Eric Heiden, David Millard, Erwin Coumans",
    license="Apache License 2.0",
    packages=["pytinydiffsim_cubins"],
    package_data={"pytinydiffsim_cubins": ["*.cubin"]},
    zip_safe=False,
)
