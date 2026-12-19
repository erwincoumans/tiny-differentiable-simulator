"""The CUDA kernels of pytinyopengl3's path tracer (pytinydiffsim), compiled ahead of time for each GPU architecture
of CUDA 13 (cubins), so that it need not compile them with NVRTC at run time (about a minute). pytinyopengl3 finds
them when it is imported. They are named pathtracer-<hash of the kernels' source>-sm_<architecture>.cubin, so that
it loads only those of its own kernels; a cubin also runs on the later GPUs of its major version (sm_86 on 8.7 to
8.9). They need an NVIDIA driver for CUDA 13 or later.
"""

import os


def directory():
    """The folder of the cubins."""
    return os.path.dirname(os.path.abspath(__file__))
