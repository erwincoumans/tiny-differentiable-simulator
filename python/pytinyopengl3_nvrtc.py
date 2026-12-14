"""NVRTC, CUDA's run-time compiler, which pytinyopengl3's path tracer compiles its kernels with.

The wheels require the pytinydiffsim-cubins package, the kernels compiled for each GPU architecture of CUDA 13,
which pytinyopengl3 finds by itself: NVRTC is needed only for other GPUs, for drivers older than CUDA 13, and for
builds from source. It comes with the CUDA toolkit, or from pip as NVIDIA's nvidia-cuda-nvrtc-cu12 package, which
pip install "pytinydiffsim[cuda]" adds and pytinyopengl3 finds by itself. ensure() checks that there is a cubin
for the GPU or NVRTC loads and, if neither, asks whether to pip install that package:

    import pytinyopengl3_nvrtc
    if not pytinyopengl3_nvrtc.ensure():    # asks first (if there is a terminal to ask in)
        print("no path tracing")

TDS_NVRTC_LIBRARY, if set, is the NVRTC library to load.
"""

import glob
import importlib
import os
import shutil
import subprocess
import sys

PACKAGE = "nvidia-cuda-nvrtc-cu12"


def find_pip_nvrtc():
    """The NVRTC library of an installed nvidia-cuda-nvrtc package, or None. Points TDS_NVRTC_LIBRARY at it
    (unless that is set), and on Windows puts its folder on PATH, where NVRTC finds its builtins DLL."""
    importlib.invalidate_caches()
    try:
        import nvidia
    except ImportError:
        return None
    for root in list(getattr(nvidia, "__path__", [])):
        found = sorted(f for f in glob.glob(os.path.join(root, "*", "lib", "libnvrtc.so*")) +
                       glob.glob(os.path.join(root, "*", "bin", "nvrtc64_*.dll")) if "builtins" not in f)
        if found:
            library = found[-1]
            if not os.environ.get("TDS_NVRTC_LIBRARY"):
                os.environ["TDS_NVRTC_LIBRARY"] = library
            if os.name == "nt":
                os.environ["PATH"] = os.path.dirname(library) + os.pathsep + os.environ.get("PATH", "")
            return library
    return None


def error(backend=None):
    """An empty string if the path tracer can load NVRTC, else why it cannot."""
    if backend is None:
        import pytinyopengl3 as backend
    return backend.nvrtc_error()


def install():
    """pip installs nvidia-cuda-nvrtc-cu12 into this Python (with uv if it has no pip). True if it did."""
    commands = [[sys.executable, "-m", "pip", "install", "--disable-pip-version-check", PACKAGE]]
    uv = shutil.which("uv")
    if uv:
        commands.append([uv, "pip", "install", "--python", sys.executable, PACKAGE])
    for command in commands:
        print("running:", " ".join(command), flush=True)
        try:
            if subprocess.call(command) == 0:
                return True
        except OSError as e:
            print(f"  {e}")
    return False


def shipped(cuda_device=0, backend=None):
    """The cubin of the path tracer's kernels, compiled ahead of time, that it loads on the CUDA device without
    NVRTC: its path in the pytinydiffsim-cubins package, which the wheels require (or its name, if built into
    pytinyopengl3). An empty string if there is none."""
    if backend is None:
        import pytinyopengl3 as backend
    return backend.path_tracer_cubin(cuda_device) if hasattr(backend, "path_tracer_cubin") else ""


def ensure(ask=True, cuda_device=0, backend=None):
    """Whether the path tracer has its kernels on the CUDA device: a cubin for its GPU (the wheels require the
    pytinydiffsim-cubins package), or else NVRTC loads to compile them. If not: with ask and a terminal, asks
    whether to pip install nvidia-cuda-nvrtc-cu12 and does, else says how to get NVRTC."""
    if shipped(cuda_device, backend) or not error(backend):
        return True
    print(f"The path tracer needs NVRTC, CUDA's run-time compiler, which is not installed. It comes with the CUDA\n"
          f"toolkit, or from pip as {PACKAGE} (about 90 MB): pip install \"pytinydiffsim[cuda]\" adds it.",
          flush=True)
    if not (ask and sys.stdin is not None and sys.stdin.isatty()):
        return False
    try:
        answer = input(f"Install {PACKAGE} with pip now? [y/N] ")
    except EOFError:
        return False
    if answer.strip().lower() not in ("y", "yes"):
        return False
    if not install():
        print(f"Installing {PACKAGE} failed.")
        return False
    library = find_pip_nvrtc()
    if library:
        os.environ["TDS_NVRTC_LIBRARY"] = library
    message = error(backend)
    if message:
        print(f"NVRTC still does not load: {message.splitlines()[0]}")
        return False
    print(f"NVRTC: {library or 'installed'}")
    return True
