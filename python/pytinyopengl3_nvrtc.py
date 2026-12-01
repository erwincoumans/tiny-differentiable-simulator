"""NVRTC, CUDA's run-time compiler, which pytinyopengl3's path tracer compiles its kernels with.

It comes with the CUDA toolkit, or from pip as NVIDIA's nvidia-cuda-nvrtc-cu12 package, which
pip install "pytinydiffsim[cuda]" adds and pytinyopengl3 finds by itself. ensure() checks that NVRTC loads and,
if it does not, asks whether to pip install that package:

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


def error():
    """An empty string if the path tracer can load NVRTC, else why it cannot."""
    import pytinyopengl3
    return pytinyopengl3.nvrtc_error()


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


def ensure(ask=True):
    """Whether NVRTC loads. If it does not: with ask and a terminal, asks whether to pip install
    nvidia-cuda-nvrtc-cu12 and does, else says how to get NVRTC."""
    if not error():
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
    message = error()
    if message:
        print(f"NVRTC still does not load: {message.splitlines()[0]}")
        return False
    print(f"NVRTC: {library or 'installed'}")
    return True
