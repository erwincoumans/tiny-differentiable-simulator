"""NVRTC, CUDA's run-time compiler, which pytinyopengl3's path tracer compiles its kernels with.

The wheels require the pytinydiffsim-cubins package, the kernels compiled for each GPU architecture of CUDA 13,
which pytinyopengl3 finds by itself: NVRTC is needed only for other GPUs, for drivers older than CUDA 13, and for
builds from source. It comes with the CUDA toolkit, or from pip as NVIDIA's nvidia-cuda-nvrtc-cu12 package, which
pip install "pytinydiffsim[cuda]" adds and pytinyopengl3 finds by itself. ensure() checks that there is a cubin
for the GPU or NVRTC loads and, if neither, asks whether to pip install that package:

    import pytinyopengl3_nvrtc
    if not pytinyopengl3_nvrtc.ensure():    # asks first (if there is a terminal to ask in)
        print("no path tracing")

Before it compiles them, ensure() looks for this build's kernels in the pytinydiffsim-cubins releases on PyPI
(download_cubin): a cubin's name holds a hash of the kernels' source, so a build from source whose kernels are a
release's loads that release's cubin, which it keeps in the path tracer's cache.

TDS_NVRTC_LIBRARY, if set, is the NVRTC library to load.
"""

import glob
import importlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import time
import urllib.request
import zlib

PACKAGE = "nvidia-cuda-nvrtc-cu12"
CUBINS_PACKAGE = "pytinydiffsim-cubins"
CUBINS_INDEX = "https://pypi.org/pypi/pytinydiffsim-cubins/json"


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


def compile_message(cuda_device=0, backend=None):
    """The line the path tracer prints before it compiles its kernels with NVRTC on the CUDA device (at its first
    frame, for about a minute), to show while waiting: an empty string if it loads a cubin instead, compiled ahead
    of time or by NVRTC before."""
    if backend is None:
        import pytinyopengl3 as backend
    return backend.path_tracer_compile_message(cuda_device) if hasattr(backend, "path_tracer_compile_message") else ""


def _request(url, start=None, end=None, timeout=20):
    """urlopen of url, of bytes start to end (end excluded) if given."""
    headers = {"User-Agent": "pytinyopengl3", "Accept": "*/*"}
    if start is not None:
        headers["Range"] = f"bytes={start}-{end - 1}"
    response = urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=timeout)
    if start is not None and response.status != 206:
        response.close()
        raise OSError(f"{url}: the server sends no byte ranges")
    return response


def _wheel_members(url, size):
    """The members of the wheel (a zip file) at url of size bytes, read from its central directory without
    downloading the rest: {name: (offset of its local header, compressed size, size, method, CRC-32)}."""
    tail = min(size, 1 << 16)
    with _request(url, size - tail, size) as response:
        data = response.read()
    end = data.rfind(b"PK\x05\x06")
    if end < 0 or end + 22 > len(data):
        raise OSError(f"{url}: no zip directory")
    count, dir_size, dir_offset = struct.unpack("<HII", data[end + 10:end + 20])
    if dir_offset < size - tail:
        with _request(url, dir_offset, dir_offset + dir_size) as response:
            directory = response.read()
    else:
        directory = data[dir_offset - (size - tail):dir_offset - (size - tail) + dir_size]
    members, pos = {}, 0
    for _ in range(count):
        if directory[pos:pos + 4] != b"PK\x01\x02":
            raise OSError(f"{url}: a broken zip directory")
        method, = struct.unpack("<H", directory[pos + 10:pos + 12])
        crc, packed, unpacked, name_len, extra_len, comment_len = struct.unpack(
            "<IIIHHH", directory[pos + 16:pos + 34])
        offset, = struct.unpack("<I", directory[pos + 42:pos + 46])
        name = directory[pos + 46:pos + 46 + name_len].decode("utf-8", "replace")
        members[name] = (offset, packed, unpacked, method, crc)
        pos += 46 + name_len + extra_len + comment_len
    return members


def _wheel_member(url, member, on_progress=None, label=""):
    """The bytes of a member (from _wheel_members) of the wheel at url: only its own are downloaded."""
    offset, packed, unpacked, method, crc = member
    with _request(url, offset, offset + 30) as response:
        header = response.read()
    if header[:4] != b"PK\x03\x04":
        raise OSError(f"{url}: a broken zip member")
    name_len, extra_len = struct.unpack("<HH", header[26:30])
    start = offset + 30 + name_len + extra_len
    chunks, got, last = [], 0, 0.0
    with _request(url, start, start + packed) as response:
        while True:
            chunk = response.read(1 << 16)
            if not chunk:
                break
            chunks.append(chunk)
            got += len(chunk)
            if on_progress and time.monotonic() - last > 0.08:
                last = time.monotonic()
                on_progress(label, f"{got / (1 << 20):.1f} / {packed / (1 << 20):.1f} MB", got / max(1, packed))
    data = b"".join(chunks)
    if method == 8:
        data = zlib.decompress(data, -15)
    elif method != 0:
        raise OSError(f"{url}: zip compression {method}")
    if len(data) != unpacked or zlib.crc32(data) != crc:
        raise OSError(f"{url}: the download does not check out")
    return data


def _version_key(version):
    return [int(n) for n in re.findall(r"\d+", version)]


def download_cubin(cuda_device=0, backend=None, on_progress=None):
    """Looks in the pytinydiffsim-cubins releases on PyPI, the newest first, for a cubin of the path tracer's
    kernels for the CUDA device's GPU, and puts the first it finds in the path tracer's cache, where the path
    tracer finds it. A release's cubins serve only a build whose kernels are that release's: their names hold a
    hash of the kernels' source (see the backend's path_tracer_cubin_names). Reads only the wheels' directories,
    and the cubin. Its path, else an empty string. on_progress(heading, detail, fraction or None), if given, is
    called while it downloads."""
    if backend is None:
        import pytinyopengl3 as backend
    if not hasattr(backend, "path_tracer_cubin_names"):
        return ""
    names = backend.path_tracer_cubin_names(cuda_device)
    folder = backend.path_tracer_cubin_cache_dir()
    if not names or not folder:
        return ""
    heading = "Looking for the path tracer's kernels on PyPI"
    if on_progress:
        on_progress(heading, f"{CUBINS_PACKAGE}: {names[0]}", None)
    try:
        with _request(CUBINS_INDEX) as response:
            index = json.load(response)
        releases = index.get("releases") or {index["info"]["version"]: index.get("urls", [])}
        wheels = [(version, f) for version in sorted(releases, key=_version_key, reverse=True)
                  for f in releases[version] if f.get("filename", "").endswith(".whl")]
        for version, wheel in wheels:
            if on_progress:
                on_progress(heading, f"{CUBINS_PACKAGE} {version}: {names[0]}", None)
            members = {os.path.basename(n): m for n, m in _wheel_members(wheel["url"], wheel["size"]).items()}
            name = next((n for n in names if n in members), None)
            if name is None:
                continue
            print(f"TinyPathTracer: downloading {name} from {CUBINS_PACKAGE} {version} on PyPI", flush=True)
            data = _wheel_member(wheel["url"], members[name], on_progress,
                                 f"Downloading the path tracer's kernels ({CUBINS_PACKAGE} {version})")
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, name)
            with open(path + ".part", "wb") as f:
                f.write(data)
            os.replace(path + ".part", path)
            print(f"TinyPathTracer: cached it in {path}", flush=True)
            return path
        print(f"TinyPathTracer: no {CUBINS_PACKAGE} release on PyPI has this build's kernels ({names[0]})",
              flush=True)
    except Exception as e:  # offline, say: then NVRTC compiles them
        print(f"TinyPathTracer: could not look for the kernels on PyPI: {e}", flush=True)
    return ""


def ensure(ask=True, cuda_device=0, backend=None, download=True, on_progress=None):
    """Whether the path tracer has its kernels on the CUDA device: a cubin for its GPU (the wheels require the
    pytinydiffsim-cubins package), or else NVRTC loads to compile them. Before it would compile them (with
    download), looks for a cubin of them on PyPI (download_cubin, given on_progress). If there are none: with ask
    and a terminal, asks whether to pip install nvidia-cuda-nvrtc-cu12 and does, else says how to get NVRTC."""
    if shipped(cuda_device, backend):
        return True
    # it would compile them (it has not before), or cannot
    if download and (compile_message(cuda_device, backend) or error(backend)):
        if download_cubin(cuda_device, backend, on_progress):
            return True
    if not error(backend):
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
