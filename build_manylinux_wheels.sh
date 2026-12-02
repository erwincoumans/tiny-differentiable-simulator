#!/bin/bash
# Builds shareable pytinydiffsim wheels in a manylinux_2_28 container, one per Python version, and runs
# auditwheel repair on them. The result needs glibc >= 2.27; OpenGL, EGL and X11 are loaded at run time.
#
#   ./build_manylinux_wheels.sh [OUT_DIR]     # OUT_DIR defaults to ./wheelhouse
#
# Environment:
#   PYTHONS     CPython versions to build                    default: "cp311 cp312 cp313 cp314"
#   JOBS        how many of them build at once (each needs   default: all of them
#               up to about 4 GB of memory)
#   WORK_DIR    staging and build directory on a local disk  default: a new directory in $TMPDIR or /tmp
#   IMAGE       manylinux image                              default: quay.io/pypa/manylinux_2_28_<machine>
#   CCACHE_DIR  compiler cache, kept between runs            default: tds-manylinux-ccache in $TMPDIR or /tmp
#   DOCKER_ARGS more docker run options, such as --cpuset-cpus=0-21 to leave some cores free
#   NVRTC_VERSION  the nvidia-cuda-nvrtc package (pip) that     default: 13.4.92
#               compiles the path tracer's kernels
#   CUBIN_ARCHS the GPU architectures they are compiled for   default: "75 80 86 89 90 100 110 120"
#
# The path tracer's CUDA kernels, compiled for each GPU architecture of CUDA 13 (cubins, 2.4 to 3.6 MB each), come
# in a wheel of their own, pytinydiffsim-cubins (python/cubins_package), which the wheels require at their version,
# so that pytinyopengl3 does not compile them at run time (about a minute). It is pure (py3-none-any): one wheel
# serves every Python version and platform, so upload it once (twine upload --skip-existing, as the x86_64 and
# aarch64 builds both make it). A cubin also runs on the later GPUs of its major version: sm_86 on 8.7, 8.8 and
# 8.9, sm_100 on 10.3 and 10.7, sm_120 on 12.1. They compile at once, one process per architecture (about a minute:
# one kernel takes most of it), before the Python versions, with NVRTC from pip: no CUDA toolkit or GPU is needed.
# They are kept in the cache directory by NVRTC version and by a hash of the kernels' source, so that reruns
# compile them only when the kernels change.
#
# The wheels hold every extension setup.py builds, pytinydiffsim_ad and pytinykernels too, so the CppAD and
# CppADCodeGen submodules must be checked out (git submodule update --init third_party/CppAD
# third_party/CppADCodeGen). The other submodules are not needed.
#
# The Docker daemon runs as root, which an NFS home with root squash does not let read the checkout, so the
# tracked sources (with uncommitted edits, without untracked files) are copied to WORK_DIR first. The container
# sets up ccache as root, then builds as the calling user, so everything it writes stays removable without sudo.
# setuptools builds in the source tree, so each Python version builds in a copy of its own (hard links), and
# the versions build in parallel: each spends most of its time in a few large translation units (about 3
# minutes for all four on 16 cores). The cache mostly serves reruns: the versions share only the objects of
# the files that do not include Python.h (glad, stb, tinyxml2). Follow a build in $WORK_DIR/logs/<cpXY>.log.
set -euo pipefail

if [[ "${1:-}" == --in-container ]]; then
  # Inside the container, as root. The image has no ccache, so ccache 4 is built from source on the first run
  # (half a minute) and kept in the cache directory. It is put in front of gcc and g++ on PATH (masquerading),
  # since setuptools calls them directly. Then the build, as the calling user.
  ccache_version=4.11.3
  ccache_bin=/ccache/bin/ccache-$ccache_version-$(uname -m)
  if [[ ! -x $ccache_bin ]]; then
    echo "building ccache $ccache_version"
    { dnf -y -q install libzstd-devel &&
      curl -fsSL "https://github.com/ccache/ccache/releases/download/v$ccache_version/ccache-$ccache_version.tar.gz" |
        tar -xz -C /tmp &&
      cmake -S "/tmp/ccache-$ccache_version" -B /tmp/ccache-build -DCMAKE_BUILD_TYPE=Release -DENABLE_TESTING=OFF \
        -DENABLE_DOCUMENTATION=OFF -DREDIS_STORAGE_BACKEND=OFF -DHTTP_STORAGE_BACKEND=OFF &&
      cmake --build /tmp/ccache-build -j"$(nproc)" &&
      install -D -m 755 /tmp/ccache-build/ccache "$ccache_bin" &&
      chown -R "$HOST_UID:$HOST_GID" /ccache/bin; } > /tmp/ccache-build.log 2>&1 ||
      { tail -20 /tmp/ccache-build.log; echo "warning: could not build ccache, building without it" >&2; }
  fi
  if [[ -x $ccache_bin ]]; then
    install -m 755 "$ccache_bin" /usr/local/bin/ccache
    mkdir -p /usr/local/ccache-bin
    for compiler in cc c++ gcc g++; do ln -sf /usr/local/bin/ccache "/usr/local/ccache-bin/$compiler"; done
  fi
  exec setpriv --reuid="$HOST_UID" --regid="$HOST_GID" --clear-groups "$0" --build
fi

if [[ "${1:-}" == --build-one ]]; then
  # One Python version, in /work/build/<cpXY>, a copy of the staged sources: setuptools writes build/ and the
  # egg-info next to setup.py.
  py=$2
  rm -rf "/work/build/$py"
  mkdir -p /work/build
  cp -al /work/src "/work/build/$py"
  cd "/work/build/$py"
  # The image's Pythons were built with -g, which setuptools passes on: the extensions would hold 300 MB of
  # debug information. setuptools >= 72 replaces the interpreter's CFLAGS with $CFLAGS for C and with $CXXFLAGS
  # for C++, older ones append $CFLAGS to them, so both are set to the interpreter's flags, -g0 last.
  flags="$("/opt/python/$py-$py/bin/python" -c 'import sysconfig; print(sysconfig.get_config_var("CFLAGS"))') -g0"
  export CFLAGS=$flags CXXFLAGS=$flags
  if "/opt/python/$py-$py/bin/pip" wheel -v --no-deps -w /work/dist . > "/work/logs/$py.log" 2>&1; then
    echo "=== $py built $(date +%T)"
  else
    echo "=== $py FAILED $(date +%T), the end of logs/$py.log:"
    tail -40 "/work/logs/$py.log"
    exit 1
  fi
  exit 0
fi

if [[ "${1:-}" == --build ]]; then
  # /work holds src/ (the staged sources), and gets build/, logs/, dist/ and wheelhouse/; /ccache is CCACHE_DIR.
  export HOME=/work/home PIP_CACHE_DIR=/work/pip-cache
  if command -v ccache >/dev/null; then
    # BASEDIR keeps each version's build tree (/work/build/<cpXY>) out of the hashes.
    export PATH=/usr/local/ccache-bin:$PATH CCACHE_DIR=/ccache CCACHE_BASEDIR=/work CCACHE_MAXSIZE=5G
    ccache -z >/dev/null
  fi
  rm -rf /work/dist /work/wheelhouse /work/logs
  mkdir -p "$HOME" /work/dist /work/wheelhouse /work/logs

  # The path tracer's cubins (see the top), staged in a copy of the pytinydiffsim-cubins package, which the wheels
  # require (setup.py, $PYTINYDIFFSIM_REQUIRE_CUBINS) and which is built after them, at their version.
  first_py=${PYTHONS%% *}
  nvrtc_dir=/ccache/nvrtc/$NVRTC_VERSION-$(uname -m)
  if [[ ! -f $nvrtc_dir/.complete ]]; then
    echo "=== installing nvidia-cuda-nvrtc==$NVRTC_VERSION"
    rm -rf "$nvrtc_dir"
    "/opt/python/$first_py-$first_py/bin/python" -m pip install -q --disable-pip-version-check --no-deps \
      --target "$nvrtc_dir" "nvidia-cuda-nvrtc==$NVRTC_VERSION"
    touch "$nvrtc_dir/.complete"
  fi
  nvrtc=$(find "$nvrtc_dir/nvidia" -name 'libnvrtc.so.*' ! -name '*builtins*' | sort | tail -1)
  g++ -std=c++17 -O2 -I/work/src/src /work/src/src/visualizer/opengl/tools/tiny_path_tracer_cubins.cpp \
    -o /work/tiny_path_tracer_cubins -ldl
  cubins=/ccache/pathtracer-cubins/$NVRTC_VERSION
  mkdir -p "$cubins"
  echo "=== the path tracer's cubins for $CUBIN_ARCHS (NVRTC $NVRTC_VERSION), all at once, from $(date +%T)"
  printf '%s\n' $CUBIN_ARCHS |
    TDS_NVRTC_LIBRARY=$nvrtc xargs -P "$(wc -w <<< "$CUBIN_ARCHS")" -I{} /work/tiny_path_tracer_cubins "$cubins" {}
  rm -rf /work/cubins-package
  cp -r /work/src/python/cubins_package /work/cubins-package
  cubin_names=()
  for arch in $CUBIN_ARCHS; do
    cubin_names+=("$(/work/tiny_path_tracer_cubins --name "$arch")")
    cp "$cubins/${cubin_names[-1]}" /work/cubins-package/pytinydiffsim_cubins/
  done
  export PYTINYDIFFSIM_REQUIRE_CUBINS=1

  echo "=== $PYTHONS, $JOBS at a time, from $(date +%T)"
  printf '%s\n' $PYTHONS | xargs -P "$JOBS" -I{} "$0" --build-one {}
  for whl in /work/dist/*.whl; do
    auditwheel repair "$whl" --plat "$PLAT" -w /work/wheelhouse
  done
  # the cubins' wheel, at the wheels' version
  wheels=(/work/wheelhouse/pytinydiffsim-*.whl)
  version=$(basename "${wheels[0]}" | cut -d- -f2)
  if PYTINYDIFFSIM_VERSION=$version "/opt/python/$first_py-$first_py/bin/pip" wheel -v --no-deps \
      -w /work/wheelhouse /work/cubins-package > /work/logs/cubins.log 2>&1; then
    echo "=== pytinydiffsim-cubins $version built"
  else
    echo "=== pytinydiffsim-cubins FAILED, the end of logs/cubins.log:"
    tail -40 /work/logs/cubins.log
    exit 1
  fi
  # it has a cubin for each architecture, and each wheel requires it
  "/opt/python/$first_py-$first_py/bin/python" - "$version" "${cubin_names[@]}" <<'EOF'
import glob, os, sys, zipfile
version, names = sys.argv[1], sys.argv[2:]
cubins = glob.glob(f"/work/wheelhouse/pytinydiffsim_cubins-{version}-py3-none-any.whl")
if len(cubins) != 1:
    sys.exit(f"there is no pytinydiffsim_cubins-{version}-py3-none-any.whl")
missing = sorted(set("pytinydiffsim_cubins/" + n for n in names) - set(zipfile.ZipFile(cubins[0]).namelist()))
if missing:
    sys.exit(f"{os.path.basename(cubins[0])} lacks {' '.join(missing)}")
print(f"{os.path.basename(cubins[0])}: {len(names)} cubins, {os.path.getsize(cubins[0]) / 1e6:.1f} MB")
requirement = f"Requires-Dist: pytinydiffsim-cubins=={version}"
for whl in sorted(glob.glob("/work/wheelhouse/pytinydiffsim-*.whl")):
    z = zipfile.ZipFile(whl)
    metadata = z.read(next(n for n in z.namelist() if n.endswith(".dist-info/METADATA"))).decode()
    if not any(line == requirement or line.startswith(requirement + ";") for line in metadata.splitlines()):
        sys.exit(f"{os.path.basename(whl)} does not require pytinydiffsim-cubins=={version}")
    print(f"{os.path.basename(whl)}: {os.path.getsize(whl) / 1e6:.1f} MB, requires pytinydiffsim-cubins=={version}")
EOF
  if command -v ccache >/dev/null; then ccache -s; fi
  exit 0
fi

SCRIPT=$(realpath "${BASH_SOURCE[0]}")
ROOT=$(git -C "$(dirname "$SCRIPT")" rev-parse --show-toplevel)
OUT=$(realpath -m "${1:-wheelhouse}")
MACHINE=$(uname -m)
PLAT=manylinux_2_28_$MACHINE
IMAGE=${IMAGE:-quay.io/pypa/$PLAT}
PYTHONS=${PYTHONS:-cp311 cp312 cp313 cp314}
JOBS=${JOBS:-$(wc -w <<< "$PYTHONS")}
NVRTC_VERSION=${NVRTC_VERSION:-13.4.92}
CUBIN_ARCHS=${CUBIN_ARCHS:-75 80 86 89 90 100 110 120}
WORK=${WORK_DIR:-$(mktemp -d "${TMPDIR:-/tmp}/tds-manylinux.XXXXXX")}
CCACHE=${CCACHE_DIR:-${TMPDIR:-/tmp}/tds-manylinux-ccache}
SUBMODULES=(third_party/CppAD third_party/CppADCodeGen)
for submodule in "${SUBMODULES[@]}"; do
  if [[ ! -d "$ROOT/$submodule/include" ]]; then
    echo "$submodule is not checked out: git submodule update --init ${SUBMODULES[*]}" >&2
    exit 1
  fi
done
mkdir -p "$WORK/src" "$CCACHE"

echo "staging sources from $ROOT in $WORK/src"
# The superproject's tracked files, but not its submodules (git ls-files names each as a directory, which tar
# would copy whole), then the files of the two submodules the build needs.
{
  git -C "$ROOT" ls-files -z |
    grep -zvxF -f <(git -C "$ROOT" config -f .gitmodules --get-regexp '\.path$' | cut -d' ' -f2)
  for submodule in "${SUBMODULES[@]}"; do
    git -C "$ROOT/$submodule" ls-files -z | sed -z "s|^|$submodule/|"
  done
} | (cd "$ROOT" && tar --null -T - -cf -) | tar -xf - -C "$WORK/src"
cp "$SCRIPT" "$WORK/build_manylinux_wheels.sh"

echo "building $PYTHONS for $PLAT"
# shellcheck disable=SC2086
docker run --rm ${DOCKER_ARGS:-} -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  -e PYTHONS="$PYTHONS" -e JOBS="$JOBS" -e PLAT="$PLAT" -e NVRTC_VERSION="$NVRTC_VERSION" -e CUBIN_ARCHS="$CUBIN_ARCHS" \
  -v "$WORK:/work" -v "$CCACHE:/ccache" \
  "$IMAGE" /work/build_manylinux_wheels.sh --in-container

mkdir -p "$OUT"
cp -v "$WORK"/wheelhouse/*.whl "$OUT/"
echo "wheels in $OUT; staging and build directories left in $WORK (rm -rf it when done)"
