"""Compile the cooperative engine's kernel with NVRTC and run it on torch tensors (cuda-python driver API).

    k = CoopKernel(model)                       # model: tds_bake.coop.model.CoopModel
    k.step(qpos, qvel, ws, ctrl, fric, substeps)  # (rows, n) float32 CUDA tensors, updated in place (fric: (n,) or None)
"""

from __future__ import annotations

import ctypes
import hashlib
import os

from . import codegen

CACHE = os.path.join(os.path.expanduser(os.environ.get("TDS_BAKE_CACHE", "~/.cache/tds_bake")), "coop")


def _ok(res):
    err, *rest = res if isinstance(res, tuple) else (res,)
    if int(err) != 0:
        raise RuntimeError(f"CUDA error {err}")
    return rest[0] if len(rest) == 1 else rest


def compile_cubin(src, arch, fast_math=False, name="coop"):
    """CUBIN bytes of the kernel text (cached by the hash of text and options)."""
    from cuda.bindings import nvrtc

    opts = [f"--gpu-architecture=sm_{arch}".encode(), b"-std=c++17", b"-default-device", b"-lineinfo"]
    if fast_math:
        opts.append(b"--use_fast_math")
    key = hashlib.sha256(src.encode() + b"|".join(opts)).hexdigest()[:20]
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, f"{name}-{key}.cubin")
    if os.path.exists(path):
        return open(path, "rb").read(), path
    with open(os.path.join(CACHE, f"{name}-{key}.cu"), "w") as f:
        f.write(src)
    prog = _ok(nvrtc.nvrtcCreateProgram(src.encode(), b"coop.cu", 0, [], []))
    err = nvrtc.nvrtcCompileProgram(prog, len(opts), opts)[0]
    size = _ok(nvrtc.nvrtcGetProgramLogSize(prog))
    log = b" " * size
    nvrtc.nvrtcGetProgramLog(prog, log)
    if int(err) != 0:
        raise RuntimeError("NVRTC failed:\n" + log.decode(errors="replace"))
    size = _ok(nvrtc.nvrtcGetCUBINSize(prog))
    cubin = b" " * size
    _ok(nvrtc.nvrtcGetCUBIN(prog, cubin))
    with open(path, "wb") as f:
        f.write(cubin)
    return cubin, path


class CoopKernel:
    def __init__(self, model, worlds_per_block=2, max_contacts=None, fast_math=False, device=0):
        import torch
        from cuda.bindings import driver as cu

        torch.cuda.init()
        torch.zeros(1, device=f"cuda:{device}")  # the primary context
        _ok(cu.cuInit(0))
        dev = _ok(cu.cuDeviceGet(device))
        ctx = _ok(cu.cuDevicePrimaryCtxRetain(dev))
        _ok(cu.cuCtxSetCurrent(ctx))
        ma = _ok(cu.cuDeviceGetAttribute(cu.CUdevice_attribute.CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR, dev))
        mi = _ok(cu.cuDeviceGetAttribute(cu.CUdevice_attribute.CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR, dev))
        self.model, self.wpb = model, int(worlds_per_block)
        self.source = codegen.source(model, self.wpb, max_contacts)
        self.cubin, self.path = compile_cubin(self.source, f"{ma}{mi}", fast_math)
        self.module = _ok(cu.cuModuleLoadData(self.cubin))
        self.func = _ok(cu.cuModuleGetFunction(self.module, codegen.KERNEL.encode()))
        A = cu.CUfunction_attribute
        self.regs = _ok(cu.cuFuncGetAttribute(A.CU_FUNC_ATTRIBUTE_NUM_REGS, self.func))
        self.smem = _ok(cu.cuFuncGetAttribute(A.CU_FUNC_ATTRIBUTE_SHARED_SIZE_BYTES, self.func))
        self.local = _ok(cu.cuFuncGetAttribute(A.CU_FUNC_ATTRIBUTE_LOCAL_SIZE_BYTES, self.func))
        self._cu, self._torch = cu, torch

    def __repr__(self):
        return f"CoopKernel({self.wpb} worlds per block, {self.regs} registers, {self.smem} B shared, {self.local} B local per thread)"

    def step(self, qpos, qvel, ws, ctrl, fric=None, substeps=1, out=None, stats=None):
        """One launch: ``substeps`` steps of every world. qpos (nq, n), qvel / ws (nv, n), ctrl (nu, n) float32 CUDA tensors
        (rows of equal stride); out = (qpos, qvel, ws) to write elsewhere (default: in place); stats: (8, n) float32 tensor
        of per-world counters (codegen step: phase clocks, Newton iterations, rows, line-search evaluations) or None."""
        torch, cu = self._torch, self._cu
        n, stride = qpos.shape[1], qpos.stride(0)
        for t in (qpos, qvel, ws, ctrl):
            assert t.dtype == torch.float32 and t.is_cuda and t.stride(1) == 1 and t.stride(0) == stride
        qo, vo, wo = out or (qpos, qvel, ws)
        ptr = lambda t: ctypes.c_void_p(t.data_ptr() if t is not None else 0)  # noqa: E731
        args = (ctypes.c_int(n), ctypes.c_int(stride), ptr(qpos), ptr(qvel), ptr(ws), ptr(ctrl), ptr(fric), ptr(qo), ptr(vo), ptr(wo),
                ctypes.c_int(substeps), ptr(stats))
        params = (ctypes.c_void_p * len(args))(*[ctypes.addressof(a) for a in args])
        grid = (n + self.wpb - 1) // self.wpb
        stream = torch.cuda.current_stream().cuda_stream
        _ok(cu.cuLaunchKernel(self.func, grid, 1, 1, 32 * self.wpb, 1, 1, 0, stream, ctypes.addressof(params), 0))
