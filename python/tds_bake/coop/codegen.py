"""Generated preamble of the Newton engine's CUDA kernel: the model's sizes and tables as compile-time constants.

The kernel body is shared with C++ (CPU, WebAssembly) and lives in TDS's src/newton/newton_kernel.h: one world per warp,
every stage split over the 32 lanes (bodies level by level, dofs, contact candidates compacted by a ballot, constraint
rows, the pairs of the tree-sparse factorization). source() puts the preamble (NW_STATIC_MODEL) in front of it, which
newton_cuda.hpp does the same way from C++ (newton_codegen.hpp). See the header for the MuJoCo definitions it follows.
"""

from __future__ import annotations

import os

import numpy as np

KERNEL = "coop_step"
_HEADER = "newton_kernel.h"


def kernel_header():
    """Text of src/newton/newton_kernel.h: next to this file in a wheel, else in the TDS source tree."""
    here = os.path.dirname(os.path.abspath(__file__))
    for path in (os.path.join(here, _HEADER), os.path.join(here, "..", "..", "..", "src", "newton", _HEADER)):
        if os.path.exists(path):
            with open(path) as f:
                return f.read()
    raise FileNotFoundError(f"{_HEADER} not found next to {here} or in TDS's src/newton")


def _f(x):
    x = float(np.float32(np.clip(x, -3e38, 3e38)))
    return "%.8ef" % x  # 9 significant digits: float32 round-trips


def _arr_f(name, a):
    a = np.asarray(a, np.float64).ravel()
    return f"__device__ const float {name}[{max(len(a), 1)}] = {{{', '.join(_f(v) for v in a) or '0.f'}}};"


def _arr_i(name, a, typ="int", space="__device__ const"):
    a = np.asarray(a).ravel()
    return f"{space} {typ} {name}[{max(len(a), 1)}] = {{{', '.join(str(int(v)) for v in a) or '0'}}};"


def _packed_lists(c):
    """Index lists of the tree-sparse kernels, packed 10 bits per index (NM <= 1024):
    factor pairs of every k: dst (i,j) | src (k,i) << 10 | src (k,j) << 20 for ancestors i of k and j of i (or j = i);
    columns: the entries (i, j) of the strict descendants i of every j: entry | i << 10;
    mat-vec rows: the entries of row i and of column i (the symmetric half): entry | column << 10."""
    assert c.nm <= 1023 and c.maxd <= 32 and c.nv <= 64, "Newton engine: M nnz <= 1023, dof chains <= 32, nv <= 64"
    idx = lambda i, j: c.m_adr[i] + c.dof_depth[i] - c.dof_depth[j]  # noqa: E731
    fp, fpadr = [], [0] * (c.nv + 1)
    for k in range(c.nv):
        dk, ch = c.dof_depth[k], c.dof_chain[k]
        for ti in range(dk):
            for tj in range(ti + 1):
                i, j = ch[ti], ch[tj]
                fp.append(idx(i, j) | idx(k, i) << 10 | idx(k, j) << 20)
        fpadr[k + 1] = len(fp)
    cl = [int(e) | int(c.m_row[e]) << 10 for e in c.mcol_ent] if c.mcol_adr[-1] > 0 else [0]
    mv, mvadr = [], [0]
    for i in range(c.nv):
        a, d = c.m_adr[i], c.dof_depth[i]
        mv += [int(a + t) | int(c.m_col[a + t]) << 10 for t in range(d + 1)]
        mv += [int(e) | int(c.m_row[e]) << 10 for e in c.mcol_ent[c.mcol_adr[i]:c.mcol_adr[i + 1]]]
        mvadr.append(len(mv))
    return fp or [0], fpadr, cl, mv, mvadr


def tables(c):
    """The model as device arrays."""
    nb = c.nb
    cand = c.cand
    children = [[k for k in range(nb) if c.body_parent[k] == b] for b in range(nb)]
    ch_adr = np.cumsum([0] + [len(x) for x in children])
    ch = [k for x in children for k in x] or [0]
    dof_act = np.full(c.nv, -1)
    for a in range(c.nu):
        assert dof_act[c.act_dof[a]] < 0, "coop engine: one actuator per dof"
        dof_act[c.act_dof[a]] = a
    fp, fpadr, cl, mv, mvadr = _packed_lists(c)
    mask = np.asarray(c.body_mask, np.uint64)
    bmask = np.stack([mask & np.uint64(0xFFFFFFFF), mask >> np.uint64(32)], 1).astype(np.uint32)  # 2 words per body
    lines = [
        _arr_i("C_madr", c.m_adr, space="__constant__"), _arr_i("C_ddepth", c.dof_depth, space="__constant__"),
        _arr_i("C_fpadr", fpadr, space="__constant__"), _arr_i("C_mcadr", c.mcol_adr, space="__constant__"),
        _arr_i("T_fp", fp), _arr_i("T_cl", cl), _arr_i("T_mv", mv), _arr_i("T_mvadr", mvadr),
        _arr_i("T_mrow", c.m_row), _arr_i("T_mcol", c.m_col),
        _arr_i("T_bparent", c.body_parent), _arr_i("T_bdepth", c.body_depth), _arr_i("T_jtype", c.jnt_type),
        _arr_i("T_bqadr", c.body_qposadr), _arr_i("T_bdadr", c.body_dofadr), _arr_i("T_blast", c.body_last),
        _arr_i("T_chadr", ch_adr), _arr_i("T_ch", ch), _arr_i("T_bmask", bmask, "unsigned"),
        _arr_f("T_bpos", c.body_pos), _arr_f("T_bquat", c.body_quat), _arr_f("T_jaxis", c.jnt_axis), _arr_f("T_jpos", c.jnt_pos),
        _arr_f("T_bmass", c.body_mass), _arr_f("T_bipos", c.body_ipos), _arr_f("T_binert", c.body_inertia),
        _arr_i("T_dbody", c.dof_body), _arr_i("T_dchain", c.dof_chain), _arr_i("T_dact", dof_act),
        _arr_f("T_darm", c.dof_armature), _arr_f("T_ddamp", c.dof_damping), _arr_f("T_dinvw", c.dof_invweight0),
        _arr_i("T_aqpos", c.act_qpos), _arr_f("T_again", c.act_gain), _arr_f("T_agear", c.act_gear),
        _arr_f("T_abias", c.act_bias), _arr_f("T_actrl", c.act_ctrlrange), _arr_f("T_afrc", c.act_forcerange),
        _arr_i("T_lqpos", c.lim_qpos), _arr_i("T_ldof", c.lim_dof), _arr_f("T_lrange", c.lim_range), _arr_f("T_lmargin", c.lim_margin),
        _arr_f("T_lsolref", c.lim_solref), _arr_f("T_lsolimp", c.lim_solimp),
        _arr_i("T_cbody", [x["body"] for x in cand]), _arr_i("T_ckind", [x["kind"] for x in cand]),
        _arr_f("T_cpos", [x["pos"] for x in cand]), _arr_f("T_crad", [x["radius"] for x in cand]),
        _arr_f("T_caxis", [x["axis"] for x in cand]), _arr_f("T_cinvw", [x["invweight"] for x in cand]),
        _arr_f("T_cfric", [x["friction"] for x in cand]), _arr_f("T_cmargin", [x["margin"] for x in cand]), _arr_f("T_cgap", [x["gap"] for x in cand]),
        _arr_f("T_csolref", [x["solref"] for x in cand]), _arr_f("T_csolimp", [x["solimp"] for x in cand]),
        _arr_f("T_plane", list(c.plane_normal) + list(c.plane_pos)), _arr_f("T_grav", c.gravity),
    ]
    return "\n".join(lines)


def source(c, worlds_per_block=2, max_contacts=None):
    """The kernel text for CoopModel c."""
    maxcon = int(max_contacts or c.max_contacts)
    defs = dict(NB=c.nb, NV=c.nv, NQ=c.nq, NU=max(c.nu, 1), NUA=c.nu, NL=c.nl, NC=c.nc, NM=c.nm, MAXD=c.maxd, MAXDEPTH=c.maxdepth,
                MAXCON=maxcon, WPB=worlds_per_block, FREEROOT=int(c.free), IMPLICIT=int(c.implicit), ITERATIONS=c.iterations)
    head = "\n".join(f"#define {k} {v}" for k, v in defs.items())
    head += f"\n#define DT {_f(c.timestep)}\n#define TOLERANCE {_f(c.tolerance)}\n#define IMPRATIO {_f(c.impratio)}\n"
    return head + "\n" + tables(c) + "\n#define NW_STATIC_MODEL 1\n" + kernel_header()
