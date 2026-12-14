// MuJoCo-style step of one articulated world on a ground plane: the shared core of the TDS Newton engine.
//
// One source for every target. CUDA runs a world on a warp of 32 lanes (tds_bake/coop from Python, newton_cuda.hpp from
// C++, both through NVRTC). The CPU (and WebAssembly) runs it with one lane (newton_cpu.hpp). Parallel work is written as
// loops `for (i = lane; i < n; i += NW_LANES)` between NW_SYNC() barriers, so one lane does all of it on the CPU. Where the
// warp and the CPU want different algorithms (the tree-sparse factor and solve, the Hessian and J' f), both are here.
//
// Two ways to see the model:
//   NW_STATIC_MODEL defined (NVRTC): a generated preamble defines the sizes (NV, NB, ...) as literals and the tables
//     (C_madr, T_fp, ...) as device arrays, so loop bounds and the shared-memory layout are compile-time constants.
//   otherwise: struct nw_model holds the sizes and pointers to the same tables (newton_model.hpp builds them), and the
//     shared-memory struct is sized by the capacities NW_CAP_*.
// The kernel reads the tables through the same names in both: the macros below map them onto `md` at run time.
//
// MuJoCo's definitions throughout (mujoco_warp/_src, MuJoCo's engine_*.c): mj_kinematics, mj_comPos, mj_crb, mj_comVel,
// mj_rne, position actuators, plane-sphere and plane-capsule contacts and their frames, pyramidal contact rows and limit
// rows with solref / solimp, the primal Newton solver (mj_solNewton: cost, gradient, Hessian M + J'DJ, termination) and
// the implicitfast integrator. The line search is exact (the cost along the search direction is a convex piecewise
// quadratic): it finds the minimizer MuJoCo's iterative search approximates.
//
// Kept portable for a later WGSL port: 32-bit integers and floats only, no recursion, no lambdas, fixed-size arrays.

#ifndef NW_NEWTON_KERNEL_H
#define NW_NEWTON_KERNEL_H

// ------------------------------------------------------------------------------------------------ targets
#if defined(__CUDACC__) || defined(__CUDACC_RTC__)
#define NW_CUDA 1
#define NW_FN __device__ __forceinline__
#define NW_FN_CALL __device__
#define NW_LANES 32
#define NW_SYNC() __syncwarp()
#define NW_BALLOT(p) __ballot_sync(0xffffffffu, (p))
#define NW_ANY(p) __any_sync(0xffffffffu, (p))
#define NW_POPC(x) __popc(x)
#define NW_RCP(x) __fdividef(1.f, (x))  // MUFU.RCP: __frcp_rn (correct rounding) costs ~110 cycles a factor step
#define NW_SINCOS(a, s, c) sincosf((a), (s), (c))
#define NW_CLOCK() clock64()
typedef long long nw_clock_t;
NW_FN float nw_wsum(float v) {  // warp sum, the same bits in every lane (lane 0's)
  for (int o = 16; o > 0; o >>= 1) v += __shfl_xor_sync(0xffffffffu, v, o);
  return __shfl_sync(0xffffffffu, v, 0);
}
#else
#include <math.h>
#define NW_FN inline
#define NW_FN_CALL inline
#define NW_LANES 1
#define NW_SYNC() ((void)0)
#define NW_BALLOT(p) ((p) ? 1u : 0u)
#define NW_ANY(p) (p)
#define NW_POPC(x) ((int)((x) & 1u))  // one lane: a mask is 0 or 1
#define NW_RCP(x) (1.f / (x))
#define NW_SINCOS(a, s, c) (*(s) = sinf(a), *(c) = cosf(a))
#define NW_CLOCK() 0
typedef long long nw_clock_t;
inline float nw_wsum(float v) { return v; }
#endif
NW_FN int nw_imin(int a, int b) { return a < b ? a : b; }

// ------------------------------------------------------------------------------------------------ the model
#ifdef NW_STATIC_MODEL
struct nw_model {};  // everything is in the preamble's constants
#define CAP_NB NB
#define CAP_NV NV
#define CAP_NQ NQ
#define CAP_NU NU
#define CAP_NL NL
#define CAP_NM NM
#define CAP_MAXD MAXD
#define CAP_MAXCON MAXCON
#else
#ifndef NW_CAP_NB
#define NW_CAP_NB 64
#define NW_CAP_NV 64
#define NW_CAP_NU 64
#define NW_CAP_NM 1023
#define NW_CAP_MAXD 32
#define NW_CAP_MAXCON 64
#endif
#define CAP_NB NW_CAP_NB
#define CAP_NV NW_CAP_NV
#define CAP_NQ (NW_CAP_NV + 1)
#define CAP_NU NW_CAP_NU
#define CAP_NL NW_CAP_NV
#define CAP_NM NW_CAP_NM
#define CAP_MAXD NW_CAP_MAXD
#define CAP_MAXCON NW_CAP_MAXCON
// The tables of newton_model.hpp (NewtonModel::view), by the names of the generated preamble.
struct nw_model {
  int nb, nv, nq, nu, nl, nc, nm, maxd, maxdepth, maxcon, implicit, iterations;
  float dt, tolerance, impratio;
  // tree-sparse matrices: row k of the lower triangle at madr[k], dof depth, factor pairs, columns, mat-vec lists
  const int *madr, *ddepth, *fpadr, *mcadr, *fp, *cl, *mv, *mvadr, *mrow, *mcol;
  // bodies (topological order), their joint, inertia, children and the dofs that move them
  const int *bparent, *bdepth, *jtype, *bqadr, *bdadr, *blast, *chadr, *ch;
  const unsigned *bmask;  // 2 words per body: bit k is set if dof k moves it
  const float *bpos, *bquat, *jaxis, *jpos, *bmass, *bipos, *binert;
  // dofs
  const int *dbody, *dchain, *dact;
  const float *darm, *ddamp, *dinvw;
  // actuators on joints, limits
  const int *aqpos, *lqpos, *ldof;
  const float *again, *agear, *abias, *actrl, *afrc, *lrange, *lmargin, *lsolref, *lsolimp;
  // contact candidates (spheres and capsule ends) against the plane
  const int *cbody, *ckind;
  const float *cpos, *crad, *caxis, *cinvw, *cfric, *cmargin, *cgap, *csolref, *csolimp;
  const float *plane, *grav;  // plane: normal, point
};
#define NB (md.nb)
#define NV (md.nv)
#define NQ (md.nq)
#define NUA (md.nu)
#define NL (md.nl)
#define NC (md.nc)
#define NM (md.nm)
#define MAXD (md.maxd)
#define MAXDEPTH (md.maxdepth)
#define MAXCON (md.maxcon)
#define IMPLICIT (md.implicit)
#define ITERATIONS (md.iterations)
#define DT (md.dt)
#define TOLERANCE (md.tolerance)
#define IMPRATIO (md.impratio)
#define C_madr (md.madr)
#define C_ddepth (md.ddepth)
#define C_fpadr (md.fpadr)
#define C_mcadr (md.mcadr)
#define T_fp (md.fp)
#define T_cl (md.cl)
#define T_mv (md.mv)
#define T_mvadr (md.mvadr)
#define T_mrow (md.mrow)
#define T_mcol (md.mcol)
#define T_bparent (md.bparent)
#define T_bdepth (md.bdepth)
#define T_jtype (md.jtype)
#define T_bqadr (md.bqadr)
#define T_bdadr (md.bdadr)
#define T_blast (md.blast)
#define T_chadr (md.chadr)
#define T_ch (md.ch)
#define T_bmask (md.bmask)
#define T_bpos (md.bpos)
#define T_bquat (md.bquat)
#define T_jaxis (md.jaxis)
#define T_jpos (md.jpos)
#define T_bmass (md.bmass)
#define T_bipos (md.bipos)
#define T_binert (md.binert)
#define T_dbody (md.dbody)
#define T_dchain (md.dchain)
#define T_dact (md.dact)
#define T_darm (md.darm)
#define T_ddamp (md.ddamp)
#define T_dinvw (md.dinvw)
#define T_aqpos (md.aqpos)
#define T_again (md.again)
#define T_agear (md.agear)
#define T_abias (md.abias)
#define T_actrl (md.actrl)
#define T_afrc (md.afrc)
#define T_lqpos (md.lqpos)
#define T_ldof (md.ldof)
#define T_lrange (md.lrange)
#define T_lmargin (md.lmargin)
#define T_lsolref (md.lsolref)
#define T_lsolimp (md.lsolimp)
#define T_cbody (md.cbody)
#define T_ckind (md.ckind)
#define T_cpos (md.cpos)
#define T_crad (md.crad)
#define T_caxis (md.caxis)
#define T_cinvw (md.cinvw)
#define T_cfric (md.cfric)
#define T_cmargin (md.cmargin)
#define T_cgap (md.cgap)
#define T_csolref (md.csolref)
#define T_csolimp (md.csolimp)
#define T_plane (md.plane)
#define T_grav (md.grav)
#endif
#define NW_MDP const nw_model& md

#define MAXROW (4 * MAXCON + NL)
#define CAP_MAXROW (4 * CAP_MAXCON + CAP_NL)
#define MINVAL 1e-15f
#define MINIMP 0.0001f
#define MAXIMP 0.9999f

// A world's working set (shared memory on CUDA). The smooth phase (kinematics to bias forces) and the constraint phase
// (rows, Newton, the implicit step) share one union: composite inertias and body velocities die before the first row.
struct nw_ws {
  float qpos[CAP_NQ], qvel[CAP_NV], ctrl[CAP_NU];
  float xpos[CAP_NB][3], xmat[CAP_NB][9];
  float com[3];
  int nlim;
  float cdof[CAP_NV][6];
  float M[CAP_NM];
  float qfs[CAP_NV], qacc[CAP_NV], Ma[CAP_NV], grad[CAP_NV], srch[CAP_NV], Ms[CAP_NV], kvd[CAP_NV], x[CAP_NV + 1];
  union {
    struct { float xquat[CAP_NB][4], crb[CAP_NB][10], cvel[CAP_NB][6], cacc[CAP_NB][6]; } s;
    struct {
      float L[CAP_NM + 1];  // L[NM]: scratch of factor and solve
      float J[4 * CAP_MAXCON][CAP_MAXD];  // contact rows along the chain of their body
      float aref[CAP_MAXROW], Dr[CAP_MAXROW], jar[CAP_MAXROW], jv[CAP_MAXROW], lsgn[CAP_NL > 0 ? CAP_NL : 1];  // lsgn: limit rows come first
      int rbody[CAP_MAXROW];  // the body of a contact row; -1 - dof for a limit row
      unsigned char act[CAP_MAXROW];
      float cpos[CAP_MAXCON][3], cfrm[CAP_MAXCON][9], cdist[CAP_MAXCON];
      int ccand[CAP_MAXCON];
    } c;
  } u;
};

// ------------------------------------------------------------------------------------------------ small math
NW_FN void nw_qmul(const float* a, const float* b, float* r) {
  float r0 = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  float r1 = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  float r2 = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  float r3 = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
  r[0] = r0; r[1] = r1; r[2] = r2; r[3] = r3;
}
NW_FN void nw_qnorm(float* q) {
  float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n < MINVAL) { q[0] = 1.f; q[1] = q[2] = q[3] = 0.f; }
  else { float s = 1.f / n; q[0] *= s; q[1] *= s; q[2] *= s; q[3] *= s; }
}
NW_FN void nw_q2m(const float* q, float* m) {
  float q00 = q[0] * q[0], q01 = q[0] * q[1], q02 = q[0] * q[2], q03 = q[0] * q[3];
  float q11 = q[1] * q[1], q12 = q[1] * q[2], q13 = q[1] * q[3];
  float q22 = q[2] * q[2], q23 = q[2] * q[3], q33 = q[3] * q[3];
  m[0] = q00 + q11 - q22 - q33; m[4] = q00 - q11 + q22 - q33; m[8] = q00 - q11 - q22 + q33;
  m[1] = 2.f * (q12 - q03); m[2] = 2.f * (q13 + q02); m[3] = 2.f * (q12 + q03);
  m[5] = 2.f * (q23 - q01); m[6] = 2.f * (q13 - q02); m[7] = 2.f * (q23 + q01);
}
NW_FN void nw_mv3(const float* m, const float* v, float* r) {
  r[0] = m[0] * v[0] + m[1] * v[1] + m[2] * v[2];
  r[1] = m[3] * v[0] + m[4] * v[1] + m[5] * v[2];
  r[2] = m[6] * v[0] + m[7] * v[1] + m[8] * v[2];
}
NW_FN void nw_cross3(const float* a, const float* b, float* r) {
  r[0] = a[1] * b[2] - a[2] * b[1]; r[1] = a[2] * b[0] - a[0] * b[2]; r[2] = a[0] * b[1] - a[1] * b[0];
}
NW_FN void nw_inert_vec(const float* i, const float* v, float* r) {  // mju_mulInertVec
  r[0] = i[0] * v[0] + i[3] * v[1] + i[4] * v[2] - i[8] * v[4] + i[7] * v[5];
  r[1] = i[3] * v[0] + i[1] * v[1] + i[5] * v[2] + i[8] * v[3] - i[6] * v[5];
  r[2] = i[4] * v[0] + i[5] * v[1] + i[2] * v[2] - i[7] * v[3] + i[6] * v[4];
  r[3] = i[8] * v[1] - i[7] * v[2] + i[9] * v[3];
  r[4] = i[6] * v[2] - i[8] * v[0] + i[9] * v[4];
  r[5] = i[7] * v[0] - i[6] * v[1] + i[9] * v[5];
}
NW_FN void nw_cross_motion(const float* v, const float* u, float* r) {  // mju_crossMotion
  r[0] = -v[2] * u[1] + v[1] * u[2]; r[1] = v[2] * u[0] - v[0] * u[2]; r[2] = -v[1] * u[0] + v[0] * u[1];
  r[3] = -v[2] * u[4] + v[1] * u[5]; r[4] = v[2] * u[3] - v[0] * u[5]; r[5] = -v[1] * u[3] + v[0] * u[4];
  r[3] += -v[5] * u[1] + v[4] * u[2]; r[4] += v[5] * u[0] - v[3] * u[2]; r[5] += -v[4] * u[0] + v[3] * u[1];
}
NW_FN void nw_cross_force(const float* v, const float* f, float* r) {  // mju_crossForce
  r[0] = -v[2] * f[1] + v[1] * f[2]; r[1] = v[2] * f[0] - v[0] * f[2]; r[2] = -v[1] * f[0] + v[0] * f[1];
  r[3] = -v[2] * f[4] + v[1] * f[5]; r[4] = v[2] * f[3] - v[0] * f[5]; r[5] = -v[1] * f[3] + v[0] * f[4];
  r[0] += -v[5] * f[4] + v[4] * f[5]; r[1] += v[5] * f[3] - v[3] * f[5]; r[2] += -v[4] * f[3] + v[3] * f[4];
}
NW_FN float nw_dot6(const float* a, const float* b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
}
NW_FN bool nw_moves(NW_MDP, int body, int dof) {  // does dof move body (is it on the body's chain)?
  return (T_bmask[2 * body + (dof >> 5)] >> (dof & 31)) & 1u;
}

// ------------------------------------------------------------------------------------------------ tree-sparse matrices
// Lower triangle along the dof chains: row k holds (k,k), (k,parent), (k,grandparent), ... at C_madr[k] + (depth k -
// depth j). No fill: a row's ancestors are a chain, so L' D L keeps the pattern.
NW_FN_CALL void nw_mat_vec(NW_MDP, const float* A, const float* x, float* y, int lane) {  // y = A x, A symmetric
  for (int i = lane; i < NV; i += NW_LANES) {
    float s = 0.f;
    for (int p = T_mvadr[i]; p < T_mvadr[i + 1]; ++p) { const int e = T_mv[p]; s += A[e & 1023] * x[e >> 10]; }
    y[i] = s;
  }
  NW_SYNC();
}

#if NW_LANES > 1
// In place: A = L' D L; the diagonal holds 1 / D afterwards. One barrier per dof: the scaling of row k runs beside the
// updates of step k - 1, which never read row k. Branch-free: a lane without a pair works on the scratch entry NM
// (DUMMY_FP), all loads go out before the stores (a step writes other entries than it reads), and the index lists of
// step k - 2 load during step k.
#define NW_NP ((((CAP_MAXD - 1) * CAP_MAXD / 2) + NW_LANES - 1) / NW_LANES)
#define NW_NCL ((CAP_NV + NW_LANES - 1) / NW_LANES)
#define DUMMY_FP (NM | (NM << 10) | (NM << 20))
NW_FN void nw_fp_load(NW_MDP, int k, int lane, int* e) {
  const int b0 = C_fpadr[k], c = C_fpadr[k + 1] - b0;
#pragma unroll
  for (int q = 0; q < NW_NP; ++q) { const int p = lane + NW_LANES * q; e[q] = p < c ? T_fp[b0 + p] : DUMMY_FP; }
}
NW_FN_CALL void nw_factor(NW_MDP, float* L, int lane) {
  // A single-DOF chain has no factor pairs. Keep the arrays legal while the pair loops run zero times.
  constexpr int slots = NW_NP > 0 ? NW_NP : 1;
  int e[slots], e1[slots], e2[slots];
  nw_fp_load(md, NV - 1, lane, e);
  if (NV > 1) nw_fp_load(md, NV - 2, lane, e1);
  for (int k = NV - 1; k >= 0; --k) {
    if (k > 1) nw_fp_load(md, k - 2, lane, e2);
    const int ak = C_madr[k], dk = C_ddepth[k];
    const float inv = NW_RCP(L[ak]);
    float v[slots];
#pragma unroll
    for (int q = 0; q < NW_NP; ++q) v[q] = L[e[q] & 1023] - L[(e[q] >> 10) & 1023] * inv * L[e[q] >> 20];
#pragma unroll
    for (int q = 0; q < NW_NP; ++q) L[e[q] & 1023] = v[q];
    NW_SYNC();
    for (int t = lane; t < dk; t += NW_LANES) L[ak + 1 + t] *= inv;
    if (lane == NW_LANES - 1) L[ak] = inv;
#pragma unroll
    for (int q = 0; q < NW_NP; ++q) { e[q] = e1[q]; e1[q] = e2[q]; }
  }
  NW_SYNC();
}
NW_FN int nw_anc(NW_MDP, int i, int lane) {  // the lane's ancestor of dof i (NV: none)
  return lane < C_ddepth[i] ? T_mcol[C_madr[i] + 1 + lane] : NV;
}
NW_FN void nw_cl_load(NW_MDP, int j, int lane, int* d) {
  const int p0 = C_mcadr[j], p1 = C_mcadr[j + 1];
#pragma unroll
  for (int q = 0; q < NW_NCL; ++q) { const int p = p0 + lane + NW_LANES * q; d[q] = p < p1 ? T_cl[p] : (NM | (NV << 10)); }
}
// x = A^-1 x with A = L' D L (nw_factor's layout); x holds NV + 1 (x[NV]: scratch). Needs MAXD <= 32.
NW_FN_CALL void nw_solve(NW_MDP, const float* L, float* x, int lane) {
  // L' y = x: every row scatters to its ancestors (entries ai+1 .. ai+di); a lane without an ancestor works on x[NV]
  int col = nw_anc(md, NV - 1, lane), col1 = NV > 1 ? nw_anc(md, NV - 2, lane) : NV, col2 = NV;
  for (int i = NV - 1; i > 0; --i) {
    if (i > 1) col2 = nw_anc(md, i - 2, lane);
    const int ai = C_madr[i], di = C_ddepth[i];
    if (di > 0) {
      const float xi = x[i];
      const float v = x[col] - L[col < NV ? ai + 1 + lane : NM] * xi;
      x[col] = v;
      NW_SYNC();
    }
    col = col1; col1 = col2;
  }
  for (int i = lane; i < NV; i += NW_LANES) x[i] *= L[C_madr[i]];
  NW_SYNC();
  // L z = y by columns: z_j is final, it updates its descendants
  int cl[NW_NCL], cl1[NW_NCL], cl2[NW_NCL];
  nw_cl_load(md, 0, lane, cl);
  if (NV > 2) nw_cl_load(md, 1, lane, cl1);
  for (int j = 0; j < NV - 1; ++j) {
    if (j + 2 < NV - 1) nw_cl_load(md, j + 2, lane, cl2);
    if (C_mcadr[j] != C_mcadr[j + 1]) {
      const float xj = x[j];
      float v[NW_NCL];
#pragma unroll
      for (int q = 0; q < NW_NCL; ++q) v[q] = x[cl[q] >> 10] - L[cl[q] & 1023] * xj;
#pragma unroll
      for (int q = 0; q < NW_NCL; ++q) x[cl[q] >> 10] = v[q];
      NW_SYNC();
    }
#pragma unroll
    for (int q = 0; q < NW_NCL; ++q) { cl[q] = cl1[q]; cl1[q] = cl2[q]; }
  }
}
#else
// One lane: the same eliminations in the same order, without the scratch entries.
NW_FN_CALL void nw_factor(NW_MDP, float* L, int) {
  for (int k = NV - 1; k >= 0; --k) {
    const int ak = C_madr[k], dk = C_ddepth[k];
    const float inv = NW_RCP(L[ak]);
    for (int p = C_fpadr[k]; p < C_fpadr[k + 1]; ++p) {
      const int e = T_fp[p];
      L[e & 1023] = L[e & 1023] - L[(e >> 10) & 1023] * inv * L[e >> 20];
    }
    for (int t = 0; t < dk; ++t) L[ak + 1 + t] *= inv;
    L[ak] = inv;
  }
}
NW_FN_CALL void nw_solve(NW_MDP, const float* L, float* x, int) {
  for (int i = NV - 1; i > 0; --i) {
    const int ai = C_madr[i], di = C_ddepth[i];
    const float xi = x[i];
    for (int t = 0; t < di; ++t) { const int c = T_mcol[ai + 1 + t]; x[c] = x[c] - L[ai + 1 + t] * xi; }
  }
  for (int i = 0; i < NV; ++i) x[i] *= L[C_madr[i]];
  for (int j = 0; j < NV - 1; ++j) {
    const float xj = x[j];
    for (int p = C_mcadr[j]; p < C_mcadr[j + 1]; ++p) { const int e = T_cl[p]; x[e >> 10] = x[e >> 10] - L[e & 1023] * xj; }
  }
}
#endif

// ------------------------------------------------------------------------------------------------ constraint rows
// The chain of a contact row's body: its dofs, root first (dof_chain of the body's last dof), and their number.
NW_FN const int* nw_chain(NW_MDP, int body, int* n) {
  const int last = T_blast[body];
  *n = C_ddepth[last] + 1;
  return T_dchain + last * MAXD;
}
NW_FN float nw_row_dot(NW_MDP, const nw_ws& w, int r, const float* x) {
  const int rb = w.u.c.rbody[r];
  if (rb < 0) return w.u.c.lsgn[r] * x[-1 - rb];
  const float* J = w.u.c.J[r - w.nlim];
  int n;
  const int* ch = nw_chain(md, rb, &n);
  float s = 0.f;
  for (int t = 0; t < n; ++t) s += J[t] * x[ch[t]];
  return s;
}
// the entry of row r at dof k (k on the row's chain, or the limit's dof); 0 otherwise
NW_FN float nw_row_at(NW_MDP, const nw_ws& w, int r, int k, int dk) {
  const int rb = w.u.c.rbody[r];
  if (rb < 0) return -1 - rb == k ? w.u.c.lsgn[r] : 0.f;
  return nw_moves(md, rb, k) ? w.u.c.J[r - w.nlim][dk] : 0.f;
}

// solref / solimp -> (k, b, imp) at the distance pos (mujoco_warp constraint._contact_kbimp, REFSAFE on)
NW_FN void nw_kbimp(NW_MDP, const float* sr, const float* si, float pos, float* k, float* b, float* imp) {
  float tc = fmaxf(sr[0], 2.f * DT), dr = sr[1];
  float dmin = fminf(fmaxf(si[0], MINIMP), MAXIMP), dmax = fminf(fmaxf(si[1], MINIMP), MAXIMP);
  float width = fmaxf(MINVAL, si[2]), mid = fminf(fmaxf(si[3], MINIMP), MAXIMP), power = fmaxf(1.f, si[4]);
  if (sr[0] <= 0.f) *k = -sr[0] / fmaxf(MINVAL, dmax * dmax); else *k = 1.f / fmaxf(MINVAL, dmax * dmax * tc * tc * dr * dr);
  if (sr[1] <= 0.f) *b = -sr[1] / fmaxf(MINVAL, dmax); else *b = 2.f / fmaxf(MINVAL, dmax * tc);
  float x = fabsf(pos) / width, y;
  if (dmin == dmax || si[2] <= MINVAL) *imp = 0.5f * (dmin + dmax);
  else if (x <= 0.f) *imp = dmin;
  else if (x >= 1.f) *imp = dmax;
  else if (power == 1.f) *imp = dmin + x * (dmax - dmin);
  else {
    if (x <= mid) y = (1.f / powf(mid, power - 1.f)) * powf(x, power);
    else y = 1.f - (1.f / powf(1.f - mid, power - 1.f)) * powf(1.f - x, power);
    *imp = fminf(fmaxf(dmin + y * (dmax - dmin), dmin), dmax);
  }
}

// The Hessian H = M + J' D J over the active rows into L (the tree pattern holds it: a row's dofs are one chain).
NW_FN_CALL void nw_hessian(NW_MDP, nw_ws& w, int nrow, int lane) {
  auto& C = w.u.c;
#if NW_LANES > 1
  for (int e = lane; e < NM; e += NW_LANES) {  // gather: a lane per entry
    const int i = T_mrow[e], j = T_mcol[e], di = C_ddepth[i], dj = C_ddepth[j];
    float h = w.M[e];
    for (int r = 0; r < nrow; ++r) {
      if (!C.act[r]) continue;
      const int rb = C.rbody[r];
      if (rb < 0) { if (i == j && -1 - rb == i) h += C.Dr[r]; }
      else if (nw_moves(md, rb, i)) { const float* J = C.J[r - w.nlim]; h += C.Dr[r] * J[di] * J[dj]; }
    }
    C.L[e] = h;
  }
  NW_SYNC();
#else
  for (int e = 0; e < NM; ++e) C.L[e] = w.M[e];  // scatter: the same sums per entry, in the same row order
  for (int r = 0; r < nrow; ++r) {
    if (!C.act[r]) continue;
    const int rb = C.rbody[r];
    if (rb < 0) { const int k = -1 - rb; C.L[C_madr[k]] += C.Dr[r]; continue; }
    const float* J = C.J[r - w.nlim];
    int n;
    const int* ch = nw_chain(md, rb, &n);
    for (int ti = 0; ti < n; ++ti) {
      const int a = C_madr[ch[ti]];
      for (int tj = 0; tj <= ti; ++tj) C.L[a + ti - tj] += C.Dr[r] * J[ti] * J[tj];
    }
  }
#endif
}

// Constraint update: active set, cost, gradient (qfrc_constraint = J' f). Returns whether the active set changed.
NW_FN_CALL bool nw_update(NW_MDP, nw_ws& w, int nrow, int lane, float* cost_out) {
  auto& C = w.u.c;
  float cc = 0.f;
  bool changed = false;
  for (int r = lane; r < nrow; r += NW_LANES) {
    const unsigned char a = C.jar[r] < 0.f;
    if (a != C.act[r]) changed = true;
    C.act[r] = a;
    if (a) cc += 0.5f * C.Dr[r] * C.jar[r] * C.jar[r];
  }
  changed = NW_ANY(changed);
  NW_SYNC();
#if NW_LANES > 1
  for (int k = lane; k < NV; k += NW_LANES) {  // gather: a lane per dof
    float s = 0.f;
    const int dk = C_ddepth[k];
    for (int r = 0; r < nrow; ++r) if (C.act[r]) s -= nw_row_at(md, w, r, k, dk) * C.Dr[r] * C.jar[r];
    w.grad[k] = w.Ma[k] - w.qfs[k] - s;
    cc += w.qacc[k] * (0.5f * w.Ma[k] - w.qfs[k]);
  }
#else
  float* s = w.x;  // scatter into the solve's vector (free here), in the gather's row order
  for (int k = 0; k < NV; ++k) s[k] = 0.f;
  for (int r = 0; r < nrow; ++r) {
    if (!C.act[r]) continue;
    const int rb = C.rbody[r];
    if (rb < 0) { const int k = -1 - rb; s[k] -= C.lsgn[r] * C.Dr[r] * C.jar[r]; continue; }
    const float* J = C.J[r - w.nlim];
    int n;
    const int* ch = nw_chain(md, rb, &n);
    for (int t = 0; t < n; ++t) s[ch[t]] -= J[t] * C.Dr[r] * C.jar[r];
  }
  for (int k = 0; k < NV; ++k) {
    w.grad[k] = w.Ma[k] - w.qfs[k] - s[k];
    cc += w.qacc[k] * (0.5f * w.Ma[k] - w.qfs[k]);
  }
#endif
  *cost_out = nw_wsum(cc);
  NW_SYNC();
  return changed;
}

// d/d alpha of the cost at qacc + alpha srch, and the second derivative
NW_FN float nw_deriv(nw_ws& w, int nrow, int lane, float a1, float a2, float al, float* d2) {
  auto& C = w.u.c;
  float g1 = 0.f, g2 = 0.f;
  for (int r = lane; r < nrow; r += NW_LANES) {
    const float q = C.jar[r] + al * C.jv[r];
    if (q < 0.f) { g1 += C.Dr[r] * q * C.jv[r]; g2 += C.Dr[r] * C.jv[r] * C.jv[r]; }
  }
  g1 = nw_wsum(g1); g2 = nw_wsum(g2);
  *d2 = a2 + g2;
  return a1 + al * a2 + g1;
}

// ------------------------------------------------------------------------------------------------ smooth dynamics
// Kinematics, the mass matrix (w.M, with the armature) and the smooth force w.qfs (bias, actuation, damping), the
// implicit diagonal w.kvd; w.cdof, w.com, w.xpos, w.xmat stay valid for the constraint phase.
#define NW_TOC2(i) if (acc != nullptr && lane == 0) { const nw_clock_t t_ = NW_CLOCK(); acc[i] += (float)(t_ - tic2); tic2 = t_; }
NW_FN_CALL void nw_smooth(NW_MDP, nw_ws& w, int lane, float* acc) {
  nw_clock_t tic2 = NW_CLOCK();
  auto& S = w.u.s;
  // ---- forward kinematics, level by level (mj_kinematics)
  for (int lev = 0; lev <= MAXDEPTH; ++lev) {
    for (int b = lane; b < NB; b += NW_LANES) {
      if (T_bdepth[b] != lev) continue;
      const int qa = T_bqadr[b];
      float pos[3], quat[4], m[9];
      if (T_jtype[b] == 0) {
        pos[0] = w.qpos[qa]; pos[1] = w.qpos[qa + 1]; pos[2] = w.qpos[qa + 2];
        quat[0] = w.qpos[qa + 3]; quat[1] = w.qpos[qa + 4]; quat[2] = w.qpos[qa + 5]; quat[3] = w.qpos[qa + 6];
        nw_qnorm(quat);
      } else {
        const int p = T_bparent[b];
        float pp[3] = {0.f, 0.f, 0.f}, pq[4] = {1.f, 0.f, 0.f, 0.f}, pm[9] = {1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f};
        if (p >= 0) for (int k = 0; k < 9; ++k) { pm[k] = w.xmat[p][k]; if (k < 3) pp[k] = w.xpos[p][k]; if (k < 4) pq[k] = S.xquat[p][k]; }
        float lp[3];
        nw_mv3(pm, T_bpos + 3 * b, lp);
        pos[0] = pp[0] + lp[0]; pos[1] = pp[1] + lp[1]; pos[2] = pp[2] + lp[2];
        nw_qmul(pq, T_bquat + 4 * b, quat);
        const float* ja = T_jaxis + 3 * b;
        const float* jp = T_jpos + 3 * b;
        const float angle = w.qpos[qa];
        if (T_jtype[b] == 3) {  // hinge: rotate about the anchor
          float m0[9], anc[3];
          nw_q2m(quat, m0);
          nw_mv3(m0, jp, anc);
          anc[0] += pos[0]; anc[1] += pos[1]; anc[2] += pos[2];
          float s, cs;
          NW_SINCOS(0.5f * angle, &s, &cs);
          float qj[4] = {cs, ja[0] * s, ja[1] * s, ja[2] * s};
          if (angle == 0.f) { qj[0] = 1.f; qj[1] = qj[2] = qj[3] = 0.f; }
          nw_qmul(quat, qj, quat);
          nw_q2m(quat, m0);
          float off[3];
          nw_mv3(m0, jp, off);
          pos[0] = anc[0] - off[0]; pos[1] = anc[1] - off[1]; pos[2] = anc[2] - off[2];
        } else {  // slide
          float m0[9], ax[3];
          nw_q2m(quat, m0);
          nw_mv3(m0, ja, ax);
          pos[0] += ax[0] * angle; pos[1] += ax[1] * angle; pos[2] += ax[2] * angle;
        }
        nw_qnorm(quat);
      }
      nw_q2m(quat, m);
      for (int k = 0; k < 9; ++k) { w.xmat[b][k] = m[k]; if (k < 3) w.xpos[b][k] = pos[k]; if (k < 4) S.xquat[b][k] = quat[k]; }
    }
    NW_SYNC();
  }
  NW_TOC2(8)
  // ---- centers of mass, the root subtree's center, com-based inertias (mj_comPos)
  {
    float mass = 0.f, mx = 0.f, my = 0.f, mz = 0.f;
    for (int b = lane; b < NB; b += NW_LANES) {
      float xip[3];
      nw_mv3(w.xmat[b], T_bipos + 3 * b, xip);
      const float m = T_bmass[b];
      mass += m; mx += m * (xip[0] + w.xpos[b][0]); my += m * (xip[1] + w.xpos[b][1]); mz += m * (xip[2] + w.xpos[b][2]);
    }
    const float msum = nw_wsum(mass);
    const float cx = nw_wsum(mx) / msum, cy = nw_wsum(my) / msum, cz = nw_wsum(mz) / msum;
    if (lane == 0) { w.com[0] = cx; w.com[1] = cy; w.com[2] = cz; }
    for (int b = lane; b < NB; b += NW_LANES) {
      float xip[3];
      nw_mv3(w.xmat[b], T_bipos + 3 * b, xip);
      xip[0] += w.xpos[b][0]; xip[1] += w.xpos[b][1]; xip[2] += w.xpos[b][2];
      const float* R = w.xmat[b];
      const float* I = T_binert + 6 * b;  // body frame: xx yy zz xy xz yz
      const float Ib[9] = {I[0], I[3], I[4], I[3], I[1], I[5], I[4], I[5], I[2]};
      float T[9], Iw[9];
      for (int r = 0; r < 3; ++r) for (int s = 0; s < 3; ++s) T[3 * r + s] = Ib[3 * r] * R[3 * s] + Ib[3 * r + 1] * R[3 * s + 1] + Ib[3 * r + 2] * R[3 * s + 2];
      for (int r = 0; r < 3; ++r) for (int s = 0; s < 3; ++s) Iw[3 * r + s] = R[3 * r] * T[s] + R[3 * r + 1] * T[3 + s] + R[3 * r + 2] * T[6 + s];
      const float d0 = xip[0] - cx, d1 = xip[1] - cy, d2 = xip[2] - cz, m = T_bmass[b];
      float* cin = S.crb[b];
      cin[0] = Iw[0] + m * (d1 * d1 + d2 * d2); cin[1] = Iw[4] + m * (d0 * d0 + d2 * d2); cin[2] = Iw[8] + m * (d0 * d0 + d1 * d1);
      cin[3] = Iw[1] - m * d0 * d1; cin[4] = Iw[2] - m * d0 * d2; cin[5] = Iw[5] - m * d1 * d2;
      cin[6] = m * d0; cin[7] = m * d1; cin[8] = m * d2; cin[9] = m;
    }
    NW_SYNC();
  }
  NW_TOC2(9)
  // ---- motion axes of the dofs (mj_comPos: cdof)
  for (int k = lane; k < NV; k += NW_LANES) {
    const int b = T_dbody[k];
    float* cd = w.cdof[k];
    float ax[3], off[3];
    if (T_jtype[b] == 0) {
      const int j = k - T_bdadr[b];
      if (j < 3) { cd[0] = cd[1] = cd[2] = 0.f; cd[3] = j == 0; cd[4] = j == 1; cd[5] = j == 2; continue; }
      ax[0] = w.xmat[b][j - 3]; ax[1] = w.xmat[b][j]; ax[2] = w.xmat[b][j + 3];
      off[0] = w.com[0] - w.xpos[b][0]; off[1] = w.com[1] - w.xpos[b][1]; off[2] = w.com[2] - w.xpos[b][2];
    } else {
      nw_mv3(w.xmat[b], T_jaxis + 3 * b, ax);
      if (T_jtype[b] == 2) { cd[0] = cd[1] = cd[2] = 0.f; cd[3] = ax[0]; cd[4] = ax[1]; cd[5] = ax[2]; continue; }
      float anc[3];
      nw_mv3(w.xmat[b], T_jpos + 3 * b, anc);
      off[0] = w.com[0] - (w.xpos[b][0] + anc[0]); off[1] = w.com[1] - (w.xpos[b][1] + anc[1]); off[2] = w.com[2] - (w.xpos[b][2] + anc[2]);
    }
    cd[0] = ax[0]; cd[1] = ax[1]; cd[2] = ax[2];
    nw_cross3(ax, off, cd + 3);
  }
  NW_SYNC();
  NW_TOC2(10)
  // ---- one forward sweep: body velocities (mj_comVel) and the bias accelerations of mj_rne (no qacc term); the cdof
  //      derivatives are formed on the way and not stored
  for (int lev = 0; lev <= MAXDEPTH; ++lev) {
    for (int b = lane; b < NB; b += NW_LANES) {
      if (T_bdepth[b] != lev) continue;
      const int p = T_bparent[b], da = T_bdadr[b];
      float cv[6], ca[6], cdd[6];
      if (p >= 0) for (int k = 0; k < 6; ++k) { cv[k] = S.cvel[p][k]; ca[k] = S.cacc[p][k]; }
      else { for (int k = 0; k < 6; ++k) cv[k] = 0.f; ca[0] = ca[1] = ca[2] = 0.f; ca[3] = -T_grav[0]; ca[4] = -T_grav[1]; ca[5] = -T_grav[2]; }
      if (T_jtype[b] == 0) {  // translations: no derivative; rotations: from the velocity after the translations
        for (int j = 0; j < 3; ++j) for (int k = 0; k < 6; ++k) cv[k] += w.cdof[da + j][k] * w.qvel[da + j];
        for (int j = 3; j < 6; ++j) { nw_cross_motion(cv, w.cdof[da + j], cdd); for (int k = 0; k < 6; ++k) ca[k] += cdd[k] * w.qvel[da + j]; }
        for (int j = 3; j < 6; ++j) for (int k = 0; k < 6; ++k) cv[k] += w.cdof[da + j][k] * w.qvel[da + j];
      } else {
        nw_cross_motion(cv, w.cdof[da], cdd);
        for (int k = 0; k < 6; ++k) { ca[k] += cdd[k] * w.qvel[da]; cv[k] += w.cdof[da][k] * w.qvel[da]; }
      }
      for (int k = 0; k < 6; ++k) { S.cvel[b][k] = cv[k]; S.cacc[b][k] = ca[k]; }
    }
    NW_SYNC();
  }
  for (int b = lane; b < NB; b += NW_LANES) {  // body forces of mj_rne, over cacc (crb still holds the body's own cinert)
    float f1[6], iv[6], f2[6];
    nw_inert_vec(S.crb[b], S.cacc[b], f1);
    nw_inert_vec(S.crb[b], S.cvel[b], iv);
    nw_cross_force(S.cvel[b], iv, f2);
    for (int k = 0; k < 6; ++k) S.cacc[b][k] = f1[k] + f2[k];
  }
  NW_SYNC();
  // ---- one backward sweep: composite inertias (mj_crb) and the subtree forces (mj_rne), children before parents
  for (int lev = MAXDEPTH - 1; lev >= 0; --lev) {
    for (int b = lane; b < NB; b += NW_LANES) {
      if (T_bdepth[b] != lev) continue;
      for (int e = T_chadr[b]; e < T_chadr[b + 1]; ++e) {
        const int ch = T_ch[e];
        for (int k = 0; k < 10; ++k) S.crb[b][k] += S.crb[ch][k];
        for (int k = 0; k < 6; ++k) S.cacc[b][k] += S.cacc[ch][k];
      }
    }
    NW_SYNC();
  }
  NW_TOC2(11)
  // ---- mass matrix rows along the dof chains with the armature; actuation, damping, smooth force; the implicit
  //      diagonal kvd = h (damping - d force / d qvel)
  for (int k = lane; k < NV; k += NW_LANES) {
    float F[6];
    nw_inert_vec(S.crb[T_dbody[k]], w.cdof[k], F);
    const int a0 = C_madr[k], d = C_ddepth[k];
    for (int t = 0; t <= d; ++t) w.M[a0 + t] = nw_dot6(w.cdof[T_mcol[a0 + t]], F);
    w.M[a0] += T_darm[k];
    float qf = -nw_dot6(w.cdof[k], S.cacc[T_dbody[k]]) - T_ddamp[k] * w.qvel[k], kd = T_ddamp[k];
    const int a = T_dact[k];
    if (a >= 0) {
      float ctrl = fminf(fmaxf(w.ctrl[a], T_actrl[2 * a]), T_actrl[2 * a + 1]);
      const float g = T_agear[a];
      float f = T_again[a] * ctrl + T_abias[3 * a] + T_abias[3 * a + 1] * g * w.qpos[T_aqpos[a]] + T_abias[3 * a + 2] * g * w.qvel[k];
      const float lo = T_afrc[2 * a], hi = T_afrc[2 * a + 1];
      f = fminf(fmaxf(f, lo), hi);
      qf += g * f;
      if (IMPLICIT && !(f <= lo || f >= hi)) kd -= g * T_abias[3 * a + 2] * g;  // implicitfast: the actuator's velocity derivative (unless clamped)
    }
    w.qfs[k] = qf;
    w.kvd[k] = DT * kd;
  }
  NW_SYNC();
  NW_TOC2(12)
}

// ------------------------------------------------------------------------------------------------ one MuJoCo step
// acc (lane 0, may be null): clock cycles of the phases (0 smooth dynamics, 1 rows, 2 Newton, 3 integration), Newton
// iterations (4), constraint rows (5), line-search evaluations (6), line search (7); 8.. the smooth phase's parts,
// 13 Hessian, 14 factor, 15 solve. mu_w >= 0 overrides the friction of every contact.
#define NW_TOC(i) if (acc != nullptr && lane == 0) { const nw_clock_t t_ = NW_CLOCK(); acc[i] += (float)(t_ - tic); tic = t_; }
#define NW_TIMED(i, stmt) { const nw_clock_t t0_ = NW_CLOCK(); stmt; if (acc != nullptr && lane == 0) acc[i] += (float)(NW_CLOCK() - t0_); }
NW_FN_CALL void nw_step(NW_MDP, nw_ws& w, int lane, float mu_w, float* acc) {
  nw_clock_t tic = NW_CLOCK(), tic2 = tic;
  auto& C = w.u.c;
  nw_smooth(md, w, lane, acc);
  NW_TOC(0)
  float trace = 0.f;
  for (int k = lane; k < NV; k += NW_LANES) trace += w.M[C_madr[k]];
  const float scale = 1.f / fmaxf(MINVAL, nw_wsum(trace));
  // ---- constraint rows: violated limits first, then touching contacts (4 pyramid rows each)
  int nrow = 0;
  for (int l0 = 0; l0 < NL; l0 += NW_LANES) {
    const int l = l0 + lane;
    float pos = 1.f, dmin = 0.f, dmax = 0.f;
    if (l < NL) {
      const float q = w.qpos[T_lqpos[l]];
      dmin = q - T_lrange[2 * l]; dmax = T_lrange[2 * l + 1] - q;
      pos = fminf(dmin, dmax) - T_lmargin[l];
    }
    const unsigned act = NW_BALLOT(l < NL && pos < 0.f);
    if (l < NL && pos < 0.f) {
      const int r = nrow + NW_POPC(act & ((1u << lane) - 1u));
      const int dof = T_ldof[l];
      const float sgn = dmin < dmax ? 1.f : -1.f;
      C.rbody[r] = -1 - dof;
      C.lsgn[r] = sgn;
      float k, bb, imp;
      nw_kbimp(md, T_lsolref + 2 * l, T_lsolimp + 5 * l, pos, &k, &bb, &imp);
      C.Dr[r] = 1.f / fmaxf(T_dinvw[dof] * (1.f - imp) / imp, MINVAL);
      C.aref[r] = -k * imp * pos - bb * sgn * w.qvel[dof];
    }
    nrow += NW_POPC(act);
  }
  if (lane == 0) w.nlim = nrow;
  int ncon = 0;
  const float* n = T_plane;
  for (int c0 = 0; c0 < NC; c0 += NW_LANES) {
    const int ci = c0 + lane;
    float p[3], dist = 1.f;
    if (ci < NC) {
      const int b = T_cbody[ci];
      nw_mv3(w.xmat[b], T_cpos + 3 * ci, p);
      p[0] += w.xpos[b][0]; p[1] += w.xpos[b][1]; p[2] += w.xpos[b][2];
      dist = (p[0] - n[3]) * n[0] + (p[1] - n[4]) * n[1] + (p[2] - n[5]) * n[2] - T_crad[ci];
    }
    const bool hit = ci < NC && dist < T_cmargin[ci];
    const unsigned act = NW_BALLOT(hit);
    if (hit) {
      const int c = ncon + NW_POPC(act & ((1u << lane) - 1u));
      if (c < MAXCON) {
        const float r = T_crad[ci] + 0.5f * dist;
        C.cpos[c][0] = p[0] - n[0] * r; C.cpos[c][1] = p[1] - n[1] * r; C.cpos[c][2] = p[2] - n[2] * r;
        C.cdist[c] = dist;
        C.ccand[c] = ci;
        float t1[3], t2[3];
        if (T_ckind[ci] == 1) {  // capsule end: the frame follows the capsule axis (plane_capsule)
          float ax[3];
          nw_mv3(w.xmat[T_cbody[ci]], T_caxis + 3 * ci, ax);
          const float dn = ax[0] * n[0] + ax[1] * n[1] + ax[2] * n[2];
          t1[0] = ax[0] - n[0] * dn; t1[1] = ax[1] - n[1] * dn; t1[2] = ax[2] - n[2] * dn;
          const float nn = sqrtf(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]);
          if (nn < 0.5f) {
            const bool y = -0.5f < n[1] && n[1] < 0.5f;
            t1[0] = 0.f; t1[1] = y ? 1.f : 0.f; t1[2] = y ? 0.f : 1.f;
          } else { t1[0] /= nn; t1[1] /= nn; t1[2] /= nn; }
        } else {  // sphere: make_frame(normal)
          const bool y = -0.5f < n[1] && n[1] < 0.5f;
          t1[0] = 0.f; t1[1] = y ? 1.f : 0.f; t1[2] = y ? 0.f : 1.f;
          const float dn = t1[0] * n[0] + t1[1] * n[1] + t1[2] * n[2];
          t1[0] -= n[0] * dn; t1[1] -= n[1] * dn; t1[2] -= n[2] * dn;
          const float nn = sqrtf(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]);
          t1[0] /= nn; t1[1] /= nn; t1[2] /= nn;
        }
        nw_cross3(n, t1, t2);
        float* fr = C.cfrm[c];
        fr[0] = n[0]; fr[1] = n[1]; fr[2] = n[2]; fr[3] = t1[0]; fr[4] = t1[1]; fr[5] = t1[2]; fr[6] = t2[0]; fr[7] = t2[1]; fr[8] = t2[2];
      }
    }
    ncon += NW_POPC(act);
  }
  ncon = nw_imin(ncon, MAXCON);
  NW_SYNC();
  // contact Jacobians along the body's dof chain: rows n + mu t1, n - mu t1, n + mu t2, n - mu t2
  {
    const int nlim = nrow;
    int tot = 0;
    for (int c = 0; c < ncon; ++c) tot += C_ddepth[T_blast[T_cbody[C.ccand[c]]]] + 1;
    int c = 0, base = 0;
    for (int p = lane; p < tot; p += NW_LANES) {
      while (true) {
        const int len = C_ddepth[T_blast[T_cbody[C.ccand[c]]]] + 1;
        if (p < base + len) break;
        base += len; ++c;
      }
      const int t = p - base, ci = C.ccand[c], b = T_cbody[ci], dof = T_dchain[T_blast[b] * MAXD + t];
      const float mu = mu_w >= 0.f ? mu_w : T_cfric[ci];
      const float* cd = w.cdof[dof];
      float off[3] = {C.cpos[c][0] - w.com[0], C.cpos[c][1] - w.com[1], C.cpos[c][2] - w.com[2]}, jp[3];
      nw_cross3(cd, off, jp);
      jp[0] += cd[3]; jp[1] += cd[4]; jp[2] += cd[5];
      const float* fr = C.cfrm[c];
      const float jn = fr[0] * jp[0] + fr[1] * jp[1] + fr[2] * jp[2];
      const float j1 = fr[3] * jp[0] + fr[4] * jp[1] + fr[5] * jp[2];
      const float j2 = fr[6] * jp[0] + fr[7] * jp[1] + fr[8] * jp[2];
      const int r = 4 * c;
      C.J[r][t] = jn + mu * j1; C.J[r + 1][t] = jn - mu * j1; C.J[r + 2][t] = jn + mu * j2; C.J[r + 3][t] = jn - mu * j2;
    }
    for (int c2 = lane; c2 < ncon; c2 += NW_LANES) {
      const int r = nlim + 4 * c2;
      C.rbody[r] = C.rbody[r + 1] = C.rbody[r + 2] = C.rbody[r + 3] = T_cbody[C.ccand[c2]];
    }
    NW_SYNC();
    for (int r = nlim + lane; r < nlim + 4 * ncon; r += NW_LANES) {
      const int c2 = (r - nlim) >> 2, ci = C.ccand[c2];
      const float mu = mu_w >= 0.f ? mu_w : T_cfric[ci];
      const float pos = C.cdist[c2] - (T_cmargin[ci] - T_cgap[ci]);
      float k, bb, imp;
      nw_kbimp(md, T_csolref + 2 * ci, T_csolimp + 5 * ci, pos, &k, &bb, &imp);
      const float iw = T_cinvw[ci] * (1.f + mu * mu) * 2.f * mu * mu / IMPRATIO;
      C.Dr[r] = 1.f / fmaxf(iw * (1.f - imp) / imp, MINVAL);
      C.aref[r] = -k * imp * pos - bb * nw_row_dot(md, w, r, w.qvel);
    }
    nrow += 4 * ncon;
  }
  NW_SYNC();
  NW_TOC(1)
  if (acc != nullptr && lane == 0) acc[5] += nrow;
  // ---- primal Newton solver (mj_solNewton) on qacc, from the warm start (MuJoCo Warp; MuJoCo C may start from
  //      qacc_smooth instead: the same minimizer, other iterations). The Gauss cost 1/2 (a - a0)' M (a - a0) without
  //      a0 = M^-1 qfrc_smooth: 1/2 a' M a - a' qfrc_smooth (+ a constant)
  for (int k = lane; k < NV; k += NW_LANES) w.qacc[k] = w.srch[k];
  NW_SYNC();
  nw_mat_vec(md, w.M, w.qacc, w.Ma, lane);
  float cost;
  for (int r = lane; r < nrow; r += NW_LANES) { C.jar[r] = nw_row_dot(md, w, r, w.qacc) - C.aref[r]; C.act[r] = 2; }
  NW_SYNC();
  bool changed = nw_update(md, w, nrow, lane, &cost);
  changed = true;
  for (int it = 0; it < ITERATIONS; ++it) {
    tic2 = NW_CLOCK();
    if (changed) {
      nw_hessian(md, w, nrow, lane);
      NW_TOC2(13)
      NW_TIMED(14, nw_factor(md, C.L, lane))
    }
    for (int k = lane; k < NV; k += NW_LANES) w.x[k] = w.grad[k];
    NW_SYNC();
    NW_TIMED(15, nw_solve(md, C.L, w.x, lane))
    float gmg = 0.f;
    for (int k = lane; k < NV; k += NW_LANES) { w.srch[k] = -w.x[k]; gmg += w.grad[k] * w.x[k]; }
    gmg = nw_wsum(gmg);
    NW_SYNC();
    if (it == 0 && 0.5f * scale * gmg < TOLERANCE) break;
    // exact line search along srch: the cost is a convex piecewise quadratic in alpha
    tic2 = NW_CLOCK();
    nw_mat_vec(md, w.M, w.srch, w.Ms, lane);
    float a1 = 0.f, a2 = 0.f;
    for (int k = lane; k < NV; k += NW_LANES) { a1 += w.srch[k] * (w.Ma[k] - w.qfs[k]); a2 += w.srch[k] * w.Ms[k]; }
    a1 = nw_wsum(a1); a2 = nw_wsum(a2);
    for (int r = lane; r < nrow; r += NW_LANES) C.jv[r] = nw_row_dot(md, w, r, w.srch);
    NW_SYNC();
    float h0, h1;
    const float g0 = nw_deriv(w, nrow, lane, a1, a2, 0.f, &h0);
    if (acc != nullptr && lane == 0) acc[4] += 1.f;
    float alpha = 0.f;
    if (g0 < 0.f) {
      float lo = 0.f, glo = g0, hi = 3e38f, ghi = 0.f;
      alpha = -g0 / fmaxf(h0, MINVAL);
      for (int ls = 0; ls < 50; ++ls) {
        const float g = nw_deriv(w, nrow, lane, a1, a2, alpha, &h1);
        if (acc != nullptr && lane == 0) acc[6] += 1.f;
        if (fabsf(g) <= 1e-7f * fabsf(g0) || g == 0.f) break;
        if (g < 0.f) { lo = alpha; glo = g; } else { hi = alpha; ghi = g; }
        float an = alpha - g / fmaxf(h1, MINVAL);
        if (!(an > lo && an < hi)) an = hi < 3e38f ? (lo * ghi - hi * glo) / (ghi - glo) : 2.f * alpha;
        if (an == alpha) break;
        alpha = an;
      }
    }
    NW_TOC2(7)
    if (alpha == 0.f) break;
    for (int k = lane; k < NV; k += NW_LANES) { w.qacc[k] += alpha * w.srch[k]; w.Ma[k] += alpha * w.Ms[k]; }
    for (int r = lane; r < nrow; r += NW_LANES) C.jar[r] += alpha * C.jv[r];
    NW_SYNC();
    const float old = cost;
    changed = nw_update(md, w, nrow, lane, &cost);
    float gn = 0.f;
    for (int k = lane; k < NV; k += NW_LANES) gn += w.grad[k] * w.grad[k];
    gn = sqrtf(nw_wsum(gn));
    const float impv = scale * (old - cost);
    if ((impv > 0.f && impv < TOLERANCE) || scale * gn < TOLERANCE) break;
  }
  NW_TOC(2)
  // ---- integrate: warm start, implicitfast velocity update, positions with the new velocity
  for (int k = lane; k < NV; k += NW_LANES) { w.srch[k] = w.qacc[k]; w.x[k] = w.Ma[k]; }  // srch: the warm start of the next step
  for (int e = lane; e < NM; e += NW_LANES) C.L[e] = w.M[e];
  NW_SYNC();
  for (int k = lane; k < NV; k += NW_LANES) C.L[C_madr[k]] += w.kvd[k];
  NW_SYNC();
  NW_TIMED(14, nw_factor(md, C.L, lane))
  NW_TIMED(15, nw_solve(md, C.L, w.x, lane))
  for (int k = lane; k < NV; k += NW_LANES) w.qvel[k] += DT * w.x[k];
  NW_SYNC();
  for (int b = lane; b < NB; b += NW_LANES) {
    const int qa = T_bqadr[b], da = T_bdadr[b];
    if (T_jtype[b] == 0) {
      w.qpos[qa] += DT * w.qvel[da]; w.qpos[qa + 1] += DT * w.qvel[da + 1]; w.qpos[qa + 2] += DT * w.qvel[da + 2];
      float v[3] = {w.qvel[da + 3], w.qvel[da + 4], w.qvel[da + 5]};
      const float nv = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
      float* q = w.qpos + qa + 3;
      if (nv > MINVAL) {
        const float angle = nv * DT;
        float s, cs;
        NW_SINCOS(0.5f * angle, &s, &cs);
        const float qr[4] = {cs, v[0] / nv * s, v[1] / nv * s, v[2] / nv * s};
        float qn[4];
        nw_qmul(q, qr, qn);
        q[0] = qn[0]; q[1] = qn[1]; q[2] = qn[2]; q[3] = qn[3];
      }
      nw_qnorm(q);
    } else {
      w.qpos[qa] += DT * w.qvel[da];
    }
  }
  NW_SYNC();
  NW_TOC(3)
}

// ------------------------------------------------------------------------------------------------ batch layout
// qpos (NQ, n), qvel (NV, n), qacc_warmstart (NV, n), ctrl (NU, n): rows of stride `stride` (structure of arrays, the
// layout of the CUDA kernel); fric (n) or null; stats (16, n) or null: per world sums over the substeps (see nw_step).
NW_FN_CALL void nw_load(NW_MDP, nw_ws& w, int lane, int world, int stride, const float* qpos_in, const float* qvel_in,
                        const float* ws_in, const float* ctrl_in) {
  for (int k = lane; k < NQ; k += NW_LANES) w.qpos[k] = qpos_in[(long long)k * stride + world];
  for (int k = lane; k < NV; k += NW_LANES) { w.qvel[k] = qvel_in[(long long)k * stride + world]; w.srch[k] = ws_in ? ws_in[(long long)k * stride + world] : 0.f; }
  for (int k = lane; k < NUA; k += NW_LANES) w.ctrl[k] = ctrl_in[(long long)k * stride + world];
  NW_SYNC();
}
NW_FN_CALL void nw_store(NW_MDP, const nw_ws& w, int lane, int world, int stride, float* qpos_out, float* qvel_out, float* ws_out) {
  for (int k = lane; k < NQ; k += NW_LANES) qpos_out[(long long)k * stride + world] = w.qpos[k];
  for (int k = lane; k < NV; k += NW_LANES) { qvel_out[(long long)k * stride + world] = w.qvel[k]; if (ws_out) ws_out[(long long)k * stride + world] = w.srch[k]; }
}

#if defined(NW_CUDA) && defined(NW_STATIC_MODEL)
// One launch: `substeps` steps of n worlds, WPB worlds (warps) per block.
extern "C" __global__ void __launch_bounds__(32 * WPB) coop_step(int n, int stride, const float* __restrict__ qpos_in,
    const float* __restrict__ qvel_in, const float* __restrict__ ws_in, const float* __restrict__ ctrl_in, const float* __restrict__ fric_in,
    float* __restrict__ qpos_out, float* __restrict__ qvel_out, float* __restrict__ ws_out, int substeps, float* __restrict__ stats) {
  __shared__ nw_ws sw[WPB];
  const int lane = threadIdx.x & 31, wi = threadIdx.x >> 5, world = blockIdx.x * WPB + wi;
  if (world >= n) return;
  const nw_model md{};
  nw_ws& w = sw[wi];
  nw_load(md, w, lane, world, stride, qpos_in, qvel_in, ws_in, ctrl_in);
  const float mu = fric_in ? fric_in[world] : -1.f;
  float acc[16] = {};
  for (int s = 0; s < substeps; ++s) nw_step(md, w, lane, mu, stats != nullptr ? acc : nullptr);
  if (stats != nullptr && lane == 0) for (int i = 0; i < 16; ++i) stats[(size_t)i * stride + world] = acc[i];
  nw_store(md, w, lane, world, stride, qpos_out, qvel_out, ws_out);
}
#endif

#endif  // NW_NEWTON_KERNEL_H
