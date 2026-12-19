#pragma once

// The tables of the Newton engine (newton_kernel.h) from an articulated tree in MuJoCo's terms: C++ counterpart of
// python/tds_bake/coop/model.py, which reads the same quantities from a compiled MuJoCo model.
//
//   Spec spec;                  // bodies, joints, inertias, sphere / capsule geoms, actuators, plane, options
//   Model model = build(spec);  // merged bodies, dof tree, tree-sparse layout, contact candidates, invweight0
//   Tables tables = pack(model);  // the arrays the kernel reads (float32), for the CPU (view) or the CUDA preamble
//
// Bodies without a joint are merged into their nearest moving ancestor (MuJoCo's fusestatic). Supported: a free joint
// at the root or a fixed base, hinge and slide joints, joint actuators (fixed gain, affine bias, force and control
// ranges), joint limits, armature, damping, one plane, spheres and capsules that collide with it (condim 3, pyramidal
// friction cone). dof_invweight0 and body_invweight0 follow MuJoCo's mj_setConst at qpos0: the diagonal of M^-1 (averaged
// over the 3 translations and 3 rotations of a free joint) and the traces / 3 of J M^-1 J' at each body's center of mass.

#include <math.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "newton_cpu_kernel.hpp"

namespace tds {
namespace newton {

enum JointType { JOINT_FIXED = -1, JOINT_FREE = 0, JOINT_SLIDE = 2, JOINT_HINGE = 3 };
enum GeomType { GEOM_SPHERE = 0, GEOM_CAPSULE = 1 };

struct Solref { double timeconst = 0.02, dampratio = 1; };
struct Solimp { double dmin = 0.9, dmax = 0.95, width = 0.001, mid = 0.5, power = 2; };

struct BodySpec {
  std::string name;
  int parent = -1;                // an earlier body, -1 for the world
  double pos[3] = {0, 0, 0};      // the body frame in the parent's frame (parent joint at zero)
  double quat[4] = {1, 0, 0, 0};  // w x y z
  int joint = JOINT_FIXED;        // the joint to the parent; JOINT_FREE only at a root
  double axis[3] = {0, 0, 1};     // hinge / slide axis in the body frame (through the origin)
  double mass = 0;
  double ipos[3] = {0, 0, 0};     // center of mass in the body frame
  double inertia[6] = {0, 0, 0, 0, 0, 0};  // about the center of mass, body frame: xx yy zz xy xz yz
  double armature = 0, damping = 0;
  bool limited = false;
  double range[2] = {0, 0};
  double margin = 0;
  Solref solref;
  Solimp solimp;
};

struct GeomSpec {  // a sphere, or a capsule along its local z, that collides with the plane
  int body = 0;
  int type = GEOM_SPHERE;
  double pos[3] = {0, 0, 0};
  double quat[4] = {1, 0, 0, 0};
  double radius = 0.01, halflength = 0;
  double friction = 1, margin = 0, gap = 0, solmix = 1;
  Solref solref;
  Solimp solimp;
};

struct ActuatorSpec {  // on a body's hinge or slide: force = gear clamp(gain clamp(ctrl) + b0 + b1 q + b2 qdot)
  int body = 0;
  double gear = 1, gain = 1;
  double bias[3] = {0, 0, 0};
  bool ctrllimited = false, forcelimited = false;
  double ctrlrange[2] = {0, 0}, forcerange[2] = {0, 0};
  // MuJoCo's <position kp kv>: ctrl is the target position
  static ActuatorSpec position(int body, double kp, double kv) {
    ActuatorSpec a;
    a.body = body;
    a.gain = kp;
    a.bias[1] = -kp;
    a.bias[2] = -kv;
    return a;
  }
};

struct PlaneSpec {
  double normal[3] = {0, 0, 1}, pos[3] = {0, 0, 0};
  double friction = 1, margin = 0, gap = 0, solmix = 1;
  Solref solref;
  Solimp solimp;
};

struct Options {
  double timestep = 0.002;
  int iterations = 100;
  double tolerance = 1e-8;
  double impratio = 1;
  double gravity[3] = {0, 0, -9.81};
  bool implicitfast = true;  // else Euler (MuJoCo's integrators 3 and 0)
  int max_contacts = 0;      // touching contacts that become rows per step: 0 = every candidate (at most NW_CAP_MAXCON)
};

struct Spec {
  std::vector<BodySpec> bodies;
  std::vector<GeomSpec> geoms;
  std::vector<ActuatorSpec> actuators;
  PlaneSpec plane;
  Options opt;
};

struct Candidate {
  int body, kind, geom;  // kind 0 sphere, 1 capsule end
  double pos[3], axis[3], radius, invweight, friction, margin, gap, solref[2], solimp[5];
};

// The engine's model in double precision, as python/tds_bake/coop/model.py's CoopModel.
struct Model {
  int nb = 0, nv = 0, nq = 0, nu = 0, nl = 0, nc = 0, nm = 0, maxd = 0, maxdepth = 0, maxcon = 0, iterations = 0;
  bool free = false, implicit = true;
  double timestep = 0, tolerance = 0, impratio = 1, gravity[3] = {0, 0, 0}, plane_normal[3] = {0, 0, 1}, plane_pos[3] = {0, 0, 0};
  std::vector<std::string> body_name;
  std::vector<int> body_spec;  // the spec body of each moving body
  std::vector<int> spec_body;  // the moving body (ancestor-or-self) of each spec body, -1 for the world
  std::vector<double> spec_pos, spec_quat;  // each spec body's frame in its moving body's frame (for rendering)
  std::vector<int> body_parent, body_depth, jnt_type, body_qposadr, body_dofadr, body_dofnum, body_last;
  std::vector<double> body_pos, body_quat, jnt_axis, jnt_pos, body_mass, body_ipos, body_inertia, body_invweight0;
  std::vector<int> dof_body, dof_parent, dof_depth, dof_chain;
  std::vector<double> dof_armature, dof_damping, dof_invweight0;
  std::vector<int> m_adr, m_row, m_col, mcol_adr, mcol_ent;
  std::vector<uint64_t> body_mask;
  std::vector<int> act_dof, act_qpos;
  std::vector<double> act_gear, act_gain, act_bias, act_ctrlrange, act_forcerange;
  std::vector<int> lim_qpos, lim_dof;
  std::vector<double> lim_range, lim_margin, lim_solref, lim_solimp;
  std::vector<Candidate> cand;
  std::vector<double> qpos0;

  std::string summary() const {
    return "Newton model: " + std::to_string(nb) + " moving bodies, nv " + std::to_string(nv) + ", nq " + std::to_string(nq) +
           ", " + std::to_string(nu) + " actuators, " + std::to_string(nl) + " limited joints, " + std::to_string(nc) +
           " contact candidates (at most " + std::to_string(maxcon) + " touching), M nnz " + std::to_string(nm) +
           ", longest dof chain " + std::to_string(maxd) + ", tree depth " + std::to_string(maxdepth);
  }
};

// The arrays newton_kernel.h reads, by its names (see nw_model), in float32.
struct Tables {
  int nb, nv, nq, nu, nl, nc, nm, maxd, maxdepth, maxcon, implicit, iterations;
  float dt, tolerance, impratio;
  std::vector<int> madr, ddepth, fpadr, mcadr, fp, cl, mv, mvadr, mrow, mcol;
  std::vector<int> bparent, bdepth, jtype, bqadr, bdadr, blast, chadr, ch;
  std::vector<unsigned> bmask;
  std::vector<float> bpos, bquat, jaxis, jpos, bmass, bipos, binert;
  std::vector<int> dbody, dchain, dact;
  std::vector<float> darm, ddamp, dinvw;
  std::vector<int> aqpos, lqpos, ldof;
  std::vector<float> again, agear, abias, actrl, afrc, lrange, lmargin, lsolref, lsolimp;
  std::vector<int> cbody, ckind;
  std::vector<float> cpos, crad, caxis, cinvw, cfric, cmargin, cgap, csolref, csolimp;
  std::vector<float> plane, grav;
};

namespace detail {

struct Mat3 {
  double m[9];
  static Mat3 identity() { return {{1, 0, 0, 0, 1, 0, 0, 0, 1}}; }
  static Mat3 quat(const double* q) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    return {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
             2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
             2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
  }
  Mat3 operator*(const Mat3& b) const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r.m[3 * i + j] = m[3 * i] * b.m[j] + m[3 * i + 1] * b.m[3 + j] + m[3 * i + 2] * b.m[6 + j];
    return r;
  }
  Mat3 transpose() const { return {{m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]}}; }
  void apply(const double* v, double* r) const {
    double t[3];
    for (int i = 0; i < 3; ++i) t[i] = m[3 * i] * v[0] + m[3 * i + 1] * v[1] + m[3 * i + 2] * v[2];
    r[0] = t[0]; r[1] = t[1]; r[2] = t[2];
  }
};

// unit quaternion (w x y z, w >= 0) of a rotation matrix (Shepperd), as model.py's _mat_to_quat
inline void mat_to_quat(const Mat3& R, double* q) {
  const double* m = R.m;
  const double t = m[0] + m[4] + m[8];
  if (t > 0) {
    const double s = 2 * std::sqrt(1 + t);
    q[0] = s / 4; q[1] = (m[7] - m[5]) / s; q[2] = (m[2] - m[6]) / s; q[3] = (m[3] - m[1]) / s;
  } else {
    int i = 0;
    if (m[4] > m[0]) i = 1;
    if (m[8] > m[3 * i + i]) i = 2;
    const int j = (i + 1) % 3, k = (i + 2) % 3;
    const double s = 2 * std::sqrt(1 + m[3 * i + i] - m[3 * j + j] - m[3 * k + k]);
    q[0] = (m[3 * k + j] - m[3 * j + k]) / s;
    q[1 + i] = s / 4;
    q[1 + j] = (m[3 * j + i] + m[3 * i + j]) / s;
    q[1 + k] = (m[3 * k + i] + m[3 * i + k]) / s;
  }
  const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  const double sgn = q[0] >= 0 ? 1 : -1;
  for (int a = 0; a < 4; ++a) q[a] *= sgn / n;
}

inline void require(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error("Newton engine: " + what);
}

// MuJoCo's mixing of two geoms' solref / solimp for equal priorities (mj_contactParam)
inline double solmix(double s1, double s2) {
  const double MINVAL = 1e-15;
  if (s1 < MINVAL && s2 < MINVAL) return 0.5;
  if (s1 < MINVAL) return 0.0;
  if (s2 < MINVAL) return 1.0;
  return s1 / (s1 + s2);
}

}  // namespace detail

Tables pack(const Model& c);
void compute_invweights(Model& c);

// The model of a spec, with MuJoCo's invweight0 at qpos0.
inline Model build(const Spec& s) {
  using detail::Mat3;
  using detail::require;
  Model c;
  const int ns = int(s.bodies.size());
  require(ns > 0, "no bodies");
  // ---- moving bodies, in the spec's (topological) order; every spec body's frame in its moving ancestor's frame
  c.spec_body.assign(ns, -1);
  std::vector<Mat3> relR(ns, Mat3::identity());  // spec body frame in the frame of its moving ancestor (or the world)
  std::vector<std::array<double, 3>> relp(ns, {0, 0, 0});
  for (int b = 0; b < ns; ++b) {
    const BodySpec& sb = s.bodies[b];
    require(sb.parent < b, "body " + sb.name + ": its parent must come first");
    const Mat3 Rb = Mat3::quat(sb.quat);
    double qn = 0;
    for (int k = 0; k < 4; ++k) qn += sb.quat[k] * sb.quat[k];
    require(std::fabs(qn - 1) < 1e-6, "body " + sb.name + ": quat must be a unit quaternion");
    if (sb.joint != JOINT_FIXED) {
      require(sb.joint == JOINT_FREE || sb.joint == JOINT_HINGE || sb.joint == JOINT_SLIDE, "body " + sb.name + ": joint type");
      const int i = c.nb++;
      c.spec_body[b] = i;
      c.body_spec.push_back(b);
      c.body_name.push_back(sb.name);
      const int pm = sb.parent >= 0 ? c.spec_body[sb.parent] : -1;
      require(sb.joint != JOINT_FREE || pm < 0, "body " + sb.name + ": a free joint only at a root");
      c.body_parent.push_back(pm);
      // frame in the moving parent: the parent's rel pose composed with this body's pos / quat
      Mat3 R = Mat3::identity();
      double p[3] = {0, 0, 0};
      if (sb.parent >= 0) { R = relR[sb.parent]; p[0] = relp[sb.parent][0]; p[1] = relp[sb.parent][1]; p[2] = relp[sb.parent][2]; }
      double lp[3];
      R.apply(sb.pos, lp);
      const Mat3 Rn = R * Rb;
      double q[4];
      detail::mat_to_quat(Rn, q);
      for (int k = 0; k < 3; ++k) c.body_pos.push_back(p[k] + lp[k]);
      for (int k = 0; k < 4; ++k) c.body_quat.push_back(q[k]);
      relR[b] = Mat3::identity();
      relp[b] = {0, 0, 0};
    } else {
      require(sb.parent >= 0, "body " + sb.name + ": a fixed body welded to the world is static: leave it out");
      c.spec_body[b] = c.spec_body[sb.parent];
      double lp[3];
      relR[sb.parent].apply(sb.pos, lp);
      relR[b] = relR[sb.parent] * Rb;
      for (int k = 0; k < 3; ++k) relp[b][k] = relp[sb.parent][k] + lp[k];
      require(c.spec_body[b] >= 0, "body " + sb.name + ": a fixed body welded to the world is static: leave it out");
    }
  }
  for (int b = 0; b < ns; ++b) {
    double q[4];
    detail::mat_to_quat(relR[b], q);
    for (int k = 0; k < 3; ++k) c.spec_pos.push_back(relp[b][k]);
    for (int k = 0; k < 4; ++k) c.spec_quat.push_back(q[k]);
  }
  const int nb = c.nb;
  require(nb >= 1 && nb <= NW_CAP_NB, "1 to " + std::to_string(NW_CAP_NB) + " moving bodies");
  c.body_depth.assign(nb, 0);
  for (int i = 0; i < nb; ++i) c.body_depth[i] = c.body_parent[i] < 0 ? 0 : c.body_depth[c.body_parent[i]] + 1;
  c.maxdepth = *std::max_element(c.body_depth.begin(), c.body_depth.end());
  // ---- joints (one per moving body), qpos and dof addresses
  for (int i = 0; i < nb; ++i) {
    const BodySpec& sb = s.bodies[c.body_spec[i]];
    c.jnt_type.push_back(sb.joint);
    double n = std::sqrt(sb.axis[0] * sb.axis[0] + sb.axis[1] * sb.axis[1] + sb.axis[2] * sb.axis[2]);
    require(sb.joint == JOINT_FREE || n > 0, "body " + sb.name + ": zero joint axis");
    for (int k = 0; k < 3; ++k) { c.jnt_axis.push_back(sb.joint == JOINT_FREE ? 0 : sb.axis[k] / n); c.jnt_pos.push_back(0); }
    c.body_qposadr.push_back(c.nq);
    c.body_dofadr.push_back(c.nv);
    const int nd = sb.joint == JOINT_FREE ? 6 : 1;
    c.body_dofnum.push_back(nd);
    if (sb.joint == JOINT_FREE) {  // qpos0: the body's pose in the world
      for (int k = 0; k < 3; ++k) c.qpos0.push_back(c.body_pos[3 * i + k]);
      for (int k = 0; k < 4; ++k) c.qpos0.push_back(c.body_quat[4 * i + k]);
      c.nq += 7;
    } else {
      c.qpos0.push_back(0);
      c.nq += 1;
    }
    c.nv += nd;
  }
  c.free = c.jnt_type[0] == JOINT_FREE;
  require(c.nv <= NW_CAP_NV, "at most " + std::to_string(NW_CAP_NV) + " dofs");
  // ---- inertia of every moving body with the bodies merged into it, in its frame
  c.body_mass.assign(nb, 0);
  c.body_ipos.assign(3 * nb, 0);
  c.body_inertia.assign(6 * nb, 0);
  for (int i = 0; i < nb; ++i) {
    double M = 0, C[3] = {0, 0, 0};
    std::vector<int> parts;
    for (int b = 0; b < ns; ++b)
      if (c.spec_body[b] == i) parts.push_back(b);
    std::vector<std::array<double, 3>> cs;
    std::vector<Mat3> Is;
    for (int b : parts) {
      const BodySpec& sb = s.bodies[b];
      double ci[3];
      relR[b].apply(sb.ipos, ci);
      for (int k = 0; k < 3; ++k) ci[k] += relp[b][k];
      const double* I = sb.inertia;
      const Mat3 Ib = {{I[0], I[3], I[4], I[3], I[1], I[5], I[4], I[5], I[2]}};
      Is.push_back(relR[b] * Ib * relR[b].transpose());
      cs.push_back({ci[0], ci[1], ci[2]});
      M += sb.mass;
      for (int k = 0; k < 3; ++k) C[k] += sb.mass * ci[k];
    }
    for (int k = 0; k < 3; ++k) C[k] /= std::max(M, 1e-30);
    double I[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    for (size_t t = 0; t < parts.size(); ++t) {
      const double m = s.bodies[parts[t]].mass, d[3] = {cs[t][0] - C[0], cs[t][1] - C[1], cs[t][2] - C[2]};
      const double dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) I[3 * a + b] += Is[t].m[3 * a + b] + m * ((a == b ? dd : 0) - d[a] * d[b]);
    }
    c.body_mass[i] = M;
    for (int k = 0; k < 3; ++k) c.body_ipos[3 * i + k] = C[k];
    const double v[6] = {I[0], I[4], I[8], I[1], I[2], I[5]};
    for (int k = 0; k < 6; ++k) c.body_inertia[6 * i + k] = v[k];
    require(M > 0, "body " + c.body_name[i] + " (with its merged bodies) has no mass");
  }
  // ---- dofs: parents first; a free joint's dofs form a chain
  const int nv = c.nv;
  c.dof_body.assign(nv, 0);
  c.dof_parent.assign(nv, -1);
  c.dof_armature.assign(nv, 0);
  c.dof_damping.assign(nv, 0);
  for (int i = 0; i < nb; ++i) {
    const BodySpec& sb = s.bodies[c.body_spec[i]];
    const int p = c.body_parent[i];
    for (int j = 0; j < c.body_dofnum[i]; ++j) {
      const int k = c.body_dofadr[i] + j;
      c.dof_body[k] = i;
      c.dof_parent[k] = j > 0 ? k - 1 : (p >= 0 ? c.body_dofadr[p] + c.body_dofnum[p] - 1 : -1);
      c.dof_armature[k] = sb.armature;
      c.dof_damping[k] = sb.damping;
    }
  }
  c.dof_depth.assign(nv, 0);
  for (int k = 0; k < nv; ++k) c.dof_depth[k] = c.dof_parent[k] < 0 ? 0 : c.dof_depth[c.dof_parent[k]] + 1;
  c.maxd = *std::max_element(c.dof_depth.begin(), c.dof_depth.end()) + 1;
  require(c.maxd <= NW_CAP_MAXD, "dof chains of at most " + std::to_string(NW_CAP_MAXD));
  c.dof_chain.assign(nv * c.maxd, -1);  // ancestors-or-self, root first: dof_chain[k][dof_depth[a]] = a
  for (int k = 0; k < nv; ++k)
    for (int x = k; x >= 0; x = c.dof_parent[x]) c.dof_chain[k * c.maxd + c.dof_depth[x]] = x;
  // tree-sparse lower triangle of M: row k holds (k, k), (k, parent), ... at m_adr[k] + (depth k - depth j)
  c.m_adr.assign(nv, 0);
  for (int k = 0; k < nv; ++k) { c.m_adr[k] = c.nm; c.nm += c.dof_depth[k] + 1; }
  require(c.nm <= NW_CAP_NM, "at most " + std::to_string(NW_CAP_NM) + " nonzeros in M");
  c.m_row.assign(c.nm, 0);
  c.m_col.assign(c.nm, 0);
  for (int k = 0; k < nv; ++k)
    for (int t = 0; t <= c.dof_depth[k]; ++t) {
      c.m_row[c.m_adr[k] + t] = k;
      c.m_col[c.m_adr[k] + t] = c.dof_chain[k * c.maxd + c.dof_depth[k] - t];
    }
  c.mcol_adr.assign(1, 0);  // entries (k, j), k a strict descendant of j, grouped by the column j
  for (int j = 0; j < nv; ++j) {
    for (int e = 0; e < c.nm; ++e)
      if (c.m_col[e] == j && c.m_row[e] != j) c.mcol_ent.push_back(e);
    c.mcol_adr.push_back(int(c.mcol_ent.size()));
  }
  if (c.mcol_ent.empty()) c.mcol_ent.push_back(0);
  c.body_last.assign(nb, 0);
  c.body_mask.assign(nb, 0);
  for (int i = 0; i < nb; ++i) {
    c.body_last[i] = c.body_dofadr[i] + c.body_dofnum[i] - 1;
    for (int t = 0; t <= c.dof_depth[c.body_last[i]]; ++t) c.body_mask[i] |= uint64_t(1) << c.dof_chain[c.body_last[i] * c.maxd + t];
  }
  // ---- actuators on joints
  std::vector<int> dof_act(nv, -1);
  for (const ActuatorSpec& a : s.actuators) {
    require(a.body >= 0 && a.body < ns && c.spec_body[a.body] >= 0 && c.body_spec[c.spec_body[a.body]] == a.body,
            "actuators act on the joint of a moving body");
    const int i = c.spec_body[a.body];
    require(c.jnt_type[i] == JOINT_HINGE || c.jnt_type[i] == JOINT_SLIDE, "actuators on hinge or slide joints");
    const int k = c.body_dofadr[i];
    require(dof_act[k] < 0, "one actuator per joint");
    dof_act[k] = c.nu++;
    c.act_dof.push_back(k);
    c.act_qpos.push_back(c.body_qposadr[i]);
    c.act_gear.push_back(a.gear);
    c.act_gain.push_back(a.gain);
    for (int t = 0; t < 3; ++t) c.act_bias.push_back(a.bias[t]);
    c.act_ctrlrange.push_back(a.ctrllimited ? a.ctrlrange[0] : -INFINITY);
    c.act_ctrlrange.push_back(a.ctrllimited ? a.ctrlrange[1] : INFINITY);
    c.act_forcerange.push_back(a.forcelimited ? a.forcerange[0] : -INFINITY);
    c.act_forcerange.push_back(a.forcelimited ? a.forcerange[1] : INFINITY);
  }
  require(c.nu <= NW_CAP_NU, "at most " + std::to_string(NW_CAP_NU) + " actuators");
  // ---- joint limits
  for (int i = 0; i < nb; ++i) {
    const BodySpec& sb = s.bodies[c.body_spec[i]];
    if (!sb.limited || sb.joint == JOINT_FREE) continue;
    c.lim_qpos.push_back(c.body_qposadr[i]);
    c.lim_dof.push_back(c.body_dofadr[i]);
    c.lim_range.push_back(sb.range[0]);
    c.lim_range.push_back(sb.range[1]);
    c.lim_margin.push_back(sb.margin);
    c.lim_solref.push_back(sb.solref.timeconst);
    c.lim_solref.push_back(sb.solref.dampratio);
    const double si[5] = {sb.solimp.dmin, sb.solimp.dmax, sb.solimp.width, sb.solimp.mid, sb.solimp.power};
    for (double v : si) c.lim_solimp.push_back(v);
    ++c.nl;
  }
  // ---- the plane and the contact candidates: every sphere, and both end spheres of every capsule
  const PlaneSpec& pl = s.plane;
  const double pn = std::sqrt(pl.normal[0] * pl.normal[0] + pl.normal[1] * pl.normal[1] + pl.normal[2] * pl.normal[2]);
  require(pn > 0, "plane normal");
  for (int k = 0; k < 3; ++k) { c.plane_normal[k] = pl.normal[k] / pn; c.plane_pos[k] = pl.pos[k]; }
  for (size_t g = 0; g < s.geoms.size(); ++g) {
    const GeomSpec& sg = s.geoms[g];
    require(sg.body >= 0 && sg.body < ns, "geom body");
    const int i = c.spec_body[sg.body];
    if (i < 0) continue;
    require(sg.type == GEOM_SPHERE || sg.type == GEOM_CAPSULE, "geoms are spheres or capsules");
    double gp[3];
    relR[sg.body].apply(sg.pos, gp);
    for (int k = 0; k < 3; ++k) gp[k] += relp[sg.body][k];
    const Mat3 gR = relR[sg.body] * Mat3::quat(sg.quat);
    const double mix = detail::solmix(sg.solmix, pl.solmix);
    Candidate cd{};
    cd.body = i;
    cd.geom = int(g);
    cd.radius = sg.radius;
    cd.axis[0] = gR.m[2]; cd.axis[1] = gR.m[5]; cd.axis[2] = gR.m[8];
    cd.friction = std::max(sg.friction, pl.friction);
    cd.margin = std::max(sg.margin, pl.margin);
    cd.gap = std::max(sg.gap, pl.gap);
    cd.solref[0] = mix * sg.solref.timeconst + (1 - mix) * pl.solref.timeconst;
    cd.solref[1] = mix * sg.solref.dampratio + (1 - mix) * pl.solref.dampratio;
    const double a[5] = {sg.solimp.dmin, sg.solimp.dmax, sg.solimp.width, sg.solimp.mid, sg.solimp.power};
    const double b[5] = {pl.solimp.dmin, pl.solimp.dmax, pl.solimp.width, pl.solimp.mid, pl.solimp.power};
    for (int k = 0; k < 5; ++k) cd.solimp[k] = mix * a[k] + (1 - mix) * b[k];
    if (sg.type == GEOM_SPHERE) {
      cd.kind = 0;
      for (int k = 0; k < 3; ++k) cd.pos[k] = gp[k];
      c.cand.push_back(cd);
    } else {
      cd.kind = 1;
      for (int sign : {1, -1}) {
        for (int k = 0; k < 3; ++k) cd.pos[k] = gp[k] + sign * cd.axis[k] * sg.halflength;
        c.cand.push_back(cd);
      }
    }
  }
  c.nc = int(c.cand.size());
  c.maxcon = std::min(s.opt.max_contacts > 0 ? s.opt.max_contacts : std::max(c.nc, 1), NW_CAP_MAXCON);
  // ---- options
  c.timestep = s.opt.timestep;
  c.iterations = s.opt.iterations;
  c.tolerance = s.opt.tolerance;
  c.impratio = s.opt.impratio;
  c.implicit = s.opt.implicitfast;
  for (int k = 0; k < 3; ++k) c.gravity[k] = s.opt.gravity[k];
  compute_invweights(c);
  return c;
}

inline Tables pack(const Model& c) {
  Tables t;
  t.nb = c.nb; t.nv = c.nv; t.nq = c.nq; t.nu = c.nu; t.nl = c.nl; t.nc = c.nc; t.nm = c.nm;
  t.maxd = c.maxd; t.maxdepth = c.maxdepth; t.maxcon = c.maxcon; t.implicit = c.implicit; t.iterations = c.iterations;
  t.dt = float(c.timestep); t.tolerance = float(c.tolerance); t.impratio = float(c.impratio);
  auto f = [](const std::vector<double>& v) { return std::vector<float>(v.begin(), v.end()); };
  auto nz = [](std::vector<int> v) { if (v.empty()) v.push_back(0); return v; };
  auto nzf = [](std::vector<float> v, float x = 0.f) { if (v.empty()) v.push_back(x); return v; };
  // packed index lists of the tree-sparse kernels, 10 bits per index (model.py's _packed_lists)
  auto idx = [&](int i, int j) { return c.m_adr[i] + c.dof_depth[i] - c.dof_depth[j]; };
  t.fpadr.assign(c.nv + 1, 0);
  for (int k = 0; k < c.nv; ++k) {
    const int dk = c.dof_depth[k];
    const int* ch = &c.dof_chain[k * c.maxd];
    for (int ti = 0; ti < dk; ++ti)
      for (int tj = 0; tj <= ti; ++tj) {
        const int i = ch[ti], j = ch[tj];
        t.fp.push_back(idx(i, j) | idx(k, i) << 10 | idx(k, j) << 20);
      }
    t.fpadr[k + 1] = int(t.fp.size());
  }
  t.fp = nz(t.fp);
  if (c.mcol_adr.back() > 0)
    for (int e : c.mcol_ent) t.cl.push_back(e | c.m_row[e] << 10);
  t.cl = nz(t.cl);
  t.mvadr.push_back(0);
  for (int i = 0; i < c.nv; ++i) {
    const int a = c.m_adr[i], d = c.dof_depth[i];
    for (int s = 0; s <= d; ++s) t.mv.push_back((a + s) | c.m_col[a + s] << 10);
    for (int p = c.mcol_adr[i]; p < c.mcol_adr[i + 1]; ++p) t.mv.push_back(c.mcol_ent[p] | c.m_row[c.mcol_ent[p]] << 10);
    t.mvadr.push_back(int(t.mv.size()));
  }
  t.madr = c.m_adr; t.ddepth = c.dof_depth; t.mcadr = c.mcol_adr; t.mrow = c.m_row; t.mcol = c.m_col;
  t.bparent = c.body_parent; t.bdepth = c.body_depth; t.jtype = c.jnt_type; t.bqadr = c.body_qposadr; t.bdadr = c.body_dofadr;
  t.blast = c.body_last;
  t.chadr.assign(1, 0);
  for (int b = 0; b < c.nb; ++b) {
    for (int k = 0; k < c.nb; ++k)
      if (c.body_parent[k] == b) t.ch.push_back(k);
    t.chadr.push_back(int(t.ch.size()));
  }
  t.ch = nz(t.ch);
  for (uint64_t m : c.body_mask) { t.bmask.push_back(unsigned(m & 0xffffffffu)); t.bmask.push_back(unsigned(m >> 32)); }
  t.bpos = f(c.body_pos); t.bquat = f(c.body_quat); t.jaxis = f(c.jnt_axis); t.jpos = f(c.jnt_pos);
  t.bmass = f(c.body_mass); t.bipos = f(c.body_ipos); t.binert = f(c.body_inertia);
  t.dbody = c.dof_body; t.dchain = c.dof_chain;
  t.dact.assign(c.nv, -1);
  for (int a = 0; a < c.nu; ++a) t.dact[c.act_dof[a]] = a;
  t.darm = f(c.dof_armature); t.ddamp = f(c.dof_damping); t.dinvw = f(c.dof_invweight0);
  t.aqpos = nz(c.act_qpos);
  t.again = nzf(f(c.act_gain)); t.agear = nzf(f(c.act_gear)); t.abias = nzf(f(c.act_bias));
  auto clampinf = [](std::vector<float> v) { for (float& x : v) x = std::max(-3e38f, std::min(3e38f, x)); return v; };
  t.actrl = nzf(clampinf(f(c.act_ctrlrange))); t.afrc = nzf(clampinf(f(c.act_forcerange)));
  t.lqpos = nz(c.lim_qpos); t.ldof = nz(c.lim_dof);
  t.lrange = nzf(f(c.lim_range)); t.lmargin = nzf(f(c.lim_margin)); t.lsolref = nzf(f(c.lim_solref)); t.lsolimp = nzf(f(c.lim_solimp));
  for (const Candidate& cd : c.cand) {
    t.cbody.push_back(cd.body); t.ckind.push_back(cd.kind);
    for (int k = 0; k < 3; ++k) { t.cpos.push_back(float(cd.pos[k])); t.caxis.push_back(float(cd.axis[k])); }
    t.crad.push_back(float(cd.radius)); t.cinvw.push_back(float(cd.invweight)); t.cfric.push_back(float(cd.friction));
    t.cmargin.push_back(float(cd.margin)); t.cgap.push_back(float(cd.gap));
    t.csolref.push_back(float(cd.solref[0])); t.csolref.push_back(float(cd.solref[1]));
    for (int k = 0; k < 5; ++k) t.csolimp.push_back(float(cd.solimp[k]));
  }
  t.cbody = nz(t.cbody); t.ckind = nz(t.ckind);
  t.cpos = nzf(t.cpos); t.caxis = nzf(t.caxis); t.crad = nzf(t.crad); t.cinvw = nzf(t.cinvw); t.cfric = nzf(t.cfric);
  t.cmargin = nzf(t.cmargin); t.cgap = nzf(t.cgap); t.csolref = nzf(t.csolref); t.csolimp = nzf(t.csolimp);
  for (int k = 0; k < 3; ++k) t.plane.push_back(float(c.plane_normal[k]));
  for (int k = 0; k < 3; ++k) t.plane.push_back(float(c.plane_pos[k]));
  t.grav = f(std::vector<double>(c.gravity, c.gravity + 3));
  return t;
}

// The kernel's view of the tables (newton_kernel.h's nw_model at run time). The tables must outlive it.
inline kernel::nw_model view(const Tables& t) {
  kernel::nw_model m{};
  m.nb = t.nb; m.nv = t.nv; m.nq = t.nq; m.nu = t.nu; m.nl = t.nl; m.nc = t.nc; m.nm = t.nm; m.maxd = t.maxd;
  m.maxdepth = t.maxdepth; m.maxcon = t.maxcon; m.implicit = t.implicit; m.iterations = t.iterations;
  m.dt = t.dt; m.tolerance = t.tolerance; m.impratio = t.impratio;
  m.madr = t.madr.data(); m.ddepth = t.ddepth.data(); m.fpadr = t.fpadr.data(); m.mcadr = t.mcadr.data(); m.fp = t.fp.data();
  m.cl = t.cl.data(); m.mv = t.mv.data(); m.mvadr = t.mvadr.data(); m.mrow = t.mrow.data(); m.mcol = t.mcol.data();
  m.bparent = t.bparent.data(); m.bdepth = t.bdepth.data(); m.jtype = t.jtype.data(); m.bqadr = t.bqadr.data();
  m.bdadr = t.bdadr.data(); m.blast = t.blast.data(); m.chadr = t.chadr.data(); m.ch = t.ch.data(); m.bmask = t.bmask.data();
  m.bpos = t.bpos.data(); m.bquat = t.bquat.data(); m.jaxis = t.jaxis.data(); m.jpos = t.jpos.data(); m.bmass = t.bmass.data();
  m.bipos = t.bipos.data(); m.binert = t.binert.data();
  m.dbody = t.dbody.data(); m.dchain = t.dchain.data(); m.dact = t.dact.data();
  m.darm = t.darm.data(); m.ddamp = t.ddamp.data(); m.dinvw = t.dinvw.data();
  m.aqpos = t.aqpos.data(); m.lqpos = t.lqpos.data(); m.ldof = t.ldof.data();
  m.again = t.again.data(); m.agear = t.agear.data(); m.abias = t.abias.data(); m.actrl = t.actrl.data(); m.afrc = t.afrc.data();
  m.lrange = t.lrange.data(); m.lmargin = t.lmargin.data(); m.lsolref = t.lsolref.data(); m.lsolimp = t.lsolimp.data();
  m.cbody = t.cbody.data(); m.ckind = t.ckind.data(); m.cpos = t.cpos.data(); m.crad = t.crad.data(); m.caxis = t.caxis.data();
  m.cinvw = t.cinvw.data(); m.cfric = t.cfric.data(); m.cmargin = t.cmargin.data(); m.cgap = t.cgap.data();
  m.csolref = t.csolref.data(); m.csolimp = t.csolimp.data(); m.plane = t.plane.data(); m.grav = t.grav.data();
  return m;
}

// MuJoCo's dof_invweight0 and body_invweight0 at qpos0 (mj_setConst), with the kernel's own mass matrix (float32)
inline void compute_invweights(Model& c) {
  c.dof_invweight0.assign(c.nv, 0);
  c.body_invweight0.assign(2 * c.nb, 0);
  for (Candidate& cd : c.cand) cd.invweight = 0;
  const Tables t = pack(c);
  const kernel::nw_model md = view(t);
  std::vector<kernel::nw_ws> ws(1);
  kernel::nw_ws& w = ws[0];
  for (int k = 0; k < c.nq; ++k) w.qpos[k] = float(c.qpos0[k]);
  for (int k = 0; k < c.nv; ++k) w.qvel[k] = 0.f;
  for (int k = 0; k < c.nu; ++k) w.ctrl[k] = 0.f;
  kernel::nw_smooth(md, w, 0, nullptr);
  std::vector<float> L(w.M, w.M + c.nm);
  L.push_back(0.f);
  kernel::nw_factor(md, L.data(), 0);
  std::vector<float> x(c.nv + 1);
  auto quad = [&](const std::vector<double>& v) {  // v' M^-1 v
    for (int k = 0; k < c.nv; ++k) x[k] = float(v[k]);
    x[c.nv] = 0.f;
    kernel::nw_solve(md, L.data(), x.data(), 0);
    double s = 0;
    for (int k = 0; k < c.nv; ++k) s += v[k] * x[k];
    return s;
  };
  std::vector<double> e(c.nv);
  for (int i = 0; i < c.nb; ++i) {
    const int a = c.body_dofadr[i];
    if (c.jnt_type[i] == JOINT_FREE) {
      double tr = 0, rot = 0;
      for (int j = 0; j < 6; ++j) {
        std::fill(e.begin(), e.end(), 0.0);
        e[a + j] = 1;
        (j < 3 ? tr : rot) += quad(e);
      }
      for (int j = 0; j < 3; ++j) { c.dof_invweight0[a + j] = tr / 3; c.dof_invweight0[a + 3 + j] = rot / 3; }
    } else {
      std::fill(e.begin(), e.end(), 0.0);
      e[a] = 1;
      c.dof_invweight0[a] = quad(e);
    }
  }
  // body Jacobians at the centers of mass: translation cdof_lin + cdof_ang x (p - com), rotation cdof_ang
  for (int i = 0; i < c.nb; ++i) {
    double p[3];
    for (int r = 0; r < 3; ++r)
      p[r] = w.xpos[i][r] + w.xmat[i][3 * r] * c.body_ipos[3 * i] + w.xmat[i][3 * r + 1] * c.body_ipos[3 * i + 1] +
             w.xmat[i][3 * r + 2] * c.body_ipos[3 * i + 2];
    const double off[3] = {p[0] - w.com[0], p[1] - w.com[1], p[2] - w.com[2]};
    double tr = 0, rot = 0;
    for (int r = 0; r < 6; ++r) {
      for (int k = 0; k < c.nv; ++k) {
        e[k] = 0;
        if (!((c.body_mask[i] >> k) & 1)) continue;
        const float* cd = w.cdof[k];
        if (r < 3) {
          const double cr[3] = {cd[1] * off[2] - cd[2] * off[1], cd[2] * off[0] - cd[0] * off[2], cd[0] * off[1] - cd[1] * off[0]};
          e[k] = cr[r] + cd[3 + r];
        } else {
          e[k] = cd[r - 3];
        }
      }
      (r < 3 ? tr : rot) += quad(e);
    }
    c.body_invweight0[2 * i] = tr / 3;
    c.body_invweight0[2 * i + 1] = rot / 3;
  }
  for (Candidate& cd : c.cand) cd.invweight = c.body_invweight0[2 * cd.body];  // + the plane's (static): 0
}

}  // namespace newton
}  // namespace tds
