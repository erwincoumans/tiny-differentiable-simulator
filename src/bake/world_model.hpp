#pragma once

// A world of URDF robots and objects on a ground plane, built from a
// tds::WorldSpec (world_spec.hpp), with functions that map input arrays to
// output arrays and have no branches on the input values, so that
// world_codegen.hpp can trace them into batched kernels.
//
// state:   q of all bodies, then qd of all bodies (see Body::q_offset).
//          A floating base has q = (quaternion xyzw, position, joints) and
//          qd = (angular velocity, linear velocity in world coordinates,
//          joints).
// control: per controlled body, the PD targets, kp and kd of each actuated
//          joint ("pd"), followed by a feed-forward torque of each with
//          Control::feedforward, or the joint torques ("torque").
//
// A time step either runs as one function, step: state, control ->
// next_state, or split into three, so that the iterations of the contact
// solver are not unrolled in the generated code:
//   contact:   state, control -> velocity (the joint velocities after the
//              unconstrained dynamics), mlcp (the matrix A and vector b of
//              the contact problem), jacobian (of the contact velocities),
//              factor (of the mass matrices) and contact_distance
//   pgs:       mlcp, lambda_init -> lambda, one projected Gauss-Seidel
//              iteration, repeated by the kernel (a loop function)
//   integrate: state, velocity, jacobian, factor, lambda -> next_state
// lambda are the contact impulses: the normal impulses of all contacts, then
// the impulses along the first and the second friction direction.
//
// The contact points are the same in every step: each pair of colliding
// geometries gives a fixed number of contact points, which only push when
// their distance is negative. All contacts of all bodies are solved together.
//
// With the solver "external" (WorldSpec::solver), another engine finds and
// solves all contacts of the bodies' links, and the kernels have no
// contacts. Each time step of length dt runs
//   predict:      state, control -> velocity, as the contact function above
//   articulation: state, control -> factor (of the mass matrices, with the
//                 armature of the implicit PD) and dof_axis (see
//                 write_dof_axes), as often as the engine needs them
//   advance:      state, velocity -> next_state (the positions integrated
//                 with the joint velocities that the engine solved) and
//                 links (the poses of the links at next_state)
// The engine can build the contact rows of the links from dof_axis and the
// response of the bodies to their impulses from factor.
//
// With the solver "slots" (WorldSpec::solver), the contacts are an input of
// the step: each contact slot (WorldSpec::ContactSlot) of a body is a
// manifold of a link with a static surface, of up to P points, found by
// another engine or filled by the user, and the step solves them, the body's
// loop closures (WorldSpec::Loop) and its dynamics as Metamorphysics solves a
// robot's manifolds (the soft step of Box2D v3), see step_slots:
//   step: state, control, contacts, impulses -> next_state, impulses_next,
//         links (the poses at next_state), dof_axis (see write_dof_axes)
// contacts, per slot (contacts_dim() in all): the normal (x, y, z, world,
//   from the surface toward the link), the friction coefficient, then per
//   point: its world position at the step's start (x, y, z), its separation
//   along the normal (negative: overlapping) and whether it is in use (1, 0).
// impulses, the accumulated impulses of the warm start (impulses_dim()):
//   per slot the P normal impulses, the two friction impulses at the friction
//   centre (along perp(normal) and normal x perp(normal)... see step_slots)
//   and the twist impulse, then per body its loops' row impulses.

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "dynamics/forward_dynamics.hpp"
#include "dynamics/integrator.hpp"
#include "dynamics/jacobian.hpp"
#include "dynamics/kinematics.hpp"
#include "dynamics/mass_matrix.hpp"
#include "urdf/urdf_cache.hpp"
#include "world.hpp"
#include "world_spec.hpp"

namespace tds {

template <typename Algebra>
class WorldModel {
 public:
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  using VectorX = typename Algebra::VectorX;
  using MatrixX = typename Algebra::MatrixX;
  using Matrix3X = typename Algebra::Matrix3X;
  using MultiBody = tds::MultiBody<Algebra>;
  using Transform = tds::Transform<Algebra>;
  using Pose = tds::Pose<Algebra>;
  using Geometry = tds::Geometry<Algebra>;
  using ContactPoint = tds::ContactPoint<Algebra>;

  struct Body {
    std::string name;
    MultiBody* mb{nullptr};
    bool is_ground{false};
    // name of the root link of the URDF
    std::string base_link;
    // offsets of q and qd of the body in the state, and of qd in the
    // velocity array
    int q_offset{0};
    int qd_offset{0};
    int velocity_offset{0};
    // control inputs
    std::string control_mode{"none"};
    int control_offset{0};
    std::vector<int> actuated_links;
    std::vector<double> default_kp;
    std::vector<double> default_kd;
    // maximum torque per actuated joint, < 0 for none
    std::vector<double> effort_limits;
    // "pd" with a feed-forward torque per actuated joint
    bool feedforward{false};
    // per actuated joint: lower, upper, stiffness and damping of its limits
    // (see apply_control), stiffness and damping 0 for none
    std::vector<std::array<double, 4>> limits;
    double armature{0};
    bool implicit_pd{true};
    std::vector<double> default_q;
    double friction{-1};
    bool collide_all{true};
    std::set<std::string> collide_with;
    // the bodies that a collision geometry collides with, if it is not the
    // bodies of the body
    std::map<const Geometry*, std::pair<bool, std::set<std::string>>>
        geometry_collides_with;
    // offsets in the poses and links arrays (in poses, 7 numbers each)
    int visual_offset{0};
    int num_visuals{0};
    int link_offset{0};
    int num_links{0};
    int index{0};
    // the factorization of the mass matrix M = L^T D L: the parent of each
    // degree of freedom in the kinematic tree (-1 for none), and in the
    // factor array, D(i) at factor_index[i] followed by L(i, j) for the
    // ancestors j = parent[i], parent[parent[i]], ...
    std::vector<int> parent;
    std::vector<int> factor_index;
    int factor_offset{0};
    int factor_size{0};
    bool in_contact{false};
    // the degrees of freedom that move each link (index link + 1, the base
    // is -1), ancestors first
    std::vector<std::vector<int>> link_dofs;
    // a clamped PD keeps its implicit inertia (WorldSpec::Control)
    bool clamp_implicit{false};
    // loop closures (WorldSpec::Loop), their links' indices (-1: the base)
    struct LoopClosure {
      int link_a, link_b, num_rows;
      std::array<double, 3> anchor_a, anchor_b, axis_a, axis_b;
    };
    std::vector<LoopClosure> loops;
    // the loops' rows in use, (loop, row), and those left out (see
    // choose_loop_rows), and where their impulses are
    std::vector<std::pair<int, int>> loop_rows;
    std::vector<std::pair<int, int>> dropped_loop_rows;
    int loop_impulse_offset{0};
    // contact slots (solver "slots"): link, points, offsets in contacts and
    // impulses, and the other body (-1: a static surface) and its link
    struct Slot {
      int link, points, contact_offset, impulse_offset;
      int other{-1}, other_link{-1};
      int rows_offset{0};
    };
    std::vector<Slot> slots;
    // the other bodies' names of the slots (resolved once all are added)
    std::vector<std::pair<std::string, std::string>> slot_others;
    // per actuated joint: its rotor inertia, passive damping, coupling
    // (WorldSpec::Control::Coupling: the partner's actuator, -1 for none) and
    // stops (lower > upper for none)
    std::vector<double> armatures;
    std::vector<double> joint_damping;
    struct JointCoupling {
      int partner{-1};
      double stiffness{0}, damping{0}, multiplier{1}, offset{0};
    };
    std::vector<JointCoupling> couplings;
    std::vector<std::array<double, 2>> stops;
    bool has_stops{false};
    double gravity_scale{1};
    // mass and principal inertia from the "params" input (WorldSpec::Body)
    bool inertia_input{false};
    struct InertiaInput {
      int link;
      std::string field;
      tds::RigidBodyInertia<Algebra> nominal;
      int width() const { return field == "com_offset" ? 3 : 1; }
    };
    std::vector<InertiaInput> inertia_inputs;
    tds::RigidBodyInertia<Algebra>& inertia(int link) {
      return link < 0 ? mb->base_rbi() : (*mb)[link].rbi;
    }
    int param_offset{0};
    // (Soft::step_rows) where the stops' joint inertias are in rows, and a
    // free body's inverse inertia and mass
    int stop_offset{0};
    int rigid_offset{0};

    int control_dim() const {
      const int n = static_cast<int>(actuated_links.size());
      return control_mode == "pd"       ? (feedforward ? 4 : 3) * n
             : control_mode == "torque" ? n
                                        : 0;
    }
  };

  // a pair of geometries that collide
  struct GeometryPair {
    int body_a, link_a, geom_a;
    int body_b, link_b, geom_b;
    int num_points;
    double friction;
  };

  struct Contact {
    int body_a, link_a, body_b, link_b;
    ContactPoint point;
    double friction;
  };

  WorldSpec spec;
  UrdfCache<Algebra> cache;
  World<Algebra> world;
  CollisionDispatcher<Algebra> dispatcher;
  std::vector<Body> bodies;
  std::vector<GeometryPair> pairs;
  // the contact problem
  int num_contacts{0};
  // warnings about the world, such as unsupported collision pairs
  std::vector<std::string> warnings;

  Scalar dt;

  explicit WorldModel(const WorldSpec& world_spec) : spec(world_spec) {
    dt = Algebra::from_double(spec.dt);
    world.set_gravity(Vector3(Algebra::from_double(spec.gravity[0]),
                              Algebra::from_double(spec.gravity[1]),
                              Algebra::from_double(spec.gravity[2])));
    if (spec.has_ground && !external_contacts() && !slots_mode()) add_ground();
    for (const auto& body_spec : spec.bodies) add_body(body_spec);
    resolve_slot_others();
    assign_offsets();
    if (!external_contacts() && !slots_mode()) find_geometry_pairs();
    setup_factorization();
    assign_slot_offsets();
  }

  // whether another engine solves the contacts, see above
  bool external_contacts() const { return spec.solver == "external"; }
  // whether the contacts are inputs of the step (solver "slots"), see above
  bool slots_mode() const { return spec.solver == "slots"; }
  // whether the slots' points are anchors on both sides (Soft::local_anchors,
  // see step_manifolds)
  bool local_anchors() const { return slots_mode() && spec.soft.local_anchors; }
  // the floats of a contact slot of P points in contacts, see above (with
  // local anchors: 8 per point, see step_manifolds)
  int slot_floats(int points) const {
    return 4 + (local_anchors() ? 8 : 5) * points;
  }
  int contacts_dim() const { return contacts_dim_; }
  int impulses_dim() const { return impulses_dim_; }
  // Per-world inertial parameters. Slots use absolute mass and principal
  // moments. Articulations use scale factors and local center offsets.
  int params_dim() const { return params_dim_; }
  // whether the slots' rows are built once per world step (Soft::step_rows)
  bool step_rows() const { return local_anchors() && spec.soft.step_rows; }
  int rows_dim() const { return rows_dim_; }
  std::vector<double> default_params() const {
    std::vector<double> p(params_dim_, 0.);
    for (const auto& b : bodies) {
      int offset = b.param_offset;
      for (const auto& input : b.inertia_inputs) {
        if (input.width() == 1) p[offset] = 1.;
        offset += input.width();
      }
      if (!b.inertia_input) continue;
      p[b.param_offset] = 1;
      for (int k = 1; k < 4; ++k) p[b.param_offset + k] = 0.01;
    }
    return p;
  }

  // Each trace (predict, articulation, contact or step) starts from the
  // URDF values, even when several fields refer to the same link.
  void set_inertia_params(const Scalar* params) {
    for (auto& b : bodies) {
      for (const auto& input : b.inertia_inputs)
        b.inertia(input.link) = input.nominal;
      int offset = b.param_offset;
      for (const auto& input : b.inertia_inputs) {
        auto& rbi = b.inertia(input.link);
        if (input.field == "com_offset") {
          for (int k = 0; k < 3; ++k) rbi.com[k] += params[offset + k];
        } else {
          if (input.field == "mass_scale") rbi.mass *= params[offset];
          rbi.inertia *= params[offset];
        }
        offset += input.width();
      }
    }
  }

  WorldModel(const WorldModel&) = delete;
  WorldModel& operator=(const WorldModel&) = delete;

  int state_dim() const { return state_dim_; }
  int control_dim() const { return control_dim_; }
  // sum of the qd of all bodies
  int velocity_dim() const { return velocity_dim_; }
  // number of rows of the contact problem
  int mlcp_rows() const { return 3 * num_contacts; }
  // the nonzero elements of the matrix A (see a_index_), and the vector b
  int mlcp_dim() const { return a_nnz_ + mlcp_rows(); }
  int jacobian_dim() const { return mlcp_rows() * velocity_dim_; }
  // the factorizations of the mass matrices of the bodies in contact
  int factor_dim() const { return factor_dim_; }
  // the world motion vectors of the degrees of freedom, see write_dof_axes
  int dof_axis_dim() const { return 6 * velocity_dim_; }
  int num_visuals() const { return num_visuals_; }
  int poses_dim() const { return 7 * num_visuals_; }
  int num_links() const { return num_links_; }
  int links_dim() const { return 7 * num_links_; }

  const Body& body(const std::string& name) const {
    for (const auto& b : bodies) {
      if (b.name == name) return b;
    }
    throw std::runtime_error("No body \"" + name + "\".");
  }

  std::vector<double> default_state() const {
    std::vector<double> state(state_dim_, 0.);
    for (const auto& b : bodies) {
      std::copy(b.default_q.begin(), b.default_q.end(),
                state.begin() + b.q_offset);
    }
    return state;
  }

  // the PD targets are the default joint positions
  std::vector<double> default_control() const {
    std::vector<double> control(control_dim_, 0.);
    for (const auto& b : bodies) {
      if (b.control_mode != "pd") continue;
      const int n = static_cast<int>(b.actuated_links.size());
      for (int i = 0; i < n; ++i) {
        const auto& link = b.mb->links()[b.actuated_links[i]];
        control[b.control_offset + i] = b.default_q[link.q_index];
        control[b.control_offset + n + i] = b.default_kp[i];
        control[b.control_offset + 2 * n + i] = b.default_kd[i];
      }
    }
    return control;
  }

  void set_state(const Scalar* state) {
    for (auto& b : bodies) {
      if (b.is_ground) continue;
      b.mb->initialize();
      for (int i = 0; i < b.mb->dof(); ++i) {
        b.mb->q(i) = state[b.q_offset + i];
      }
      for (int i = 0; i < b.mb->dof_qd(); ++i) {
        b.mb->qd(i) = state[b.qd_offset + i];
      }
    }
  }

  void get_state(Scalar* state) const {
    for (const auto& b : bodies) {
      if (b.is_ground) continue;
      for (int i = 0; i < b.mb->dof(); ++i) {
        state[b.q_offset + i] = b.mb->q(i);
      }
      for (int i = 0; i < b.mb->dof_qd(); ++i) {
        state[b.qd_offset + i] = b.mb->qd(i);
      }
    }
  }

  // Joint torques from the control, forward dynamics and the integration of
  // the accelerations into the velocities. Leaves the link transforms at the
  // positions of the state.
  void dynamics(const Scalar* control) {
    for (auto& b : bodies) {
      if (b.is_ground) continue;
      apply_control(b, control);
      tds::forward_dynamics(*b.mb, gravity_of(b));
      b.mb->clear_forces();
      integrate_euler_qdd(*b.mb, dt);
    }
  }

  // the gravity on a body (Body::gravity_scale)
  Vector3 gravity_of(const Body& b) const {
    if (b.gravity_scale == 1) return world.get_gravity();
    return world.get_gravity() * Algebra::from_double(b.gravity_scale);
  }

  // the contact points of all geometry pairs, after dynamics()
  std::vector<Contact> compute_contacts() {
    std::vector<Contact> contacts;
    std::vector<ContactPoint> points;
    for (const auto& pair : pairs) {
      const MultiBody* mb_a = bodies[pair.body_a].mb;
      const MultiBody* mb_b = bodies[pair.body_b].mb;
      const Pose pose_a = geometry_pose(*mb_a, pair.link_a, pair.geom_a);
      const Pose pose_b = geometry_pose(*mb_b, pair.link_b, pair.geom_b);
      points.resize(0);
      const int n = dispatcher.compute_contacts(
          mb_a->collision_geometries(pair.link_a)[pair.geom_a], pose_a,
          mb_b->collision_geometries(pair.link_b)[pair.geom_b], pose_b,
          points);
      if (n != pair.num_points || static_cast<int>(points.size()) != n) {
        throw std::runtime_error(
            "WorldModel: unexpected number of contact points.");
      }
      for (const auto& p : points) {
        contacts.push_back(
            {pair.body_a, pair.link_a, pair.body_b, pair.link_b, p,
             pair.friction});
      }
    }
    return contacts;
  }

  // Sets up the contact problem after dynamics(): the matrix A (row-major)
  // and vector b in mlcp, the constraint Jacobian J (row-major, mlcp_rows x
  // velocity_dim) of the contact velocities, and the factorization of the
  // mass matrices for integrate() (see factor_dim()).
  //
  // The mass matrix M of each body is factorized as M = L^T D L, where L has
  // the sparsity of the kinematic tree (Featherstone, Rigid Body Dynamics
  // Algorithms, section 6.5), then A = J M^-1 J^T = Z^T D^-1 Z with
  // Z = L^-T J^T.
  void contact_problem(Scalar* mlcp, Scalar* jacobian, Scalar* factor,
                       Scalar* contact_distance) {
    const std::vector<Contact> contacts = compute_contacts();
    const int n_c = static_cast<int>(contacts.size());
    const int m = 3 * n_c;
    const int n = velocity_dim_;
    // constraint Jacobian rows: normal of each contact, then the friction
    // directions, J = [J_a, -J_b] of the contact point velocities
    MatrixX jac(m, n);
    Algebra::set_zero(jac);
    VectorX b(m);
    Algebra::set_zero(b);
    const Scalar erp = Algebra::from_double(spec.contact.erp);
    const Scalar restitution = Algebra::from_double(spec.contact.restitution);
    for (int i = 0; i < n_c; ++i) {
      const Contact& c = contacts[i];
      const ContactPoint& cp = c.point;
      contact_distance[i] = cp.distance;
      const Scalar collision = where_lt(cp.distance, Algebra::zero(),
                                        Algebra::one(), Algebra::zero());
      Body& body_a = bodies[c.body_a];
      Body& body_b = bodies[c.body_b];
      const int n_a = body_a.mb->dof_qd();
      const int n_b = body_b.mb->dof_qd();
      Matrix3X jac_a(3, n_a), jac_b(3, n_b);
      Vector3 vel_a = Algebra::zero3(), vel_b = Algebra::zero3();
      if (n_a > 0) {
        jac_a = point_jacobian2(*body_a.mb, c.link_a, cp.world_point_on_a,
                                false);
        vel_a = jac_a * VectorX(body_a.mb->qd());
      }
      if (n_b > 0) {
        jac_b = point_jacobian2(*body_b.mb, c.link_b, cp.world_point_on_b,
                                false);
        vel_b = jac_b * VectorX(body_b.mb->qd());
      }
      const Vector3 rel_vel = vel_a - vel_b;
      const Scalar normal_rel_vel = Algebra::dot(cp.world_normal_on_b, rel_vel);
      // Baumgarte stabilization
      const Scalar baumgarte_rel_vel = erp * cp.distance / dt;
      b[i] = (-(Algebra::one() + restitution) * normal_rel_vel -
              baumgarte_rel_vel) *
             collision;
      Vector3 fr_direction1, fr_direction2;
      MultiBodyConstraintSolver<Algebra>::plane_space(
          cp.world_normal_on_b, fr_direction1, fr_direction2);
      fr_direction1 *= collision;
      fr_direction2 *= collision;
      b[n_c + i] = -Algebra::dot(fr_direction1, rel_vel);
      b[2 * n_c + i] = -Algebra::dot(fr_direction2, rel_vel);
      const Vector3 directions[3] = {cp.world_normal_on_b * collision,
                                     fr_direction1, fr_direction2};
      for (int d = 0; d < 3; ++d) {
        const int row = d * n_c + i;
        if (n_a > 0) {
          VectorX ja = Algebra::mul_transpose(jac_a, directions[d]);
          for (int k : link_dofs(body_a, c.link_a)) {
            jac(row, body_a.velocity_offset + k) += ja[k];
          }
        }
        if (n_b > 0) {
          VectorX jb = Algebra::mul_transpose(jac_b, directions[d]);
          for (int k : link_dofs(body_b, c.link_b)) {
            jac(row, body_b.velocity_offset + k) -= jb[k];
          }
        }
      }
    }
    for (int r = 0; r < m; ++r) {
      for (int k = 0; k < n; ++k) jacobian[r * n + k] = jac(r, k);
    }
    MatrixX A(m, m);
    Algebra::set_zero(A);
    for (auto& body : bodies) {
      const int n_k = body.mb->dof_qd();
      if (n_k == 0 || !body.in_contact) continue;
      MatrixX mass(n_k, n_k);
      mass_matrix(*body.mb, &mass);
      factorize(body, mass, factor + body.factor_offset);
      // Z = L^-T J^T, of the rows of J that involve the body
      std::vector<int> rows;
      for (int r = 0; r < m; ++r) {
        const int c = r % n_c;
        if (contacts[c].body_a == body.index ||
            contacts[c].body_b == body.index) {
          rows.push_back(r);
        }
      }
      std::vector<std::vector<Scalar>> z(rows.size());
      for (size_t r = 0; r < rows.size(); ++r) {
        z[r].resize(n_k);
        for (int k = 0; k < n_k; ++k) {
          z[r][k] = jac(rows[r], body.velocity_offset + k);
        }
        solve_lt(body, factor + body.factor_offset, z[r].data());
      }
      // A += Z^T D^-1 Z
      std::vector<Scalar> inv_d(n_k);
      for (int k = 0; k < n_k; ++k) {
        inv_d[k] = Algebra::one() /
                   factor[body.factor_offset + body.factor_index[k]];
      }
      for (size_t r = 0; r < rows.size(); ++r) {
        for (size_t s = 0; s <= r; ++s) {
          Scalar sum = Algebra::zero();
          for (int k = 0; k < n_k; ++k) sum += z[r][k] * inv_d[k] * z[s][k];
          A(rows[r], rows[s]) += sum;
          if (s != r) A(rows[s], rows[r]) += sum;
        }
      }
    }
    // constraint force mixing, necessary for fixed base systems that cannot
    // move along the friction directions
    const Scalar cfm = Algebra::from_double(spec.contact.cfm);
    for (int r = 0; r < m; ++r) {
      for (int s = 0; s < m; ++s) {
        const int k = a_index_[r * m + s];
        if (k >= 0) mlcp[k] = r == s ? A(r, s) + cfm : A(r, s);
      }
      mlcp[a_nnz_ + r] = b[r];
    }
  }

  // One projected Gauss-Seidel iteration of the contact problem: the normal
  // impulses are in [0, 1e5], the friction impulses in
  // [-mu lambda_n, mu lambda_n].
  void pgs_iteration(const Scalar* mlcp, const Scalar* lambda,
                     Scalar* lambda_next) const {
    const int n_c = num_contacts;
    const int m = 3 * n_c;
    const Scalar* A = mlcp;
    const Scalar* b = mlcp + a_nnz_;
    for (int i = 0; i < m; ++i) lambda_next[i] = lambda[i];
    Scalar* x = lambda_next;
    for (int i = 0; i < m; ++i) {
      Scalar delta = Algebra::zero();
      for (int j = 0; j < m; j++) {
        const int k = a_index_[i * m + j];
        if (j != i && k >= 0) delta += A[k] * x[j];
      }
      x[i] = (b[i] - delta) / A[a_index_[i * m + i]];
      if (i < n_c) {
        x[i] = Algebra::max(x[i], Algebra::zero());
        x[i] = Algebra::min(x[i], Algebra::fraction(100000, 1));
      } else {
        Scalar s = x[i % n_c];
        s = where_lt(s, Algebra::zero(), Algebra::zero(), s);
        const Scalar mu = Algebra::from_double(contact_friction_[i % n_c]);
        x[i] = Algebra::max(x[i], -mu * s);
        x[i] = Algebra::min(x[i], mu * s);
      }
    }
  }

  // Project the extrapolated impulses before each PGS sweep, following Yuval Tassa's
  // MuJoCo implementation (https://github.com/google-deepmind/mujoco/commit/c499f7f2).
  // Momentum comes from Nesterov (1983), https://www.mathnet.ru/eng/dan/v269/i3/p543.
  // Mazhar, Heyn, Negrut and Tasora (2015), https://doi.org/10.1145/2735627,
  // applied momentum and restart to frictional contact using projected gradient
  // descent (APGD). Here the existing PGS sweep supplies the correction.
  //
  // State = [current impulses, previous impulses, sweeps since restart].
  // One restart decision per world. Use AD conditionals so a baked kernel
  // can restart at run time, independently of the state used for tracing.
  void nesterov_iteration(const Scalar* mlcp, const Scalar* x, Scalar* next) const {
    const int m = 3 * num_contacts;
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    const Scalar k = x[2 * m];
    const Scalar beta = Algebra::max(zero, (k - one) / (k + one + one));
    std::vector<Scalar> y(m);
    for (int i = 0; i < m; ++i) {
      const Scalar v = x[i] + beta * (x[i] - x[m + i]);
      Scalar projected;
      if (i < num_contacts) {
        projected = Algebra::min(Algebra::max(v, zero), Algebra::fraction(100000, 1));
      } else {
        const int j = i % num_contacts;
        const Scalar bound = Algebra::from_double(contact_friction_[j]) * y[j];
        projected = Algebra::min(Algebra::max(v, -bound), bound);
      }
      y[i] = where_lt(zero, beta, projected, x[i]);
    }
    pgs_iteration(mlcp, y.data(), next);
    // Adapt O'Donoghue and Candes, "Adaptive Restart for Accelerated Gradient
    // Schemes" (https://doi.org/10.1007/s10208-013-9150-3), per world.
    // Restart if the sweep's correction opposes the projected extrapolation.
    Scalar dot = zero;
    for (int i = 0; i < m; ++i) {
      dot += (next[i] - y[i]) * (y[i] - x[i]);
      next[m + i] = x[i];
    }
    next[2 * m] = where_lt(dot, zero, zero, k + one);
  }

  // The contact setup of a time step, see the split time step above.
  void contact(const Scalar* state, const Scalar* control, Scalar* velocity,
               Scalar* mlcp, Scalar* jacobian, Scalar* factor,
               Scalar* contact_distance) {
    set_state(state);
    dynamics(control);
    for (const auto& b : bodies) {
      for (int i = 0; i < b.mb->dof_qd(); ++i) {
        velocity[b.velocity_offset + i] = b.mb->qd(i);
      }
    }
    contact_problem(mlcp, jacobian, factor, contact_distance);
  }

  // Integrates the joint velocities after the contact impulses lambda,
  // qd = velocity + M^-1 J^T lambda.
  void integrate(const Scalar* state, const Scalar* velocity,
                 const Scalar* jacobian, const Scalar* factor,
                 const Scalar* lambda, Scalar* next_state) {
    set_state(state);
    const int n = velocity_dim_;
    const int n_c = num_contacts;
    std::vector<Scalar> g(n, Algebra::zero());
    // J^T lambda, only the nonzero elements of J
    int c = 0;
    for (const auto& pair : pairs) {
      for (int p = 0; p < pair.num_points; ++p, ++c) {
        for (int d = 0; d < 3; ++d) {
          const int row = d * n_c + c;
          for (int side = 0; side < 2; ++side) {
            const Body& b = bodies[side == 0 ? pair.body_a : pair.body_b];
            const int link = side == 0 ? pair.link_a : pair.link_b;
            if (b.mb->dof_qd() == 0) continue;
            for (int k : link_dofs(b, link)) {
              const int column = b.velocity_offset + k;
              g[column] += jacobian[row * n + column] * lambda[row];
            }
          }
        }
      }
    }
    for (auto& b : bodies) {
      if (b.is_ground) continue;
      const int n_k = b.mb->dof_qd();
      Scalar* x = g.data() + b.velocity_offset;
      if (b.in_contact) solve(b, factor + b.factor_offset, x);
      for (int i = 0; i < n_k; ++i) {
        b.mb->qd(i) = velocity[b.velocity_offset + i] + x[i];
      }
      tds::integrate_euler(*b.mb, dt);
    }
    get_state(next_state);
  }

  // A whole time step, with iterations of the contact solver.
  void step(const Scalar* state, const Scalar* control, Scalar* next_state,
            int iterations = -1) {
    if (iterations < 0) iterations = spec.contact.iterations;
    const int m = mlcp_rows();
    std::vector<Scalar> velocity(velocity_dim_), mlcp(mlcp_dim()),
        jacobian(jacobian_dim()), factor(factor_dim()),
        distance(num_contacts), lambda(m), lambda_next(m);
    contact(state, control, velocity.data(), mlcp.data(), jacobian.data(),
            factor.data(), distance.data());
    const bool momentum = spec.contact.nesterov && m && iterations > 2;
    if (momentum) {
      lambda.resize(2 * m + 1);
      lambda_next.resize(2 * m + 1);
    }
    for (auto& v : lambda) v = Algebra::zero();
    for (int it = 0; it < iterations; ++it) {
      if (momentum) {
        nesterov_iteration(mlcp.data(), lambda.data(), lambda_next.data());
      } else {
        pgs_iteration(mlcp.data(), lambda.data(), lambda_next.data());
      }
      std::swap(lambda, lambda_next);
    }
    integrate(state, velocity.data(), jacobian.data(), factor.data(),
              lambda.data(), next_state);
  }

  // The functions of a time step with the solver "external", see above.

  // The joint velocities after the unconstrained dynamics.
  void predict(const Scalar* state, const Scalar* control, Scalar* velocity) {
    set_state(state);
    dynamics(control);
    for (const auto& b : bodies) {
      for (int i = 0; i < b.mb->dof_qd(); ++i) {
        velocity[b.velocity_offset + i] = b.mb->qd(i);
      }
    }
  }

  // The factorization of the mass matrices (see factor_dim()), with the
  // armature that the implicit PD of the control adds, and the world motion
  // vectors of the degrees of freedom (see write_dof_axes).
  void articulation(const Scalar* state, const Scalar* control, Scalar* factor,
                    Scalar* dof_axis) {
    set_state(state);
    for (auto& b : bodies) {
      const int n = b.mb->dof_qd();
      if (b.is_ground || n == 0) continue;
      apply_control(b, control);
      b.mb->clear_forces();
      tds::forward_kinematics(*b.mb, b.mb->q(), b.mb->qd());
      MatrixX mass(n, n);
      mass_matrix(*b.mb, &mass);
      factorize(b, mass, factor + b.factor_offset);
      write_dof_axes(b, dof_axis);
    }
  }

  // The positions integrated with the joint velocities, and the world poses
  // of the links at the new positions (as links()).
  void advance(const Scalar* state, const Scalar* velocity, Scalar* next_state,
               Scalar* links) {
    set_state(state);
    for (auto& b : bodies) {
      if (b.is_ground) continue;
      for (int i = 0; i < b.mb->dof_qd(); ++i) {
        b.mb->qd(i) = velocity[b.velocity_offset + i];
      }
      tds::integrate_euler(*b.mb, dt);
    }
    get_state(next_state);
    write_links(links);
  }

  // world poses (position, quaternion xyzw) of the visual shapes of all
  // bodies, for rendering
  void poses(const Scalar* state, Scalar* poses) {
    set_state(state);
    int j = 0;
    for (auto& b : bodies) {
      if (b.is_ground) continue;
      tds::forward_kinematics(*b.mb, b.mb->q(), b.mb->qd());
      for (const auto& X_visual : b.mb->X_visuals()) {
        write_pose(b.mb->base_X_world() * X_visual, poses, j);
      }
      for (const auto& link : *b.mb) {
        for (const auto& X_visual : link.X_visuals) {
          write_pose(link.X_world * X_visual, poses, j);
        }
      }
    }
  }

  // world poses of the base and the links of all bodies
  void links(const Scalar* state, Scalar* links) {
    set_state(state);
    write_links(links);
  }

  // ---- The solver "slots" ------------------------------------------------

  // A damped spring of `hertz` and damping ratio zeta for a step h: Box2D
  // v3's b2MakeSoft (Metamorphysics' makeSoft).
  struct Softness {
    double bias_rate{0}, mass_scale{0}, impulse_scale{0};
  };
  static Softness make_soft(double hertz, double zeta, double h) {
    Softness s;
    if (hertz == 0) return s;
    const double omega = 2 * M_PI * hertz;
    const double a1 = 2 * zeta + h * omega;
    const double a2 = h * omega * a1;
    const double a3 = 1 / (1 + a2);
    s.bias_rate = omega / a1;
    s.mass_scale = a2 * a3;
    s.impulse_scale = a3;
    return s;
  }

  // The world motion vectors of the degrees of freedom of a body after
  // forward kinematics, as write_dof_axes: angular w and linear v (at the
  // world origin), so that a point p of a link moves with the sum of
  // (v + w x p) qd(i) over link_dofs.
  void dof_axes(const Body& b, std::vector<Vector3>& w,
                std::vector<Vector3>& v) const {
    MultiBody& mb = *b.mb;
    const int n = mb.dof_qd();
    w.assign(n, Algebra::zero3());
    v.assign(n, Algebra::zero3());
    if (mb.is_floating()) {
      const Vector3 x = mb.base_X_world().translation;
      for (int k = 0; k < 3; ++k) {
        Vector3 e = Algebra::zero3();
        e[k] = Algebra::one();
        w[k] = e;
        v[k] = Algebra::cross(x, e);
        v[3 + k] = e;
      }
    }
    for (const auto& link : mb) {
      if (link.joint_type == JOINT_FIXED) continue;
      if (link.joint_type == JOINT_SPHERICAL) {
        throw std::runtime_error(
            "WorldModel: spherical joints are not supported with the solver "
            "\"slots\".");
      }
      const tds::MotionVector<Algebra> s = link.X_world.apply_inverse(link.S);
      w[link.qd_index] = s.top;
      v[link.qd_index] = s.bottom;
    }
  }

  const Transform& link_transform(const Body& b, int link) const {
    return link < 0 ? b.mb->base_X_world() : b.mb->links()[link].X_world;
  }

  static Vector3 vec3(const std::array<double, 3>& a) {
    return Vector3(Algebra::from_double(a[0]), Algebra::from_double(a[1]),
                   Algebra::from_double(a[2]));
  }

  // A loop at the links' poses now: its anchors, both axes and the two
  // directions perpendicular to A's axis (Bullet's btPlaneSpace1, as
  // Metamorphysics' loopFrame).
  struct LoopFrame {
    Vector3 pa, pb, xa, xb, u1, u2;
  };
  LoopFrame loop_frame(const Body& b,
                       const typename Body::LoopClosure& l) const {
    const Transform& ta = link_transform(b, l.link_a);
    const Transform& tb = link_transform(b, l.link_b);
    LoopFrame f;
    f.pa = ta.apply(vec3(l.anchor_a));
    f.pb = tb.apply(vec3(l.anchor_b));
    f.xa = ta.rotation * vec3(l.axis_a);
    f.xb = tb.rotation * vec3(l.axis_b);
    const Vector3& a = f.xa;
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    const Scalar tiny = Algebra::from_double(1e-30);
    const Scalar big = where_gt(a[2] * a[2], Algebra::from_double(0.5), one,
                                zero);
    const Scalar k1 = one / Algebra::sqrt(a[1] * a[1] + a[2] * a[2] + tiny);
    const Scalar k2 = one / Algebra::sqrt(a[0] * a[0] + a[1] * a[1] + tiny);
    const Vector3 u1a(zero, -a[2] * k1, a[1] * k1);
    const Vector3 u1b(-a[1] * k2, a[0] * k2, zero);
    f.u1 = u1a * big + u1b * (one - big);
    f.u2 = Algebra::cross(a, f.u1);
    return f;
  }

  // Row k of a loop, as Metamorphysics' loopRow: k < 3 holds the anchors
  // together along u1, u2 and A's axis, a hinge's rows 3 and 4 keep the axes
  // aligned (angular about u1, u2). Its direction, whether it is angular,
  // and its position error C (dC/dt = J qd for J = J_A - J_B).
  static void loop_row(const LoopFrame& f, int k, Vector3& direction,
                       bool& twist, Scalar& error) {
    if (k < 3) {
      direction = k == 0 ? f.u1 : k == 1 ? f.u2 : f.xa;
      twist = false;
      error = Algebra::dot(f.pa - f.pb, direction);
    } else {
      direction = k == 3 ? f.u1 : f.u2;
      twist = true;
      error = Algebra::dot(Algebra::cross(f.xb, f.xa), direction);
    }
  }

  // MMP's perp: a unit vector perpendicular to the unit vector a
  static Vector3 perp(const Vector3& a) {
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    const Scalar big = where_gt(a[0] * a[0], Algebra::from_double(0.25), one,
                                zero);
    const Vector3 p = Vector3(a[1], -a[0], zero) * big +
                      Vector3(zero, a[2], -a[1]) * (one - big);
    return p * (one / Algebra::sqrt(Algebra::dot(p, p) +
                                    Algebra::from_double(1e-30)));
  }

  // The rows of the loops in use (left out: a row whose Jacobian is below
  // Soft::loop_min_norm2 at the initial state, such as the rows across the
  // plane of a planar linkage that a hinge's rows would hold). For the double
  // model; the traced model copies them (copy_loop_rows).
  void choose_loop_rows() {
    const std::vector<double> state = default_state();
    set_state(state.data());
    for (auto& b : bodies) {
      if (b.is_ground || b.loops.empty()) continue;
      MultiBody& mb = *b.mb;
      tds::forward_kinematics(mb, mb.q(), mb.qd());
      std::vector<Vector3> aw, av;
      dof_axes(b, aw, av);
      b.loop_rows.clear();
      b.dropped_loop_rows.clear();
      for (int l = 0; l < static_cast<int>(b.loops.size()); ++l) {
        const auto& loop = b.loops[l];
        const LoopFrame f = loop_frame(b, loop);
        for (int k = 0; k < loop.num_rows; ++k) {
          Vector3 d;
          bool twist;
          Scalar error;
          loop_row(f, k, d, twist, error);
          std::vector<double> J(mb.dof_qd(), 0.);
          for (int side = 0; side < 2; ++side) {
            const int link = side ? loop.link_b : loop.link_a;
            const Vector3 p = side ? f.pb : f.pa;
            for (int i : link_dofs(b, link)) {
              const double x = twist
                  ? Algebra::dot(d, aw[i])
                  : Algebra::dot(d, av[i] + Algebra::cross(aw[i], p));
              J[i] += side ? -x : x;
            }
          }
          double norm2 = 0;
          for (double x : J) norm2 += x * x;
          (norm2 >= spec.soft.loop_min_norm2 ? b.loop_rows : b.dropped_loop_rows)
              .push_back({l, k});
        }
      }
    }
    assign_slot_offsets();
  }

  template <typename Other>
  void copy_loop_rows(const WorldModel<Other>& other) {
    for (size_t i = 0; i < bodies.size(); ++i) {
      bodies[i].loop_rows = other.bodies[i].loop_rows;
      bodies[i].dropped_loop_rows = other.bodies[i].dropped_loop_rows;
    }
    assign_slot_offsets();
  }

  // Contacts at which the step is traced: every slot's normal up, friction
  // 1, its points not in use.
  std::vector<double> trace_contacts() const {
    std::vector<double> c(contacts_dim_, 0.);
    for (const auto& b : bodies) {
      for (const auto& slot : b.slots) {
        double* x = c.data() + slot.contact_offset;
        x[2] = 1;
        x[3] = 1;
        if (local_anchors()) {
          // (points apart, in use, slightly overlapping)
          for (int k = 0; k < slot.points; ++k) {
            double* p = x + 4 + 8 * k;
            p[0] = p[3] = 0.01 * (k + 1);
            p[1] = p[4] = 0.005 * k;
            p[6] = -1e-4;
            p[7] = 1;
          }
          continue;
        }
        for (int k = 0; k < slot.points; ++k) x[4 + 5 * k + 3] = 1;
      }
    }
    return c;
  }

  // A time step of the solver "slots": Metamorphysics' step of a robot with
  // one sub-step (MMP_GpuPgsContactSolverCUDA's manifold model,
  // MMP_ArticulationKernelsCUDA's robot rows and loops), with the contact
  // manifolds of the slots:
  //   1. the unconstrained velocities (implicit PD, forward dynamics),
  //   2. the rows at the step's start: per slot a normal row per point (the
  //      point moves with its link), two friction rows at the manifold's
  //      weighted friction centre and a twist row about the normal; per body
  //      its loops' rows, factored as one block (an exact projection),
  //   3. warm start: the accumulated impulses applied,
  //   4. push: the normal rows soft (or speculative, rigid with bias s / dt,
  //      for points apart), no friction; the loops rigid with a Baumgarte
  //      bias,
  //   5. the positions integrated, and the loops' Gauss-Newton position step,
  //   6. relax: the normal rows rigid at the separation now, then the twist
  //      and the friction (clamped to the disc of friction times the normal
  //      impulses), then the loops, rigid.
  void step_slots(const Scalar* state, const Scalar* control,
                  const Scalar* contacts, const Scalar* impulses,
                  Scalar* next_state, Scalar* impulses_next, Scalar* links,
                  Scalar* dof_axis) {
    set_state(state);
    dynamics(control);
    for (auto& b : bodies) {
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      step_slots_body(b, contacts, impulses, impulses_next);
    }
    get_state(next_state);
    write_links(links);
    for (const auto& b : bodies) {
      if (!b.is_ground && b.mb->dof_qd() > 0) write_dof_axes(b, dof_axis);
    }
  }

  // A sub-step of Metamorphysics' manifold model over the whole world
  // (Soft::local_anchors): MMP_GpuPgsContactSolverCUDA's sub-step, with
  // MMP_ArticulationKernelsCUDA's rows for the robots, all bodies' manifolds
  // solved together (Gauss-Seidel, the slots in order):
  //   1. per body: the control (implicit PD, passive damping, couplings), its
  //      mass matrix with the implicit terms, the stops (apply_stops), forward
  //      dynamics with the body's gravity: the unconstrained velocities; the
  //      mass matrix factored M = L^T D L,
  //   2. per slot the rows at the anchors' positions now: a normal row per
  //      point, two friction rows at the weighted friction centres, the twist
  //      row; a row has the Jacobians of both sides (the slot's link, and the
  //      other body's link unless it is a static surface),
  //   3. warm start (the accumulated impulses),
  //   4. push: the normal rows soft at the separation now (twice as stiff and
  //      half as damped against a static surface), speculative points rigid
  //      with bias s / dt,
  //   5. the positions integrated,
  //   6. relax: the normal rows rigid at the separation then, the twist and
  //      the friction (clamped to the disc of friction times the normal
  //      impulses).
  // The contacts are those of a world step of several sub-steps: per slot the
  // normal (world, from the other body or surface toward the slot's link) and
  // friction, then per point its anchor in the link's frame (3), its anchor
  // in the other body's link frame or, for a static surface, the world's (3),
  // the separation s0 when the anchors were found, and whether it is in use;
  // the separation now is s0 + n . (a - b) of the anchors' world positions
  // (equal when found), and the friction centres' weights use s0.
  //   step: state, control, contacts, impulses, params -> next_state,
  //         impulses_next, links
  void step_manifolds(const Scalar* state, const Scalar* control,
                      const Scalar* contacts, const Scalar* impulses,
                      const Scalar* params, Scalar* next_state,
                      Scalar* impulses_next, Scalar* links) {
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    auto c = [](double x) { return Algebra::from_double(x); };
    const auto& soft = spec.soft;
    const double h = spec.dt;
    const double hertz = std::min(soft.hertz, 0.125 / h);
    const Softness soft_static =
        make_soft(2 * hertz, 0.5 * soft.damping_ratio, h);
    const Softness soft_dynamic = make_soft(hertz, soft.damping_ratio, h);
    const double speculative = 4 * soft.linear_slop;
    const Scalar inv_h = one / dt;
    const Scalar tiny = c(1e-30);
    set_state(state);
    for (auto& b : bodies) {
      if (!b.inertia_input) continue;
      const Scalar* p = params + b.param_offset;
      const typename Algebra::Matrix3 inertia =
          Algebra::diagonal3(Vector3(p[1], p[2], p[3]));
      b.mb->base_rbi() =
          tds::RigidBodyInertia<Algebra>(p[0], Algebra::zero3(), inertia);
    }
    const int nb = static_cast<int>(bodies.size());
    std::vector<Row> qd(nb), factor(nb);
    std::vector<std::vector<Vector3>> aw(nb), av(nb);
    // a free body of mass properties from params (its base at its centre of
    // mass): M^-1 = diag(I_world^-1, 1 / m), no factorization
    using Matrix3 = typename Algebra::Matrix3;
    std::vector<Matrix3> inv_inertia(nb);
    std::vector<Scalar> inv_mass(nb, zero);
    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      MultiBody& mb = *b.mb;
      const int n = mb.dof_qd();
      apply_control(b, control);
      const bool rigid = b.inertia_input;
      MatrixX mass(n, n);
      if ((b.in_contact && !rigid) || b.has_stops) mass_matrix(mb, &mass);
      if (b.has_stops) apply_stops(b, mass);
      tds::forward_dynamics(mb, gravity_of(b));
      mb.clear_forces();
      integrate_euler_qdd(mb, dt);
      qd[i].resize(n);
      for (int k = 0; k < n; ++k) qd[i][k] = mb.qd(k);
      if (b.in_contact) {
        if (rigid) {
          const Scalar* p = params + b.param_offset;
          const Matrix3& R = mb.base_X_world().rotation;
          const Matrix3 local = Algebra::diagonal3(
              Vector3(one / p[1], one / p[2], one / p[3]));
          inv_inertia[i] = R * local * Algebra::transpose(R);
          inv_mass[i] = one / p[0];
        } else {
          factor[i].resize(b.factor_size);
          factorize(b, mass, factor[i].data());
        }
        dof_axes(b, aw[i], av[i]);  // at the sub-step's start
      }
    }

    // a row of both sides: the slot's link a and the other body's link b
    // (none for a static surface), J (velocity of a relative to b along the
    // direction) and the responses W = M^-1 J^T of each side
    struct TwoRow {
      int a{-1}, b{-1};
      Row Ja, Wa, Jb, Wb;
    };
    auto side_row = [&](int body, int link, const Vector3& p, const Vector3& d,
                        bool twist, const Scalar& scale) {
      Row J(bodies[body].mb->dof_qd(), zero);
      for (int k : link_dofs(bodies[body], link)) {
        J[k] = scale * (twist ? Algebra::dot(d, aw[body][k])
                              : Algebra::dot(d, av[body][k] +
                                                    Algebra::cross(aw[body][k], p)));
      }
      return J;
    };
    auto response = [&](int body, const Row& J) {
      Row w = J;
      if (bodies[body].inertia_input) {
        // (qd: angular velocity, then the velocity of the centre of mass)
        const Vector3 a = inv_inertia[body] * Vector3(J[0], J[1], J[2]);
        for (int k = 0; k < 3; ++k) {
          w[k] = a[k];
          w[3 + k] = J[3 + k] * inv_mass[body];
        }
        return w;
      }
      solve(bodies[body], factor[body].data(), w.data());
      return w;
    };
    auto make_row = [&](int a, int la, const Vector3& pa, int b, int lb,
                        const Vector3& pb, const Vector3& d, bool twist,
                        const Scalar& scale) {
      TwoRow r;
      r.a = a;
      r.b = b;
      r.Ja = side_row(a, la, pa, d, twist, scale);
      r.Wa = response(a, r.Ja);
      if (b >= 0) {
        r.Jb = side_row(b, lb, pb, d, twist, scale);
        r.Wb = response(b, r.Jb);
      }
      return r;
    };
    auto dotn = [&](const Row& x, const Row& y) {
      Scalar sum = zero;
      for (size_t k = 0; k < x.size(); ++k) sum += x[k] * y[k];
      return sum;
    };
    auto velocity = [&](const TwoRow& r) {
      Scalar v = dotn(r.Ja, qd[r.a]);
      if (r.b >= 0) v -= dotn(r.Jb, qd[r.b]);
      return v;
    };
    // J_r M^-1 J_s^T
    auto coupling = [&](const TwoRow& r, const TwoRow& s) {
      Scalar k = dotn(r.Ja, s.Wa);
      if (r.b >= 0) k += dotn(r.Jb, s.Wb);
      return k;
    };
    auto apply = [&](const TwoRow& r, const Scalar& impulse) {
      Row& x = qd[r.a];
      for (size_t k = 0; k < x.size(); ++k) x[k] += r.Wa[k] * impulse;
      if (r.b >= 0) {
        Row& y = qd[r.b];
        for (size_t k = 0; k < y.size(); ++k) y[k] -= r.Wb[k] * impulse;
      }
    };
    auto inverse = [&](const Scalar& k) {
      return where_gt(k, c(1e-12), one / (k + tiny), zero);
    };

    struct Manifold {
      int a{0}, la{0}, b{-1}, lb{-1}, points{0};
      const Softness* softness{nullptr};
      Vector3 normal;
      Scalar mu, any;
      std::vector<Vector3> anchor_a, anchor_b;
      Row s0, s, active, lever, mass_n, lambda;
      std::vector<TwoRow> rn;
      TwoRow rt1, rt2, rtw;
      Scalar K11, K12, K22, mass_tw, t1, t2, tw;
      int impulse_offset{0};
    };
    std::vector<Manifold> manifolds;
    for (int i = 0; i < nb; ++i) {
      const Body& body = bodies[i];
      for (const auto& slot : body.slots) {
        manifolds.emplace_back();
        Manifold& f = manifolds.back();
        const Scalar* x = contacts + slot.contact_offset;
        const Scalar* acc = impulses + slot.impulse_offset;
        f.a = i;
        f.la = slot.link;
        f.b = slot.other;
        f.lb = slot.other_link;
        f.points = slot.points;
        f.impulse_offset = slot.impulse_offset;
        f.softness = f.b >= 0 ? &soft_dynamic : &soft_static;
        f.normal = Vector3(x[0], x[1], x[2]);
        f.mu = x[3];
        const Transform& Xa = link_transform(body, f.la);
        Vector3 center_a = Algebra::zero3(), center_b = Algebra::zero3();
        std::vector<Vector3> pa(f.points), pb(f.points);
        Scalar total_weight = zero, count = zero;
        for (int k = 0; k < f.points; ++k) {
          const Scalar* p = x + 4 + 8 * k;
          f.anchor_a.push_back(Vector3(p[0], p[1], p[2]));
          f.anchor_b.push_back(Vector3(p[3], p[4], p[5]));
          pa[k] = Xa.apply(f.anchor_a[k]);
          pb[k] = f.b >= 0 ? link_transform(bodies[f.b], f.lb).apply(f.anchor_b[k])
                           : f.anchor_b[k];
          f.s0.push_back(p[6]);
          f.active.push_back(p[7]);
          f.s.push_back(p[6] + Algebra::dot(f.normal, pa[k] - pb[k]));
          count += p[7];
          // friction weight (MMP): clamp(2 - s0 / (4 slop), 1e-10, 1)
          const Scalar weight =
              p[7] * Algebra::min(Algebra::max(c(2) - p[6] / c(speculative),
                                               c(1e-10)),
                                  one);
          center_a += pa[k] * weight;
          center_b += pb[k] * weight;
          total_weight += weight;
        }
        f.any = where_gt(count, c(0.5), one, zero);
        const Scalar inv_weight = one / (total_weight + tiny);
        center_a = center_a * inv_weight;
        center_b = center_b * inv_weight;
        const Vector3 t1 = perp(f.normal);
        const Vector3 t2 = Algebra::cross(t1, f.normal);
        for (int k = 0; k < f.points; ++k) {
          // the twist friction's lever arm (MMP: from the friction centre)
          const Vector3 d = pa[k] - center_a;
          f.lever.push_back(f.active[k] * c(soft.twist_friction) *
                            Algebra::sqrt(Algebra::dot(d, d) + tiny));
          f.rn.push_back(make_row(f.a, f.la, pa[k], f.b, f.lb, pb[k], f.normal,
                                  false, f.active[k]));
          f.mass_n.push_back(inverse(coupling(f.rn[k], f.rn[k])));
          f.lambda.push_back(f.active[k] * acc[k]);
        }
        f.rt1 = make_row(f.a, f.la, center_a, f.b, f.lb, center_b, t1, false,
                         f.any);
        f.rt2 = make_row(f.a, f.la, center_a, f.b, f.lb, center_b, t2, false,
                         f.any);
        const Scalar k11 = coupling(f.rt1, f.rt1), k22 = coupling(f.rt2, f.rt2);
        const Scalar k12 = coupling(f.rt1, f.rt2);
        const Scalar inv_det = inverse(k11 * k22 - k12 * k12);
        f.K11 = inv_det * k22;
        f.K12 = -inv_det * k12;
        f.K22 = inv_det * k11;
        if (f.points > 1) {
          f.rtw = make_row(f.a, f.la, center_a, f.b, f.lb, center_b, f.normal,
                           true, f.any);
          f.mass_tw = inverse(coupling(f.rtw, f.rtw));
        }
        f.t1 = f.any * acc[f.points];
        f.t2 = f.any * acc[f.points + 1];
        f.tw = f.any * acc[f.points + 2];
      }
    }

    // warm start
    for (auto& f : manifolds) {
      for (int k = 0; k < f.points; ++k) apply(f.rn[k], f.lambda[k]);
      apply(f.rt1, f.t1);
      apply(f.rt2, f.t2);
      if (f.points > 1) apply(f.rtw, f.tw);
    }

    // push: soft normals at the separation now (speculative points rigid)
    for (auto& f : manifolds) {
      const Softness& st = *f.softness;
      for (int k = 0; k < f.points; ++k) {
        const Scalar s = f.s[k];
        const Scalar vn = velocity(f.rn[k]);
        const Scalar spec_point = where_gt(s, zero, one, zero);
        const Scalar soft_bias =
            Algebra::max(c(st.mass_scale * st.bias_rate) * s,
                         c(-soft.contact_speed));
        const Scalar bias =
            spec_point * s * inv_h + (one - spec_point) * soft_bias;
        const Scalar mass_scale =
            spec_point + (one - spec_point) * c(st.mass_scale);
        const Scalar impulse_scale = (one - spec_point) * c(st.impulse_scale);
        const Scalar old = f.lambda[k];
        const Scalar delta =
            -f.mass_n[k] * (mass_scale * vn + bias) - impulse_scale * old;
        const Scalar impulse = Algebra::max(old + delta, zero);
        f.lambda[k] = impulse;
        apply(f.rn[k], impulse - old);
      }
    }

    // the positions
    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      MultiBody& mb = *b.mb;
      for (int k = 0; k < mb.dof_qd(); ++k) mb.qd(k) = qd[i][k];
      tds::integrate_euler(mb, dt);
      tds::forward_kinematics(mb, mb.q(), mb.qd());
    }

    // relax: rigid normals at the separation now, twist and friction
    for (auto& f : manifolds) {
      const Transform& Xa = link_transform(bodies[f.a], f.la);
      Scalar total = zero, twist_limit = zero;
      for (int k = 0; k < f.points; ++k) {
        const Vector3 pb = f.b >= 0
            ? link_transform(bodies[f.b], f.lb).apply(f.anchor_b[k])
            : f.anchor_b[k];
        const Scalar s =
            f.s0[k] + Algebra::dot(f.normal, Xa.apply(f.anchor_a[k]) - pb);
        const Scalar vn = velocity(f.rn[k]);
        const Scalar bias = where_gt(s, zero, one, zero) * s * inv_h;
        const Scalar old = f.lambda[k];
        const Scalar impulse =
            Algebra::max(old - f.mass_n[k] * (vn + bias), zero);
        f.lambda[k] = impulse;
        apply(f.rn[k], impulse - old);
        total += impulse;
        twist_limit += f.lever[k] * impulse;
      }
      if (f.points > 1) {
        const Scalar limit = f.mu * twist_limit;
        const Scalar old = f.tw;
        const Scalar impulse = Algebra::min(
            Algebra::max(old - f.mass_tw * velocity(f.rtw), -limit), limit);
        f.tw = impulse;
        apply(f.rtw, impulse - old);
      } else {
        f.tw = zero;
      }
      {
        const Scalar v1 = velocity(f.rt1), v2 = velocity(f.rt2);
        Scalar n1 = f.t1 - (f.K11 * v1 + f.K12 * v2);
        Scalar n2 = f.t2 - (f.K12 * v1 + f.K22 * v2);
        const Scalar limit = f.mu * total;
        const Scalar length2 = n1 * n1 + n2 * n2;
        const Scalar scale = where_gt(
            length2, limit * limit, limit / Algebra::sqrt(length2 + tiny), one);
        n1 = n1 * scale;
        n2 = n2 * scale;
        apply(f.rt1, n1 - f.t1);
        apply(f.rt2, n2 - f.t2);
        f.t1 = n1;
        f.t2 = n2;
      }
    }

    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      for (int k = 0; k < b.mb->dof_qd(); ++k) b.mb->qd(k) = qd[i][k];
    }
    for (const auto& f : manifolds) {
      Scalar* out = impulses_next + f.impulse_offset;
      for (int k = 0; k < f.points; ++k) out[k] = f.lambda[k];
      out[f.points] = f.t1;
      out[f.points + 1] = f.t2;
      out[f.points + 2] = f.tw;
    }
    get_state(next_state);
    write_links(links);
  }

  // Soft::step_rows: the world step's start, once per world step: the rows of
  // all slots (as step_manifolds builds them at a sub-step's start), and the
  // joints' inertias of the stops, into rows (rows_dim(), see
  // slot_row_floats): the Jacobians over the links' chains and the responses
  // W = M^-1 J^T over the bodies' degrees of freedom of both sides, the
  // effective masses, the friction rows at the friction centres with their
  // inverse 2x2 mass, the twist row and lever arms.
  //   prepare: state, control, contacts, params -> rows
  void prepare_manifolds(const Scalar* state, const Scalar* control,
                         const Scalar* contacts, const Scalar* params,
                         Scalar* rows) {
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    auto c = [](double x) { return Algebra::from_double(x); };
    const auto& soft = spec.soft;
    const double speculative = 4 * soft.linear_slop;
    const Scalar tiny = c(1e-30);
    set_state(state);
    set_inertias(params);
    const int nb = static_cast<int>(bodies.size());
    std::vector<Row> factor(nb);
    std::vector<std::vector<Vector3>> aw(nb), av(nb);
    using Matrix3 = typename Algebra::Matrix3;
    std::vector<Matrix3> inv_inertia(nb);
    std::vector<Scalar> inv_mass(nb, zero);
    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      MultiBody& mb = *b.mb;
      const int n = mb.dof_qd();
      apply_control(b, control);
      const bool rigid = b.inertia_input;
      MatrixX mass(n, n);
      if ((b.in_contact && !rigid) || b.has_stops) {
        mass_matrix(mb, &mass);
      } else {
        tds::forward_kinematics(mb, mb.q(), mb.qd());
      }
      if (b.has_stops) {
        for (size_t a = 0; a < b.actuated_links.size(); ++a) {
          const int k = mb[b.actuated_links[a]].qd_index;
          rows[b.stop_offset + a] = mass(k, k);
        }
        apply_stops(b, mass);
      }
      if (!b.in_contact) continue;
      if (rigid) {
        const Scalar* p = params + b.param_offset;
        const Matrix3& R = mb.base_X_world().rotation;
        inv_inertia[i] = R *
                         Algebra::diagonal3(Vector3(one / p[1], one / p[2],
                                                    one / p[3])) *
                         Algebra::transpose(R);
        inv_mass[i] = one / p[0];
        Scalar* o = rows + b.rigid_offset;
        const Matrix3& I = inv_inertia[i];
        o[0] = I(0, 0);
        o[1] = I(0, 1);
        o[2] = I(0, 2);
        o[3] = I(1, 1);
        o[4] = I(1, 2);
        o[5] = I(2, 2);
        o[6] = inv_mass[i];
      } else {
        factor[i].resize(b.factor_size);
        factorize(b, mass, factor[i].data());
      }
      dof_axes(b, aw[i], av[i]);
    }
    auto side_row = [&](int body, int link, const Vector3& p, const Vector3& d,
                        bool twist, const Scalar& scale) {
      const auto& chain = link_dofs(bodies[body], link);
      Row J(chain.size());
      for (size_t k = 0; k < chain.size(); ++k) {
        const int dof = chain[k];
        J[k] = scale * (twist ? Algebra::dot(d, aw[body][dof])
                              : Algebra::dot(d, av[body][dof] +
                                                    Algebra::cross(aw[body][dof], p)));
      }
      return J;
    };
    auto response = [&](int body, int link, const Row& J) {
      const Body& b = bodies[body];
      const auto& chain = link_dofs(b, link);
      Row w(b.mb->dof_qd(), zero);
      for (size_t k = 0; k < chain.size(); ++k) w[chain[k]] = J[k];
      if (b.inertia_input) {
        const Vector3 a = inv_inertia[body] * Vector3(w[0], w[1], w[2]);
        for (int k = 0; k < 3; ++k) {
          w[3 + k] = w[3 + k] * inv_mass[body];
          w[k] = a[k];
        }
        return w;
      }
      solve(b, factor[body].data(), w.data());
      return w;
    };
    struct SideRows {
      Row Ja, Wa, Jb, Wb;
    };
    auto make_row = [&](int a, int la, const Vector3& pa, int b, int lb,
                        const Vector3& pb, const Vector3& d, bool twist,
                        const Scalar& scale) {
      SideRows r;
      r.Ja = side_row(a, la, pa, d, twist, scale);
      r.Wa = response(a, la, r.Ja);
      if (b >= 0) {
        r.Jb = side_row(b, lb, pb, d, twist, scale);
        r.Wb = response(b, lb, r.Jb);
      }
      return r;
    };
    auto dot_chain = [&](int body, int link, const Row& J, const Row& W) {
      const auto& chain = link_dofs(bodies[body], link);
      Scalar sum = zero;
      for (size_t k = 0; k < chain.size(); ++k) sum += J[k] * W[chain[k]];
      return sum;
    };
    auto inverse = [&](const Scalar& k) {
      return where_gt(k, c(1e-12), one / (k + tiny), zero);
    };
    for (int i = 0; i < nb; ++i) {
      const Body& body = bodies[i];
      for (const auto& slot : body.slots) {
        const Scalar* x = contacts + slot.contact_offset;
        Scalar* out = rows + slot.rows_offset;
        const int a = i, la = slot.link, b = slot.other, lb = slot.other_link;
        auto coupling = [&](const SideRows& r, const SideRows& q) {
          Scalar k = dot_chain(a, la, r.Ja, q.Wa);
          if (b >= 0) k += dot_chain(b, lb, r.Jb, q.Wb);
          return k;
        };
        const bool rigid_a = body.inertia_input;
        const bool rigid_b = b >= 0 && bodies[b].inertia_input;
        auto write = [&](const SideRows& r) {
          for (const auto& e : r.Ja) *out++ = e;
          if (!rigid_a) {
            for (const auto& e : r.Wa) *out++ = e;
          }
          for (const auto& e : r.Jb) *out++ = e;
          if (!rigid_b) {
            for (const auto& e : r.Wb) *out++ = e;
          }
        };
        const Vector3 normal(x[0], x[1], x[2]);
        const Transform& Xa = link_transform(body, la);
        Vector3 center_a = Algebra::zero3(), center_b = Algebra::zero3();
        std::vector<Vector3> pa(slot.points), pb(slot.points);
        Row active(slot.points);
        Scalar total_weight = zero, count = zero;
        for (int k = 0; k < slot.points; ++k) {
          const Scalar* p = x + 4 + 8 * k;
          pa[k] = Xa.apply(Vector3(p[0], p[1], p[2]));
          pb[k] = b >= 0 ? link_transform(bodies[b], lb).apply(
                               Vector3(p[3], p[4], p[5]))
                         : Vector3(p[3], p[4], p[5]);
          active[k] = p[7];
          count += p[7];
          const Scalar weight =
              p[7] * Algebra::min(Algebra::max(c(2) - p[6] / c(speculative),
                                               c(1e-10)),
                                  one);
          center_a += pa[k] * weight;
          center_b += pb[k] * weight;
          total_weight += weight;
        }
        const Scalar any = where_gt(count, c(0.5), one, zero);
        const Scalar inv_weight = one / (total_weight + tiny);
        center_a = center_a * inv_weight;
        center_b = center_b * inv_weight;
        for (int k = 0; k < slot.points; ++k) {
          const SideRows r = make_row(a, la, pa[k], b, lb, pb[k], normal,
                                      false, active[k]);
          write(r);
          *out++ = inverse(coupling(r, r));
        }
        const Vector3 t1 = perp(normal);
        const Vector3 t2 = Algebra::cross(t1, normal);
        const SideRows r1 =
            make_row(a, la, center_a, b, lb, center_b, t1, false, any);
        const SideRows r2 =
            make_row(a, la, center_a, b, lb, center_b, t2, false, any);
        write(r1);
        write(r2);
        const Scalar k11 = coupling(r1, r1), k22 = coupling(r2, r2);
        const Scalar k12 = coupling(r1, r2);
        const Scalar inv_det = inverse(k11 * k22 - k12 * k12);
        *out++ = inv_det * k22;
        *out++ = -inv_det * k12;
        *out++ = inv_det * k11;
        if (slot.points > 1) {
          const SideRows rt =
              make_row(a, la, center_a, b, lb, center_b, normal, true, any);
          write(rt);
          *out++ = inverse(coupling(rt, rt));
          for (int k = 0; k < slot.points; ++k) {
            const Vector3 d = pa[k] - center_a;
            *out++ = active[k] * c(soft.twist_friction) *
                     Algebra::sqrt(Algebra::dot(d, d) + tiny);
          }
        }
      }
    }
  }

  // Soft::step_rows: a sub-step with the rows of the world step's start
  // (prepare_manifolds), as step_manifolds otherwise.
  //   step: state, control, contacts, rows, impulses, params -> next_state,
  //         impulses_next
  void substep_manifolds(const Scalar* state, const Scalar* control,
                         const Scalar* contacts, const Scalar* rows,
                         const Scalar* impulses, const Scalar* params,
                         Scalar* next_state, Scalar* impulses_next) {
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    auto c = [](double x) { return Algebra::from_double(x); };
    const auto& soft = spec.soft;
    const double h = spec.dt;
    const double hertz = std::min(soft.hertz, 0.125 / h);
    const Softness soft_static =
        make_soft(2 * hertz, 0.5 * soft.damping_ratio, h);
    const Softness soft_dynamic = make_soft(hertz, soft.damping_ratio, h);
    const Scalar inv_h = one / dt;
    const Scalar tiny = c(1e-30);
    set_state(state);
    set_inertias(params);
    const int nb = static_cast<int>(bodies.size());
    std::vector<Row> qd(nb);
    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      MultiBody& mb = *b.mb;
      apply_control(b, control);
      if (b.has_stops) apply_stops(b, nullptr, rows + b.stop_offset);
      tds::forward_dynamics(mb, gravity_of(b));
      mb.clear_forces();
      integrate_euler_qdd(mb, dt);
      qd[i].resize(mb.dof_qd());
      for (int k = 0; k < mb.dof_qd(); ++k) qd[i][k] = mb.qd(k);
    }
    // a row of the slots' rows: J over the links' chains, W over the bodies
    struct TwoRow {
      int a{-1}, b{-1};
      const std::vector<int>* ca{nullptr};
      const std::vector<int>* cb{nullptr};
      Row Ja, Wa, Jb, Wb;  // (W empty for a free body: from its inertia)
    };
    // the free bodies' inverse inertias and masses of the world step's start
    std::vector<Row> rigid(nb);
    for (int i = 0; i < nb; ++i) {
      const Body& b = bodies[i];
      if (b.inertia_input && b.in_contact) {
        rigid[i].assign(rows + b.rigid_offset, rows + b.rigid_offset + 7);
      }
    }
    // qd += M^-1 J^T impulse of a free body: I^-1 (J_ang impulse), J_lin impulse / m
    auto apply_rigid = [&](int body, const Row& J, const Scalar& impulse,
                           const Scalar& sign) {
      const Row& I = rigid[body];
      const Scalar x = J[0] * impulse * sign, y = J[1] * impulse * sign,
                   z = J[2] * impulse * sign;
      Row& v = qd[body];
      v[0] += I[0] * x + I[1] * y + I[2] * z;
      v[1] += I[1] * x + I[3] * y + I[4] * z;
      v[2] += I[2] * x + I[4] * y + I[5] * z;
      const Scalar m = I[6] * impulse * sign;
      for (int k = 0; k < 3; ++k) v[3 + k] += J[3 + k] * m;
    };
    auto velocity = [&](const TwoRow& r) {
      Scalar v = zero;
      for (size_t k = 0; k < r.Ja.size(); ++k) v += r.Ja[k] * qd[r.a][(*r.ca)[k]];
      if (r.b >= 0) {
        for (size_t k = 0; k < r.Jb.size(); ++k) {
          v -= r.Jb[k] * qd[r.b][(*r.cb)[k]];
        }
      }
      return v;
    };
    auto apply = [&](const TwoRow& r, const Scalar& impulse) {
      if (r.Wa.empty()) {
        apply_rigid(r.a, r.Ja, impulse, one);
      } else {
        Row& x = qd[r.a];
        for (size_t k = 0; k < x.size(); ++k) x[k] += r.Wa[k] * impulse;
      }
      if (r.b >= 0) {
        if (r.Wb.empty()) {
          apply_rigid(r.b, r.Jb, impulse, -one);
        } else {
          Row& y = qd[r.b];
          for (size_t k = 0; k < y.size(); ++k) y[k] -= r.Wb[k] * impulse;
        }
      }
    };
    struct Manifold {
      int a{0}, la{0}, b{-1}, lb{-1}, points{0}, impulse_offset{0};
      const Softness* softness{nullptr};
      Vector3 normal;
      Scalar mu;
      std::vector<Vector3> anchor_a, anchor_b;
      Row s0, s, lever, mass_n, lambda;
      std::vector<TwoRow> rn;
      TwoRow rt1, rt2, rtw;
      Scalar K11, K12, K22, mass_tw, t1, t2, tw;
    };
    std::vector<Manifold> manifolds;
    for (int i = 0; i < nb; ++i) {
      const Body& body = bodies[i];
      for (const auto& slot : body.slots) {
        manifolds.emplace_back();
        Manifold& f = manifolds.back();
        const Scalar* x = contacts + slot.contact_offset;
        const Scalar* acc = impulses + slot.impulse_offset;
        const Scalar* in = rows + slot.rows_offset;
        f.a = i;
        f.la = slot.link;
        f.b = slot.other;
        f.lb = slot.other_link;
        f.points = slot.points;
        f.impulse_offset = slot.impulse_offset;
        f.softness = f.b >= 0 ? &soft_dynamic : &soft_static;
        f.normal = Vector3(x[0], x[1], x[2]);
        f.mu = x[3];
        const std::vector<int>* ca = &link_dofs(body, f.la);
        const std::vector<int>* cb =
            f.b >= 0 ? &link_dofs(bodies[f.b], f.lb) : nullptr;
        const int na = body.inertia_input ? 0 : body.mb->dof_qd();
        const int nbo =
            f.b >= 0 && !bodies[f.b].inertia_input ? bodies[f.b].mb->dof_qd()
                                                    : 0;
        auto read = [&]() {
          TwoRow r;
          r.a = f.a;
          r.b = f.b;
          r.ca = ca;
          r.cb = cb;
          r.Ja.assign(in, in + ca->size());
          in += ca->size();
          if (na > 0) r.Wa.assign(in, in + na);
          in += na;
          if (f.b >= 0) {
            r.Jb.assign(in, in + cb->size());
            in += cb->size();
            if (nbo > 0) r.Wb.assign(in, in + nbo);
            in += nbo;
          }
          return r;
        };
        const Transform& Xa = link_transform(body, f.la);
        for (int k = 0; k < f.points; ++k) {
          const Scalar* p = x + 4 + 8 * k;
          f.anchor_a.push_back(Vector3(p[0], p[1], p[2]));
          f.anchor_b.push_back(Vector3(p[3], p[4], p[5]));
          const Vector3 pb =
              f.b >= 0 ? link_transform(bodies[f.b], f.lb).apply(f.anchor_b[k])
                       : f.anchor_b[k];
          f.s0.push_back(p[6]);
          f.s.push_back(p[6] +
                        Algebra::dot(f.normal, Xa.apply(f.anchor_a[k]) - pb));
          f.lambda.push_back(p[7] * acc[k]);
          f.rn.push_back(read());
          f.mass_n.push_back(*in++);
        }
        f.rt1 = read();
        f.rt2 = read();
        f.K11 = *in++;
        f.K12 = *in++;
        f.K22 = *in++;
        f.t1 = acc[f.points];
        f.t2 = acc[f.points + 1];
        f.tw = zero;
        if (f.points > 1) {
          f.rtw = read();
          f.mass_tw = *in++;
          for (int k = 0; k < f.points; ++k) f.lever.push_back(*in++);
          f.tw = acc[f.points + 2];
        }
      }
    }
    // warm start
    for (auto& f : manifolds) {
      for (int k = 0; k < f.points; ++k) apply(f.rn[k], f.lambda[k]);
      apply(f.rt1, f.t1);
      apply(f.rt2, f.t2);
      if (f.points > 1) apply(f.rtw, f.tw);
    }
    // push
    for (auto& f : manifolds) {
      const Softness& st = *f.softness;
      for (int k = 0; k < f.points; ++k) {
        const Scalar s = f.s[k];
        const Scalar vn = velocity(f.rn[k]);
        const Scalar spec_point = where_gt(s, zero, one, zero);
        const Scalar soft_bias =
            Algebra::max(c(st.mass_scale * st.bias_rate) * s,
                         c(-soft.contact_speed));
        const Scalar bias =
            spec_point * s * inv_h + (one - spec_point) * soft_bias;
        const Scalar mass_scale =
            spec_point + (one - spec_point) * c(st.mass_scale);
        const Scalar impulse_scale = (one - spec_point) * c(st.impulse_scale);
        const Scalar old = f.lambda[k];
        const Scalar delta =
            -f.mass_n[k] * (mass_scale * vn + bias) - impulse_scale * old;
        const Scalar impulse = Algebra::max(old + delta, zero);
        f.lambda[k] = impulse;
        apply(f.rn[k], impulse - old);
      }
    }
    // the positions
    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      MultiBody& mb = *b.mb;
      for (int k = 0; k < mb.dof_qd(); ++k) mb.qd(k) = qd[i][k];
      tds::integrate_euler(mb, dt);
      tds::forward_kinematics(mb, mb.q(), mb.qd());
    }
    // relax
    for (auto& f : manifolds) {
      const Transform& Xa = link_transform(bodies[f.a], f.la);
      Scalar total = zero, twist_limit = zero;
      for (int k = 0; k < f.points; ++k) {
        const Vector3 pb = f.b >= 0
            ? link_transform(bodies[f.b], f.lb).apply(f.anchor_b[k])
            : f.anchor_b[k];
        const Scalar s =
            f.s0[k] + Algebra::dot(f.normal, Xa.apply(f.anchor_a[k]) - pb);
        const Scalar vn = velocity(f.rn[k]);
        const Scalar bias = where_gt(s, zero, one, zero) * s * inv_h;
        const Scalar old = f.lambda[k];
        const Scalar impulse =
            Algebra::max(old - f.mass_n[k] * (vn + bias), zero);
        f.lambda[k] = impulse;
        apply(f.rn[k], impulse - old);
        total += impulse;
        if (f.points > 1) twist_limit += f.lever[k] * impulse;
      }
      if (f.points > 1) {
        const Scalar limit = f.mu * twist_limit;
        const Scalar old = f.tw;
        const Scalar impulse = Algebra::min(
            Algebra::max(old - f.mass_tw * velocity(f.rtw), -limit), limit);
        f.tw = impulse;
        apply(f.rtw, impulse - old);
      }
      {
        const Scalar v1 = velocity(f.rt1), v2 = velocity(f.rt2);
        Scalar n1 = f.t1 - (f.K11 * v1 + f.K12 * v2);
        Scalar n2 = f.t2 - (f.K12 * v1 + f.K22 * v2);
        const Scalar limit = f.mu * total;
        const Scalar length2 = n1 * n1 + n2 * n2;
        const Scalar scale = where_gt(
            length2, limit * limit, limit / Algebra::sqrt(length2 + tiny), one);
        n1 = n1 * scale;
        n2 = n2 * scale;
        apply(f.rt1, n1 - f.t1);
        apply(f.rt2, n2 - f.t2);
        f.t1 = n1;
        f.t2 = n2;
      }
    }
    for (int i = 0; i < nb; ++i) {
      Body& b = bodies[i];
      if (b.is_ground || b.mb->dof_qd() == 0) continue;
      for (int k = 0; k < b.mb->dof_qd(); ++k) b.mb->qd(k) = qd[i][k];
    }
    for (const auto& f : manifolds) {
      Scalar* out = impulses_next + f.impulse_offset;
      for (int k = 0; k < f.points; ++k) out[k] = f.lambda[k];
      out[f.points] = f.t1;
      out[f.points + 1] = f.t2;
      out[f.points + 2] = f.tw;
    }
    get_state(next_state);
  }

  // the mass properties of the bodies with inertia_input, from params
  void set_inertias(const Scalar* params) {
    for (auto& b : bodies) {
      if (!b.inertia_input) continue;
      const Scalar* p = params + b.param_offset;
      b.mb->base_rbi() = tds::RigidBodyInertia<Algebra>(
          p[0], Algebra::zero3(),
          Algebra::diagonal3(Vector3(p[1], p[2], p[3])));
    }
  }

 private:
  // The stops of a body's joints (WorldSpec::Control::stops), after its
  // control and mass matrix: as Metamorphysics' robots' joint ranges, an
  // implicit spring k and damper d toward the end (a joint that would pass it
  // in the step: k = 20 D / dt^2, d = 0; one past it: k = 5.25 D / dt^2,
  // d = 20 D / dt), added to the torque and (dt d + dt^2 k) to the joint's
  // inertia and the mass matrix's diagonal. D, the joint's articulated
  // inertia there, is the mass matrix's diagonal here (exact for a leaf joint
  // such as a finger's, larger for a joint with children).
  void apply_stops(Body& b, MatrixX& mass) { apply_stops(b, &mass, nullptr); }
  // (D: the joints' inertias of the world step's start, Soft::step_rows)
  void apply_stops(Body& b, MatrixX* mass_ptr, const Scalar* inertias) {
    MultiBody& mb = *b.mb;
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    auto c = [](double x) { return Algebra::from_double(x); };
    const double h = spec.dt;
    const int tau_offset = mb.is_floating() ? 6 : 0;
    for (size_t i = 0; i < b.actuated_links.size(); ++i) {
      const auto& stop = b.stops[i];
      if (!(stop[0] <= stop[1])) continue;
      auto& link = mb[b.actuated_links[i]];
      const Scalar q = mb.q(link.q_index), qd = mb.qd(link.qd_index);
      const Scalar lo = c(stop[0]), hi = c(stop[1]);
      const Scalar next = q + dt * qd;
      const Scalar past_lo = where_lt(q, lo, one, zero);
      const Scalar past_hi = where_gt(q, hi, one, zero);
      const Scalar inside = (one - past_lo) * (one - past_hi);
      const Scalar lower = past_lo + inside * where_lt(next, lo, one, zero);
      const Scalar upper = past_hi + inside * where_gt(next, hi, one, zero);
      const Scalar past = past_lo + past_hi;
      const Scalar active = lower + upper;
      const Scalar D = inertias ? inertias[i]
                                : (*mass_ptr)(link.qd_index, link.qd_index);
      const Scalar k =
          active * (past * c(5.25) + (one - past) * c(20.)) * D / c(h * h);
      const Scalar d = active * past * c(20.) * D / c(h);
      const Scalar at = lower * lo + upper * hi;
      mb.tau_[link.qd_index - tau_offset] += k * (at - q - dt * qd) - d * qd;
      const Scalar extra = dt * d + dt * dt * k;
      link.armature += extra;
      if (mass_ptr) (*mass_ptr)(link.qd_index, link.qd_index) += extra;
    }
  }

  using Row = std::vector<Scalar>;

  void step_slots_body(Body& b, const Scalar* contacts, const Scalar* impulses,
                       Scalar* impulses_next) {
    MultiBody& mb = *b.mb;
    const int n = mb.dof_qd();
    const Scalar zero = Algebra::zero(), one = Algebra::one();
    auto c = [](double x) { return Algebra::from_double(x); };
    const auto& soft = spec.soft;
    const double h = spec.dt;
    const double hertz = std::min(soft.hertz, 0.125 / h);
    // the surface (the ground) is static: twice as stiff, half as damped
    const Softness st = make_soft(2 * hertz, 0.5 * soft.damping_ratio, h);
    const double speculative = 4 * soft.linear_slop;
    const Scalar inv_h = one / dt;
    const Scalar tiny = c(1e-30);

    // the mass matrix with the implicit PD's inertia, M = L^T D L
    MatrixX mass(n, n);
    mass_matrix(mb, &mass);
    Row factor(b.factor_size);
    factorize(b, mass, factor.data());
    auto response = [&](const Row& J) {
      Row w = J;
      solve(b, factor.data(), w.data());
      return w;
    };
    auto dotn = [&](const Row& a, const Row& x) {
      Scalar sum = zero;
      for (int k = 0; k < n; ++k) sum += a[k] * x[k];
      return sum;
    };
    Row qd(n);
    for (int k = 0; k < n; ++k) qd[k] = mb.qd(k);
    auto apply = [&](const Row& w, const Scalar& impulse) {
      for (int k = 0; k < n; ++k) qd[k] += w[k] * impulse;
    };
    auto inverse = [&](const Scalar& k) {
      return where_gt(k, c(1e-12), one / (k + tiny), zero);
    };
    std::vector<Vector3> aw, av;
    dof_axes(b, aw, av);  // at the step's start
    auto point_row = [&](int link, const Vector3& p, const Vector3& d) {
      Row J(n, zero);
      for (int k : link_dofs(b, link)) {
        J[k] = Algebra::dot(d, av[k] + Algebra::cross(aw[k], p));
      }
      return J;
    };
    auto angular_row = [&](int link, const Vector3& d) {
      Row J(n, zero);
      for (int k : link_dofs(b, link)) J[k] = Algebra::dot(d, aw[k]);
      return J;
    };

    // the contact manifolds' rows
    struct Manifold {
      int link{0}, points{0};
      Vector3 normal;
      Scalar mu, any;
      std::vector<Vector3> anchor, start;
      Row s0, active, lever, mass_n, lambda;
      std::vector<Row> Jn, Wn;
      Row Jt1, Jt2, Wt1, Wt2, Jtw, Wtw;
      Scalar K11, K12, K22, mass_tw, t1, t2, tw;
    };
    std::vector<Manifold> manifolds(b.slots.size());
    for (size_t m = 0; m < b.slots.size(); ++m) {
      const auto& slot = b.slots[m];
      Manifold& f = manifolds[m];
      const Scalar* x = contacts + slot.contact_offset;
      const Scalar* acc = impulses + slot.impulse_offset;
      f.link = slot.link;
      f.points = slot.points;
      f.normal = Vector3(x[0], x[1], x[2]);
      f.mu = x[3];
      const Transform& X = link_transform(b, slot.link);
      Vector3 center = Algebra::zero3();
      Scalar total_weight = zero, count = zero;
      for (int k = 0; k < slot.points; ++k) {
        const Scalar* p = x + 4 + 5 * k;
        const Vector3 point(p[0], p[1], p[2]);
        f.start.push_back(point);
        f.anchor.push_back(X.apply_inverse(point));
        f.s0.push_back(p[3]);
        f.active.push_back(p[4]);
        count += p[4];
        // friction weight (MMP): clamp(2 - s / (4 slop), 1e-10, 1)
        const Scalar weight =
            p[4] * Algebra::min(Algebra::max(c(2) - p[3] / c(speculative),
                                             c(1e-10)),
                                one);
        center += point * weight;
        total_weight += weight;
      }
      f.any = where_gt(count, c(0.5), one, zero);
      center = center * (one / (total_weight + tiny));
      const Vector3 t1 = perp(f.normal);
      const Vector3 t2 = Algebra::cross(t1, f.normal);
      for (int k = 0; k < slot.points; ++k) {
        // the lever arm of the twist friction, within the surface's plane
        Vector3 d = f.start[k] - center;
        d = d - f.normal * Algebra::dot(d, f.normal);
        f.lever.push_back(f.active[k] * c(soft.twist_friction) *
                          Algebra::sqrt(Algebra::dot(d, d) + tiny));
        Row J = point_row(slot.link, f.start[k], f.normal);
        for (auto& v : J) v = v * f.active[k];
        Row W = response(J);
        f.mass_n.push_back(inverse(dotn(J, W)));
        f.Jn.push_back(J);
        f.Wn.push_back(W);
        f.lambda.push_back(f.active[k] * acc[k]);
      }
      f.Jt1 = point_row(slot.link, center, t1);
      f.Jt2 = point_row(slot.link, center, t2);
      f.Wt1 = response(f.Jt1);
      f.Wt2 = response(f.Jt2);
      const Scalar k11 = dotn(f.Jt1, f.Wt1), k22 = dotn(f.Jt2, f.Wt2);
      const Scalar k12 = dotn(f.Jt1, f.Wt2);
      const Scalar det = k11 * k22 - k12 * k12;
      const Scalar inv_det = inverse(det);
      f.K11 = inv_det * k22;
      f.K12 = -inv_det * k12;
      f.K22 = inv_det * k11;
      f.Jtw = angular_row(slot.link, f.normal);
      f.Wtw = response(f.Jtw);
      f.mass_tw = inverse(dotn(f.Jtw, f.Wtw));
      f.t1 = f.any * acc[slot.points];
      f.t2 = f.any * acc[slot.points + 1];
      f.tw = f.any * acc[slot.points + 2];
    }

    // the loops' rows and their block A = J M^-1 J^T, factored A = L L^T
    // (Metamorphysics' loopRowsKernel: the diagonal scaled by 1 +
    // regularization, a row whose pivot falls below loop_pivot times its
    // diagonal, or whose Jacobian vanishes, left out)
    const int R = static_cast<int>(b.loop_rows.size());
    std::vector<Row> JL(R), WL(R);
    Row keep(R), loop_x(R);
    for (int i = 0; i < R; ++i) {
      const auto [l, k] = b.loop_rows[i];
      const auto& loop = b.loops[l];
      const LoopFrame f = loop_frame(b, loop);
      Vector3 d;
      bool twist;
      Scalar error;
      loop_row(f, k, d, twist, error);
      Row J = twist ? angular_row(loop.link_a, d)
                    : point_row(loop.link_a, f.pa, d);
      const Row Jb = twist ? angular_row(loop.link_b, d)
                           : point_row(loop.link_b, f.pb, d);
      for (int j = 0; j < n; ++j) J[j] -= Jb[j];
      JL[i] = J;
      WL[i] = response(J);
      keep[i] = where_gt(dotn(J, J), c(soft.loop_min_norm2), one, zero) *
                where_gt(dotn(J, WL[i]), zero, one, zero);
    }
    Row L(R * R, zero);
    for (int i = 0; i < R; ++i) {
      for (int j = 0; j <= i; ++j) {
        Scalar a = keep[i] * keep[j] * dotn(JL[i], WL[j]);
        if (i == j) a += one - keep[i];
        L[i * R + j] = a;
      }
    }
    for (int j = 0; j < R; ++j) {
      const Scalar diag = L[j * R + j];
      Scalar sum = diag * c(1 + soft.loop_regularization);
      for (int k = 0; k < j; ++k) sum -= L[j * R + k] * L[j * R + k];
      keep[j] = keep[j] * where_gt(sum, c(soft.loop_pivot) * diag, one, zero);
      const Scalar d = where_gt(keep[j], c(0.5),
                                Algebra::sqrt(Algebra::max(sum, tiny)), one);
      for (int i = j + 1; i < R; ++i) {
        Scalar v = L[i * R + j];
        for (int k = 0; k < j; ++k) v -= L[i * R + k] * L[j * R + k];
        L[i * R + j] = keep[j] * (v / d);
      }
      for (int k = 0; k < j; ++k) L[j * R + k] = keep[j] * L[j * R + k];
      L[j * R + j] = d;
    }
    // x = A^-1 rhs for the rows kept
    auto solve_block = [&](Row x) {
      for (int i = 0; i < R; ++i) {
        Scalar sum = x[i];
        for (int k = 0; k < i; ++k) sum -= L[i * R + k] * x[k];
        x[i] = sum / L[i * R + i];
      }
      for (int i = R - 1; i >= 0; --i) {
        Scalar sum = x[i];
        for (int k = i + 1; k < R; ++k) sum -= L[k * R + i] * x[k];
        x[i] = keep[i] * (sum / L[i * R + i]);
      }
      return x;
    };
    auto loop_errors = [&]() {
      Row C(R);
      for (int i = 0; i < R; ++i) {
        const auto [l, k] = b.loop_rows[i];
        const LoopFrame f = loop_frame(b, b.loops[l]);
        Vector3 d;
        bool twist;
        loop_row(f, k, d, twist, C[i]);
      }
      return C;
    };
    const Row C0 = loop_errors();
    for (int i = 0; i < R; ++i) {
      loop_x[i] = keep[i] * impulses[b.loop_impulse_offset + i];
    }
    auto solve_loops = [&](bool push) {
      if (R == 0) return;
      Row rhs(R);
      for (int i = 0; i < R; ++i) {
        Scalar v = dotn(JL[i], qd);
        if (push) v += c(soft.loop_erp) * inv_h * C0[i];
        rhs[i] = -keep[i] * v;
      }
      const Row x = solve_block(rhs);
      for (int i = 0; i < R; ++i) {
        apply(WL[i], x[i]);
        loop_x[i] += x[i];
      }
    };

    // warm start
    for (auto& f : manifolds) {
      for (int k = 0; k < f.points; ++k) apply(f.Wn[k], f.lambda[k]);
      apply(f.Wt1, f.t1);
      apply(f.Wt2, f.t2);
      apply(f.Wtw, f.tw);
    }
    for (int i = 0; i < R; ++i) apply(WL[i], loop_x[i]);

    // push: soft normals (speculative points rigid), the loops
    for (auto& f : manifolds) {
      for (int k = 0; k < f.points; ++k) {
        const Scalar s = f.s0[k];
        const Scalar vn = dotn(f.Jn[k], qd);
        const Scalar spec_point = where_gt(s, zero, one, zero);
        const Scalar soft_bias =
            Algebra::max(c(st.mass_scale * st.bias_rate) * s,
                         c(-soft.contact_speed));
        const Scalar bias = spec_point * s * inv_h + (one - spec_point) *
                            soft_bias;
        const Scalar mass_scale = spec_point + (one - spec_point) *
                                  c(st.mass_scale);
        const Scalar impulse_scale = (one - spec_point) * c(st.impulse_scale);
        const Scalar old = f.lambda[k];
        const Scalar delta = -f.mass_n[k] * (mass_scale * vn + bias) -
                             impulse_scale * old;
        const Scalar impulse = Algebra::max(old + delta, zero);
        f.lambda[k] = impulse;
        apply(f.Wn[k], impulse - old);
      }
    }
    solve_loops(true);

    // the positions, then the loops' position step (the velocities stay)
    for (int k = 0; k < n; ++k) mb.qd(k) = qd[k];
    tds::integrate_euler(mb, dt);
    tds::forward_kinematics(mb, mb.q(), mb.qd());
    if (soft.post_stabilization && R > 0) {
      const Row C = loop_errors();
      Row rhs(R);
      for (int i = 0; i < R; ++i) rhs[i] = -keep[i] * C[i];
      const Row y = solve_block(rhs);
      Row dq(n, zero);
      for (int i = 0; i < R; ++i) {
        for (int k = 0; k < n; ++k) dq[k] += WL[i][k] * y[i];
      }
      for (int k = 0; k < n; ++k) mb.qd(k) = dq[k];
      tds::integrate_euler(mb, one);
      for (int k = 0; k < n; ++k) mb.qd(k) = qd[k];
      tds::forward_kinematics(mb, mb.q(), mb.qd());
    }

    // relax: rigid normals at the separation now, twist and friction, loops
    for (auto& f : manifolds) {
      const Transform& X = link_transform(b, f.link);
      Scalar total = zero, twist_limit = zero;
      for (int k = 0; k < f.points; ++k) {
        const Scalar s = f.s0[k] + Algebra::dot(
            f.normal, X.apply(f.anchor[k]) - f.start[k]);
        const Scalar vn = dotn(f.Jn[k], qd);
        const Scalar bias = where_gt(s, zero, one, zero) * s * inv_h;
        const Scalar old = f.lambda[k];
        const Scalar impulse =
            Algebra::max(old - f.mass_n[k] * (vn + bias), zero);
        f.lambda[k] = impulse;
        apply(f.Wn[k], impulse - old);
        total += impulse;
        twist_limit += f.lever[k] * impulse;
      }
      {
        const Scalar limit = f.mu * twist_limit;
        const Scalar old = f.tw;
        const Scalar impulse = Algebra::min(
            Algebra::max(old - f.mass_tw * dotn(f.Jtw, qd), -limit), limit);
        f.tw = impulse;
        apply(f.Wtw, impulse - old);
      }
      {
        const Scalar v1 = dotn(f.Jt1, qd), v2 = dotn(f.Jt2, qd);
        Scalar n1 = f.t1 - (f.K11 * v1 + f.K12 * v2);
        Scalar n2 = f.t2 - (f.K12 * v1 + f.K22 * v2);
        const Scalar limit = f.mu * total;
        const Scalar length2 = n1 * n1 + n2 * n2;
        const Scalar scale = where_gt(length2, limit * limit,
                                      limit / Algebra::sqrt(length2 + tiny),
                                      one);
        n1 = n1 * scale;
        n2 = n2 * scale;
        apply(f.Wt1, n1 - f.t1);
        apply(f.Wt2, n2 - f.t2);
        f.t1 = n1;
        f.t2 = n2;
      }
    }
    solve_loops(false);

    for (int k = 0; k < n; ++k) mb.qd(k) = qd[k];
    for (size_t m = 0; m < b.slots.size(); ++m) {
      const auto& f = manifolds[m];
      Scalar* out = impulses_next + b.slots[m].impulse_offset;
      for (int k = 0; k < f.points; ++k) out[k] = f.lambda[k];
      out[f.points] = f.t1;
      out[f.points + 1] = f.t2;
      out[f.points + 2] = f.tw;
    }
    for (int i = 0; i < R; ++i) {
      impulses_next[b.loop_impulse_offset + i] = loop_x[i];
    }
  }

 public:
  // friction coefficient of each contact
  const std::vector<double>& contact_friction() const {
    return contact_friction_;
  }

 private:
  int state_dim_{0};
  int control_dim_{0};
  int velocity_dim_{0};
  int factor_dim_{0};
  // A(r, s) of the contact problem is mlcp[a_index_[r * m + s]] if it is
  // not -1: the rows of two contacts are coupled if the contacts share a
  // moving body
  std::vector<int> a_index_;
  int a_nnz_{0};
  int num_visuals_{0};
  int num_links_{0};
  std::vector<double> contact_friction_;
  int contacts_dim_{0};
  int impulses_dim_{0};
  int params_dim_{0};
  int rows_dim_{0};

  const std::vector<int>& link_dofs(const Body& b, int link) const {
    return b.link_dofs[link + 1];
  }

  // the kinematic tree of the degrees of freedom of each body, and the
  // layout of the factorizations of the mass matrices
  void setup_factorization() {
    for (const auto& pair : pairs) {
      bodies[pair.body_a].in_contact = true;
      bodies[pair.body_b].in_contact = true;
    }
    if (external_contacts()) {
      // any link can touch anything in the other engine
      for (auto& b : bodies) b.in_contact = !b.is_ground;
    }
    if (slots_mode()) {
      for (auto& b : bodies) {
        b.in_contact = !b.is_ground && (!b.slots.empty() || !b.loops.empty());
      }
      for (const auto& b : bodies) {
        for (const auto& slot : b.slots) {
          if (slot.other >= 0) bodies[slot.other].in_contact = true;
        }
      }
    }
    factor_dim_ = 0;
    for (auto& b : bodies) {
      const int n = b.mb->dof_qd();
      const int num_links = static_cast<int>(b.mb->num_links());
      const int base = b.mb->is_floating() ? 6 : 0;
      b.parent.assign(n, -1);
      for (int i = 1; i < base; ++i) b.parent[i] = i - 1;
      // the last degree of freedom that moves each link
      std::vector<int> last_dof(num_links, -1);
      for (const auto& link : *b.mb) {
        int dof = link.parent_index >= 0 ? last_dof[link.parent_index]
                                         : base - 1;
        if (link.joint_type != JOINT_FIXED) {
          const int count = link.joint_type == JOINT_SPHERICAL ? 3 : 1;
          for (int d = 0; d < count; ++d) {
            if (link.qd_index + d <= dof) {
              throw std::runtime_error(
                  "WorldModel: the links are not in topological order.");
            }
            b.parent[link.qd_index + d] = dof;
            dof = link.qd_index + d;
          }
        }
        last_dof[link.index] = dof;
      }
      auto chain = [&](int dof) {
        std::vector<int> dofs;
        for (int d = dof; d >= 0; d = b.parent[d]) dofs.push_back(d);
        std::reverse(dofs.begin(), dofs.end());
        return dofs;
      };
      b.link_dofs.assign(num_links + 1, {});
      b.link_dofs[0] = chain(base - 1);
      for (int l = 0; l < num_links; ++l) b.link_dofs[l + 1] = chain(last_dof[l]);
      b.factor_index.assign(n, 0);
      b.factor_size = 0;
      for (int i = 0; i < n; ++i) {
        b.factor_index[i] = b.factor_size;
        b.factor_size += static_cast<int>(chain(i).size());
      }
      b.factor_offset = factor_dim_;
      if (b.in_contact) factor_dim_ += b.factor_size;
    }
    // the sparsity of the matrix A
    std::vector<std::pair<int, int>> contact_bodies;
    for (const auto& pair : pairs) {
      for (int p = 0; p < pair.num_points; ++p) {
        contact_bodies.push_back({pair.body_a, pair.body_b});
      }
    }
    const int n_c = num_contacts;
    const int m = 3 * n_c;
    auto moves = [&](int body) { return bodies[body].mb->dof_qd() > 0; };
    auto coupled = [&](int c, int d) {
      for (int x : {contact_bodies[c].first, contact_bodies[c].second}) {
        if (!moves(x)) continue;
        if (x == contact_bodies[d].first || x == contact_bodies[d].second) {
          return true;
        }
      }
      return false;
    };
    a_index_.assign(m * m, -1);
    a_nnz_ = 0;
    for (int r = 0; r < m; ++r) {
      for (int s = 0; s < m; ++s) {
        if (r == s || coupled(r % n_c, s % n_c)) a_index_[r * m + s] = a_nnz_++;
      }
    }
  }

  // Factorizes the mass matrix H of the body as H = L^T D L, where L is
  // lower triangular with ones on the diagonal and has the sparsity of the
  // kinematic tree (Featherstone, Rigid Body Dynamics Algorithms, table 6.3),
  // and writes D and L to factor, see Body::factor_index.
  static void factorize(const Body& b, MatrixX H, Scalar* factor) {
    const int n = b.mb->dof_qd();
    for (int k = n - 1; k >= 0; --k) {
      for (int i = b.parent[k]; i >= 0; i = b.parent[i]) {
        const Scalar a = H(k, i) / H(k, k);
        for (int j = i; j >= 0; j = b.parent[j]) H(i, j) -= a * H(k, j);
        H(k, i) = a;
      }
    }
    for (int i = 0; i < n; ++i) {
      int o = b.factor_index[i];
      factor[o++] = H(i, i);
      for (int j = b.parent[i]; j >= 0; j = b.parent[j]) factor[o++] = H(i, j);
    }
  }

  // solves L^T x = y in place
  static void solve_lt(const Body& b, const Scalar* factor, Scalar* x) {
    const int n = b.mb->dof_qd();
    for (int i = n - 1; i >= 0; --i) {
      int o = b.factor_index[i] + 1;
      for (int j = b.parent[i]; j >= 0; j = b.parent[j]) {
        x[j] -= factor[o++] * x[i];
      }
    }
  }

  // solves H x = y in place, with H = L^T D L
  static void solve(const Body& b, const Scalar* factor, Scalar* x) {
    const int n = b.mb->dof_qd();
    solve_lt(b, factor, x);
    for (int i = 0; i < n; ++i) x[i] = x[i] / factor[b.factor_index[i]];
    for (int i = 0; i < n; ++i) {
      int o = b.factor_index[i] + 1;
      for (int j = b.parent[i]; j >= 0; j = b.parent[j]) {
        x[i] -= factor[o++] * x[j];
      }
    }
  }

  // the world poses of the bases and links at the positions of the bodies
  void write_links(Scalar* links) {
    int j = 0;
    for (auto& b : bodies) {
      if (b.is_ground) continue;
      tds::forward_kinematics(*b.mb, b.mb->q(), b.mb->qd());
      write_pose(b.mb->base_X_world(), links, j);
      for (const auto& link : *b.mb) write_pose(link.X_world, links, j);
    }
  }

  // Writes the world motion vector of each degree of freedom of the body,
  // after forward kinematics: 6 numbers at dof_axis[6 * (velocity_offset +
  // i)], the angular velocity w and the linear velocity v of the point at the
  // world origin for qd(i) = 1, so that a point p of a link moves with the
  // sum of (v + w x p) qd(i) over the degrees of freedom of the link
  // (link_dofs). The floating base velocity is the angular velocity and the
  // velocity of the base origin x, in world coordinates: (e_k, x x e_k) and
  // (0, e_k).
  void write_dof_axes(const Body& b, Scalar* dof_axis) const {
    MultiBody& mb = *b.mb;
    Scalar* out = dof_axis + 6 * b.velocity_offset;
    auto write = [&](int dof, const Vector3& w, const Vector3& v) {
      for (int k = 0; k < 3; ++k) {
        out[6 * dof + k] = w[k];
        out[6 * dof + 3 + k] = v[k];
      }
    };
    if (mb.is_floating()) {
      const Vector3 x = mb.base_X_world().translation;
      for (int k = 0; k < 3; ++k) {
        Vector3 e = Algebra::zero3();
        e[k] = Algebra::one();
        write(k, e, Algebra::cross(x, e));
        write(3 + k, Algebra::zero3(), e);
      }
    }
    for (const auto& link : mb) {
      if (link.joint_type == JOINT_FIXED) continue;
      if (link.joint_type == JOINT_SPHERICAL) {
        throw std::runtime_error(
            "WorldModel: spherical joints are not supported with the solver "
            "\"external\".");
      }
      // the motion subspace in world coordinates at the world origin
      const tds::MotionVector<Algebra> s = link.X_world.apply_inverse(link.S);
      write(link.qd_index, s.top, s.bottom);
    }
  }

  static void write_pose(const Transform& tr, Scalar* out, int& j) {
    const auto orn = Algebra::matrix_to_quat(tr.rotation);
    out[j++] = tr.translation[0];
    out[j++] = tr.translation[1];
    out[j++] = tr.translation[2];
    out[j++] = Algebra::quat_x(orn);
    out[j++] = Algebra::quat_y(orn);
    out[j++] = Algebra::quat_z(orn);
    out[j++] = Algebra::quat_w(orn);
  }

  static Pose geometry_pose(const MultiBody& mb, int link, int geom) {
    const Transform tr =
        mb.get_world_transform(link) * mb.collision_transforms(link)[geom];
    Pose pose;
    pose.position_ = tr.translation;
    pose.orientation_ = Algebra::normalize(Algebra::matrix_to_quat(tr.rotation));
    return pose;
  }

  void add_ground() {
    Body ground;
    ground.name = "ground";
    ground.is_ground = true;
    ground.mb = world.create_multi_body("ground");
    ground.mb->set_floating_base(false);
    ground.mb->initialize();
    auto* plane = new Plane<Algebra>(
        spec.up_axis == 1 ? Algebra::unit3_y() : Algebra::unit3_z(),
        Algebra::from_double(spec.ground_height));
    owned_geometries_.emplace_back(plane);
    ground.mb->collision_geometries(-1).push_back(plane);
    Transform identity;
    identity.set_identity();
    ground.mb->collision_transforms(-1).push_back(identity);
    ground.friction = spec.ground_friction;
    ground.index = static_cast<int>(bodies.size());
    ground.link_dofs.resize(1);
    bodies.push_back(ground);
  }

  static bool name_matches(const std::string& pattern,
                           const std::string& name) {
    if (pattern == name) return true;
    try {
      return std::regex_match(name, std::regex(pattern));
    } catch (const std::regex_error&) {
      return false;
    }
  }

  void add_body(const WorldSpec::Body& s) {
    for (const auto& b : bodies) {
      if (b.name == s.name) {
        throw std::runtime_error("Two bodies are named \"" + s.name + "\".");
      }
    }
    Body body;
    body.name = s.name;
    body.mb = cache.construct(s.urdf, world, false, s.floating, s.name);
    const auto& urdf = cache.retrieve(s.urdf);
    if (!urdf.base_links.empty()) body.base_link = urdf.base_links[0].link_name;
    MultiBody& mb = *body.mb;

    // initial state
    body.default_q.assign(mb.dof(), 0.);
    if (s.floating) {
      for (int i = 0; i < 4; ++i) body.default_q[i] = s.orientation[i];
      for (int i = 0; i < 3; ++i) body.default_q[4 + i] = s.position[i];
    } else {
      mb.base_X_world().translation =
          Vector3(Algebra::from_double(s.position[0]),
                  Algebra::from_double(s.position[1]),
                  Algebra::from_double(s.position[2]));
      mb.base_X_world().rotation = Algebra::quat_to_matrix(
          Algebra::from_double(s.orientation[0]),
          Algebra::from_double(s.orientation[1]),
          Algebra::from_double(s.orientation[2]),
          Algebra::from_double(s.orientation[3]));
    }
    std::set<std::string> joint_names;
    for (const auto& link : mb) {
      if (link.joint_type == JOINT_FIXED) continue;
      joint_names.insert(link.joint_name);
      auto it = s.joint_positions.find(link.joint_name);
      if (it != s.joint_positions.end()) {
        if (link.joint_type == JOINT_SPHERICAL) {
          throw std::runtime_error("Body \"" + s.name +
                                   "\": cannot set the position of the "
                                   "spherical joint " + link.joint_name);
        }
        body.default_q[link.q_index] = it->second;
      } else if (link.joint_type == JOINT_SPHERICAL) {
        body.default_q[link.q_index + 3] = 1.;
      }
    }
    for (const auto& [name, value] : s.joint_positions) {
      if (!joint_names.count(name)) {
        throw std::runtime_error("Body \"" + s.name + "\" has no joint \"" +
                                 name + "\".");
      }
    }

    // control
    const auto& c = s.control;
    body.control_mode = c.mode;
    body.armature = c.armature;
    body.implicit_pd = c.implicit;
    body.feedforward = c.mode == "pd" && c.feedforward;
    std::set<std::string> limited;
    if (c.mode != "none") {
      for (const auto& link : mb) {
        if (link.joint_type == JOINT_FIXED) continue;
        if (link.joint_type == JOINT_SPHERICAL) {
          throw std::runtime_error("Body \"" + s.name +
                                   "\": spherical joints cannot be actuated.");
        }
        body.actuated_links.push_back(link.index);
        double kp = c.kp, kd = c.kd;
        for (const auto& [pattern, gains] : c.gains) {
          if (name_matches(pattern, link.joint_name)) {
            kp = gains.first;
            kd = gains.second;
            break;
          }
        }
        body.default_kp.push_back(kp);
        body.default_kd.push_back(kd);
        auto it = c.effort_limits.find(link.joint_name);
        body.effort_limits.push_back(it != c.effort_limits.end() ? it->second
                                                                 : -1.);
        auto limit = c.limits.find(link.joint_name);
        if (limit != c.limits.end()) {
          if (!(limit->second[0] <= limit->second[1]) ||
              limit->second[2] < 0 || limit->second[3] < 0) {
            throw std::runtime_error(
                "Body \"" + s.name + "\": joint \"" + link.joint_name +
                "\" needs lower <= upper and no negative limit gains.");
          }
          body.limits.push_back(limit->second);
          limited.insert(link.joint_name);
        } else {
          body.limits.push_back({0., 0., 0., 0.});
        }
      }
    }
    for (const auto& [name, limit] : c.limits) {
      if (!limited.count(name)) {
        throw std::runtime_error("Body \"" + s.name +
                                 "\" has no actuated joint \"" + name +
                                 "\" for its limits.");
      }
    }
    // per-joint armature, damping, couplings and stops of the actuated joints
    {
      const int n = static_cast<int>(body.actuated_links.size());
      std::map<std::string, int> actuator;
      for (int i = 0; i < n; ++i) {
        actuator[mb.links()[body.actuated_links[i]].joint_name] = i;
      }
      auto per_joint = [&](const std::vector<std::pair<std::string, double>>&
                               patterns,
                           double fallback, std::vector<double>& out) {
        if (patterns.empty()) return;
        out.assign(n, fallback);
        for (int i = 0; i < n; ++i) {
          const std::string& joint =
              mb.links()[body.actuated_links[i]].joint_name;
          for (const auto& [pattern, value] : patterns) {
            if (name_matches(pattern, joint)) {
              out[i] = value;
              break;
            }
          }
        }
      };
      per_joint(c.armatures, c.armature, body.armatures);
      per_joint(c.damping, 0., body.joint_damping);
      auto find = [&](const std::string& joint, const char* what) {
        auto it = actuator.find(joint);
        if (it == actuator.end()) {
          throw std::runtime_error("Body \"" + s.name +
                                   "\" has no actuated joint \"" + joint +
                                   "\" for " + what + ".");
        }
        return it->second;
      };
      for (const auto& cp : c.couplings) {
        if (body.couplings.empty()) body.couplings.assign(n, {});
        auto& out = body.couplings[find(cp.joint, "a coupling")];
        out.partner = find(cp.partner, "a coupling");
        out.stiffness = cp.stiffness;
        out.damping = cp.damping;
        out.multiplier = cp.multiplier;
        out.offset = cp.offset;
      }
      if (!c.stops.empty()) {
        if (!slots_mode()) {
          throw std::runtime_error("Body \"" + s.name +
                                   "\": stops need the solver \"slots\".");
        }
        body.stops.assign(n, {1., 0.});
        for (const auto& [joint, range] : c.stops) {
          body.stops[find(joint, "its stops")] = range;
        }
        body.has_stops = true;
      }
    }
    body.gravity_scale = s.gravity_scale;
    for (const auto& [name, field] : s.inertia_inputs) {
      if (slots_mode())
        throw std::runtime_error("inertia_inputs requires tds or external");
      if (field != "mass_scale" && field != "inertia_scale" &&
          field != "com_offset")
        throw std::runtime_error(s.name + ": unknown inertia field " + field);
      int index = name == body.base_link ? -1 : -2;
      for (const auto& l : mb)
        if (l.link_name == name) index = l.index;
      if (name.empty() || index == -2)
        throw std::runtime_error(s.name + ": unknown inertia link " + name);
      for (const auto& input : body.inertia_inputs)
        if (input.link == index && input.field == field)
          throw std::runtime_error(s.name + ": duplicate inertia input " +
                                   name + "." + field);
      body.inertia_inputs.push_back({index, field, body.inertia(index)});
    }
    body.inertia_input = s.inertia_input;
    if (s.inertia_input && (!slots_mode() || !s.floating ||
                            mb.num_links() != 0)) {
      throw std::runtime_error("Body \"" + s.name +
                               "\": inertia_input needs the solver \"slots\" "
                               "and a floating body of one link.");
    }

    // collision geometry
    const auto& col = s.collision;
    auto keep_link = [&](const std::string& link_name) {
      if (col.mode == "all") return true;
      if (col.mode == "none") return false;
      for (const auto& pattern : col.links) {
        if (name_matches(pattern, link_name)) return true;
      }
      return false;
    };
    if (!keep_link(body.base_link)) {
      mb.collision_geometries(-1).clear();
      mb.collision_transforms(-1).clear();
    }
    for (auto& link : mb) {
      if (!keep_link(link.link_name)) {
        link.collision_geometries.clear();
        link.X_collisions.clear();
      }
    }
    for (const auto& sphere : col.spheres) {
      int link_index = -2;
      if (sphere.link.empty() || sphere.link == body.base_link) {
        link_index = -1;
      }
      for (const auto& link : mb) {
        if (link.link_name == sphere.link) link_index = link.index;
      }
      if (link_index == -2) {
        throw std::runtime_error("Body \"" + s.name + "\" has no link \"" +
                                 sphere.link + "\" for a collision sphere.");
      }
      auto* geom = world.create_sphere(Algebra::from_double(sphere.radius));
      Transform tr;
      tr.set_identity();
      tr.translation = Vector3(Algebra::from_double(sphere.position[0]),
                               Algebra::from_double(sphere.position[1]),
                               Algebra::from_double(sphere.position[2]));
      mb.collision_geometries(link_index).push_back(geom);
      mb.collision_transforms(link_index).push_back(tr);
      if (sphere.has_with) {
        body.geometry_collides_with[geom] = {
            sphere.with_all,
            std::set<std::string>(sphere.with.begin(), sphere.with.end())};
      }
    }
    body.collide_all = col.with_all;
    body.collide_with.insert(col.with.begin(), col.with.end());
    body.friction = s.friction;
    body.clamp_implicit = s.control.clamp_implicit;
    auto link_index = [&](const std::string& name, const char* what) {
      if (name == body.base_link) return -1;
      for (const auto& link : mb) {
        if (link.link_name == name) return link.index;
      }
      throw std::runtime_error("Body \"" + s.name + "\" has no link \"" +
                               name + "\" for " + what + ".");
    };
    for (const auto& l : s.loops) {
      typename Body::LoopClosure c;
      c.link_a = link_index(l.link_a, "a loop");
      c.link_b = link_index(l.link_b, "a loop");
      c.num_rows = l.kind == "hinge" ? 5 : l.kind == "ball" ? 3 : 2;
      for (int k = 0; k < 3; ++k) {
        c.anchor_a[k] = l.anchor_a[k];
        c.anchor_b[k] = l.anchor_b[k];
        c.axis_a[k] = l.axis_a[k];
        c.axis_b[k] = l.axis_b[k];
      }
      body.loops.push_back(c);
      for (int k = 0; k < c.num_rows; ++k) {
        body.loop_rows.push_back({static_cast<int>(body.loops.size()) - 1, k});
      }
    }
    if (!s.loops.empty() && !slots_mode()) {
      throw std::runtime_error("Body \"" + s.name +
                               "\": loop closures need the solver \"slots\".");
    }
    for (const auto& slot : s.contact_slots) {
      if (!slots_mode()) {
        throw std::runtime_error("Body \"" + s.name +
                                 "\": contact slots need the solver \"slots\".");
      }
      body.slots.push_back({link_index(slot.link, "a contact slot"),
                            slot.points, 0, 0});
      body.slot_others.push_back({slot.other, slot.other_link});
      if (!slot.other.empty() && !local_anchors()) {
        throw std::runtime_error("Body \"" + s.name +
                                 "\": a slot with another body needs "
                                 "soft.local_anchors.");
      }
    }
    body.index = static_cast<int>(bodies.size());
    bodies.push_back(body);
  }

  // the other bodies of the slots (by name, once all bodies are added)
  void resolve_slot_others() {
    for (auto& b : bodies) {
      for (size_t s = 0; s < b.slots.size(); ++s) {
        const auto& [name, link] = b.slot_others[s];
        if (name.empty()) continue;
        int other = -1;
        for (const auto& o : bodies) {
          if (o.name == name && !o.is_ground) other = o.index;
        }
        if (other < 0 || bodies[other].mb->dof_qd() == 0 ||
            other == b.index) {
          throw std::runtime_error("Body \"" + b.name + "\": a slot's other "
                                   "body \"" + name + "\" must be another "
                                   "body that moves.");
        }
        const Body& o = bodies[other];
        int index = -2;
        if (link.empty() || link == o.base_link) index = -1;
        for (const auto& l : *o.mb) {
          if (l.link_name == link) index = l.index;
        }
        if (index == -2) {
          throw std::runtime_error("Body \"" + name + "\" has no link \"" +
                                   link + "\" for a slot of \"" + b.name +
                                   "\".");
        }
        b.slots[s].other = other;
        b.slots[s].other_link = index;
      }
    }
  }

  // the offsets of the contact slots in contacts and of the slots' and
  // loops' impulses in impulses
  void assign_slot_offsets() {
    contacts_dim_ = 0;
    impulses_dim_ = 0;
    for (auto& b : bodies) {
      for (auto& slot : b.slots) {
        slot.contact_offset = contacts_dim_;
        contacts_dim_ += slot_floats(slot.points);
        slot.impulse_offset = impulses_dim_;
        impulses_dim_ += slot.points + 3;
      }
    }
    for (auto& b : bodies) {
      b.loop_impulse_offset = impulses_dim_;
      impulses_dim_ += static_cast<int>(b.loop_rows.size());
    }
    params_dim_ = 0;
    for (auto& b : bodies) {
      b.param_offset = params_dim_;
      if (b.inertia_input) params_dim_ += 4;
      for (const auto& input : b.inertia_inputs) params_dim_ += input.width();
    }
    // the rows of the slots (Soft::step_rows, see prepare_manifolds)
    rows_dim_ = 0;
    if (!local_anchors() || bodies.empty() || bodies.back().link_dofs.empty()) {
      return;
    }
    for (auto& b : bodies) {
      for (auto& slot : b.slots) {
        slot.rows_offset = rows_dim_;
        rows_dim_ += slot_row_floats(b, slot);
      }
    }
    for (auto& b : bodies) {
      b.stop_offset = rows_dim_;
      if (b.has_stops) rows_dim_ += static_cast<int>(b.actuated_links.size());
    }
    for (auto& b : bodies) {
      // a free body's world inverse inertia (xx, xy, xz, yy, yz, zz) and
      // inverse mass at the world step's start: its rows have no W
      b.rigid_offset = rows_dim_;
      if (b.inertia_input && b.in_contact) rows_dim_ += 7;
    }
  }

  // the floats of one row of a slot in rows: J over the chain of the slot's
  // link, the response W over its body's degrees of freedom, and the same of
  // the other body's link
  int slot_row_size(const Body& b, const typename Body::Slot& slot) const {
    // (a free body's response is computed from its inverse inertia)
    int n = static_cast<int>(link_dofs(b, slot.link).size()) +
            (b.inertia_input ? 0 : b.mb->dof_qd());
    if (slot.other >= 0) {
      const Body& o = bodies[slot.other];
      n += static_cast<int>(link_dofs(o, slot.other_link).size()) +
           (o.inertia_input ? 0 : o.mb->dof_qd());
    }
    return n;
  }
  // a slot's rows: per point its normal row and effective mass, the two
  // friction rows and their inverse 2x2 mass (K11, K12, K22), with more than
  // one point the twist row, its mass and the points' twist lever arms
  int slot_row_floats(const Body& b, const typename Body::Slot& slot) const {
    const int r = slot_row_size(b, slot);
    return slot.points * (r + 1) + 2 * r + 3 +
           (slot.points > 1 ? r + 1 + slot.points : 0);
  }

  void assign_offsets() {
    int q = 0;
    for (auto& b : bodies) {
      b.q_offset = q;
      q += b.mb->dof();
    }
    int qd = q;
    int velocity = 0;
    for (auto& b : bodies) {
      b.qd_offset = qd;
      b.velocity_offset = velocity;
      qd += b.mb->dof_qd();
      velocity += b.mb->dof_qd();
    }
    state_dim_ = qd;
    velocity_dim_ = velocity;
    int control = 0;
    int visuals = 0;
    int links = 0;
    for (auto& b : bodies) {
      b.control_offset = control;
      control += b.control_dim();
      if (b.is_ground) continue;
      b.visual_offset = visuals;
      b.num_visuals = static_cast<int>(b.mb->X_visuals().size());
      for (const auto& link : *b.mb) {
        b.num_visuals += static_cast<int>(link.X_visuals.size());
      }
      visuals += b.num_visuals;
      b.link_offset = links;
      b.num_links = 1 + static_cast<int>(b.mb->num_links());
      links += b.num_links;
    }
    control_dim_ = control;
    num_visuals_ = visuals;
    num_links_ = links;
  }

  static int num_contact_points(int type_a, int type_b) {
    auto is = [&](int a, int b) {
      return (type_a == a && type_b == b) || (type_a == b && type_b == a);
    };
    if (is(TINY_SPHERE_TYPE, TINY_SPHERE_TYPE)) return 1;
    if (is(TINY_PLANE_TYPE, TINY_SPHERE_TYPE)) return 1;
    if (is(TINY_PLANE_TYPE, TINY_CAPSULE_TYPE)) return 2;
    if (is(TINY_PLANE_TYPE, TINY_BOX_TYPE)) return 8;
    if (is(TINY_SPHERE_TYPE, TINY_BOX_TYPE)) return 1;
    if (is(TINY_CAPSULE_TYPE, TINY_SPHERE_TYPE)) return 2;
    if (is(TINY_CAPSULE_TYPE, TINY_CAPSULE_TYPE)) return 2;
    return 0;
  }

  static const char* geometry_name(int type) {
    switch (type) {
      case TINY_SPHERE_TYPE:
        return "sphere";
      case TINY_PLANE_TYPE:
        return "plane";
      case TINY_CAPSULE_TYPE:
        return "capsule";
      case TINY_MESH_TYPE:
        return "mesh";
      case TINY_BOX_TYPE:
        return "box";
      case TINY_CYLINDER_TYPE:
        return "cylinder";
    }
    return "unknown";
  }

  std::string link_name(const Body& b, int link) const {
    return link < 0 ? b.base_link : b.mb->links()[link].link_name;
  }

  // whether the geometry of body x collides with body y
  static bool allows(const Body& x, const Geometry* geometry, const Body& y) {
    auto it = x.geometry_collides_with.find(geometry);
    if (it != x.geometry_collides_with.end()) {
      return it->second.first || it->second.second.count(y.name) > 0;
    }
    return x.collide_all || x.collide_with.count(y.name) > 0;
  }

  void find_geometry_pairs() {
    std::map<std::string, int> unsupported;
    for (size_t i = 0; i < bodies.size(); ++i) {
      for (size_t j = i + 1; j < bodies.size(); ++j) {
        const Body& a = bodies[i];
        const Body& b = bodies[j];
        double friction = spec.contact.friction;
        if (a.friction >= 0 || b.friction >= 0) {
          const double fa = a.friction >= 0 ? a.friction : friction;
          const double fb = b.friction >= 0 ? b.friction : friction;
          friction = std::sqrt(fa * fb);
        }
        for (int la = -1; la < static_cast<int>(a.mb->num_links()); ++la) {
          const auto& geoms_a = a.mb->collision_geometries(la);
          for (int ga = 0; ga < static_cast<int>(geoms_a.size()); ++ga) {
            for (int lb = -1; lb < static_cast<int>(b.mb->num_links());
                 ++lb) {
              const auto& geoms_b = b.mb->collision_geometries(lb);
              for (int gb = 0; gb < static_cast<int>(geoms_b.size()); ++gb) {
                if (!allows(a, geoms_a[ga], b) || !allows(b, geoms_b[gb], a)) {
                  continue;
                }
                const int ta = geoms_a[ga]->get_type();
                const int tb = geoms_b[gb]->get_type();
                const int n = num_contact_points(ta, tb);
                if (n == 0) {
                  std::string key = std::string(geometry_name(ta)) + "-" +
                                    geometry_name(tb) + " (" + a.name + "/" +
                                    link_name(a, la) + ", " + b.name + "/" +
                                    link_name(b, lb) + ")";
                  ++unsupported[key];
                  continue;
                }
                pairs.push_back({static_cast<int>(i), la, ga,
                                 static_cast<int>(j), lb, gb, n, friction});
                num_contacts += n;
                for (int k = 0; k < n; ++k) {
                  contact_friction_.push_back(friction);
                }
              }
            }
          }
        }
      }
    }
    for (const auto& [key, count] : unsupported) {
      warnings.push_back("ignored unsupported collision pair " + key +
                         (count > 1 ? " x" + std::to_string(count) : ""));
    }
  }

  void apply_control(Body& b, const Scalar* control) {
    MultiBody& mb = *b.mb;
    const int n = static_cast<int>(b.actuated_links.size());
    const int tau_offset = mb.is_floating() ? 6 : 0;
    for (int i = 0; i < n; ++i) {
      auto& link = mb[b.actuated_links[i]];
      const Scalar q = mb.q(link.q_index);
      const Scalar qd = mb.qd(link.qd_index);
      Scalar force = Algebra::zero();
      link.armature = Algebra::from_double(
          b.armatures.empty() ? b.armature : b.armatures[i]);
      if (b.control_mode == "pd") {
        const Scalar q_target = control[b.control_offset + i];
        const Scalar kp = control[b.control_offset + n + i];
        const Scalar kd = control[b.control_offset + 2 * n + i];
        // Implicit PD: the torque uses the joint state at the end of the
        // time step, qd' = qd + dt qdd and q' = q + dt qd':
        //   tau = kp (q_target - q') - kd qd'
        //       = kp (q_target - q - dt qd) - kd qd - (dt kd + dt^2 kp) qdd
        // where the last term acts as additional joint inertia (armature).
        Scalar extra_armature = Algebra::zero();
        if (b.implicit_pd) {
          force = kp * (q_target - q - dt * qd) - kd * qd;
          extra_armature = dt * kd + dt * dt * kp;
        } else {
          force = kp * (q_target - q) - kd * qd;
        }
        if (b.feedforward) force += control[b.control_offset + 3 * n + i];
        if (b.effort_limits[i] >= 0) {
          // a saturated joint has a constant torque, without the implicit
          // PD inertia
          const Scalar limit = Algebra::from_double(b.effort_limits[i]);
          if (!b.clamp_implicit) {
            extra_armature = where_gt(force, limit, Algebra::zero(),
                                      where_lt(force, -limit, Algebra::zero(),
                                               extra_armature));
          }
          force = where_gt(force, limit, limit,
                           where_lt(force, -limit, -limit, force));
        }
        link.armature += extra_armature;
      } else if (b.control_mode == "torque") {
        force = control[b.control_offset + i];
        if (b.effort_limits[i] >= 0) {
          const Scalar limit = Algebra::from_double(b.effort_limits[i]);
          force = where_gt(force, limit, limit,
                           where_lt(force, -limit, -limit, force));
        }
      }
      if (!b.joint_damping.empty() && b.joint_damping[i] > 0) {
        // passive damping, after the effort limit, implicit
        const Scalar d = Algebra::from_double(b.joint_damping[i]);
        force -= d * qd;
        link.armature += dt * d;
      }
      if (!b.couplings.empty() && b.couplings[i].partner >= 0) {
        // pulled toward multiplier * q(partner) + offset: implicit in this
        // joint, explicit in the partner's
        const auto& cp = b.couplings[i];
        const auto& other = mb[b.actuated_links[cp.partner]];
        const Scalar m = Algebra::from_double(cp.multiplier);
        const Scalar k = Algebra::from_double(cp.stiffness);
        const Scalar d = Algebra::from_double(cp.damping);
        const Scalar qp = m * mb.q(other.q_index) +
                          Algebra::from_double(cp.offset);
        const Scalar qdp = m * mb.qd(other.qd_index);
        force += k * (qp + dt * qdp - q - dt * qd) + d * (qdp - qd);
        link.armature += dt * d + dt * dt * k;
      }
      const auto& limit = b.limits[i];
      if (limit[2] > 0 || limit[3] > 0) {
        // Joint limits: while the position after the step, q' = q + dt qd,
        // is past a limit, a spring of stiffness k and a damper d push the
        // joint back, implicitly like the PD:
        //   tau = k (limit - q - dt qd) - d qd - (dt d + dt^2 k) qdd,
        // only pushing (away from the limit): the explicit part is clamped
        // at zero when it would pull. The implicit inertia (dt d + dt^2 k)
        // stays while q' is past the limit, also when the force is clamped:
        // dropping it then lets the joints coupled to this one through the
        // mass matrix push it back in, and when dt^2 k exceeds a joint's
        // effective inertia (a stiff limit at a large step) the springs of
        // neighbouring joints take turns from step to step and hold each
        // other past their limits. With a stiff spring the joint stops at
        // the limit within the step.
        const Scalar lower = Algebra::from_double(limit[0]);
        const Scalar upper = Algebra::from_double(limit[1]);
        const Scalar k = Algebra::from_double(limit[2]);
        const Scalar d = Algebra::from_double(limit[3]);
        const Scalar next = q + dt * qd;
        const Scalar zero = Algebra::zero();
        const Scalar inertia = dt * d + dt * dt * k;
        const Scalar down = where_gt(next, upper, Algebra::one(), zero);  // past upper
        const Scalar up = where_lt(next, lower, Algebra::one(), zero);    // past lower
        force += down * Algebra::min(k * (upper - next) - d * qd, zero) +
                 up * Algebra::max(k * (lower - next) - d * qd, zero);
        link.armature += (down + up) * inertia;
      }
      mb.tau_[link.qd_index - tau_offset] = force;
    }
  }

  std::vector<std::unique_ptr<Geometry>> owned_geometries_;
};

}  // namespace tds
