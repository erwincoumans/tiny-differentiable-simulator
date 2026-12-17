#pragma once

// Description of a world of robots and objects, from which world_model.hpp
// builds a simulation and world_codegen.hpp generates batched kernels. The
// world is read from JSON, such as the "resolved" world that the tds_bake
// Python package (python/tds_bake) writes: all bodies are URDF files with
// absolute paths, and all joint values are given per joint name.
//
// {
//   "name": "g1",
//   "dt": 0.002777,                 time step of the step kernel
//   "substeps": 6,                  steps per control step (for the user)
//   "up_axis": "z",                 "z" or "y": the normal of the ground
//   "solver": "tds",                "tds": the kernels solve the contacts,
//                                   "external": another engine finds and
//                                   solves them (see WorldModel)
//   "gravity": [0, 0, -9.81],
//   "contact": {"friction": 0.75, "restitution": 0, "erp": 0.2,
//               "cfm": 1e-5, "iterations": 50, "split": true},
//   "ground": {"height": 0},        or null for no ground plane
//   "bodies": [{
//     "name": "g1",
//     "urdf": "/path/to/g1.urdf",
//     "floating": true,
//     "position": [0, 0, 0.793], "orientation": [0, 0, 0, 1],  (xyzw)
//     "joint_positions": {"left_knee_joint": 0.3},
//     "control": {"mode": "pd",      "pd", "torque" or "none"
//                 "kp": 1000, "kd": 10,
//                 "gains": {"left_.*_ankle.*": [40, 2]},  regex of joints
//                 "armature": 0.01, "implicit": true,
//                 "effort_limits": {"left_knee_joint": 139},
//                 "feedforward": false,   true: "pd" also takes torques
//                 "limits": {"left_knee_joint": [-0.1, 2.6, 5000, 100]}},
//                                 lower, upper, stiffness, damping
//     "collision": {"links": ["left_ankle_roll_link"],  or "all" / "none"
//                   "spheres": [{"link": "left_hand_palm_link",
//                                "radius": 0.02, "position": [0, 0, 0],
//                                "with": ["ball"]}],   optional
//                   "with": "all"}   or a list of body names, "ground"
//     "loops": [{"link_a": "l_rod", "link_b": "l_shin",   loop closures
//                "anchor_a": [0, 0, 0.05], "anchor_b": [0, 0, 0],
//                "axis_a": [0, 1, 0], "axis_b": [0, 1, 0],   in the links'
//                "kind": "hinge"}],    frames; "hinge", "ball" or "planar"
//     "contact_slots": [{"link": "foot_l", "points": 4}]   solver "slots"
//   }],
//   "soft": {"hertz": 30, "damping_ratio": 10, ...}  solver "slots", see Soft
// }
//
// With the solver "slots" the contacts are inputs of the step kernel instead
// of collision geometry: each contact slot is a manifold of up to "points"
// points between a link and a static surface (the ground), found by another
// engine or filled by the user, solved with the soft step of Box2D/Box3D
// (and Metamorphysics' robot manifolds), see WorldModel::step_slots.

#include <array>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

namespace tds {

struct WorldSpec {
  struct ContactSettings {
    double friction{0.75};
    double restitution{0};
    // Baumgarte error reduction and constraint force mixing
    double erp{0.2};
    double cfm{1e-5};
    // projected Gauss-Seidel iterations
    int iterations{50};
    bool nesterov{false};  // projected momentum with adaptive restart
    // separate kernels for the contact setup, the solver iterations and the
    // integration, see WorldModel
    bool split{true};
  };

  struct Control {
    // "pd": position targets, kp and kd of each actuated joint are inputs
    // "torque": joint torques are inputs
    // "none": passive joints
    std::string mode{"none"};
    double kp{0};
    double kd{0};
    // per-joint gains (kp, kd), the keys are regular expressions of joint
    // names, the first match is used
    std::vector<std::pair<std::string, std::pair<double, double>>> gains;
    // rotor inertia added to the actuated joints
    double armature{0};
    // implicit PD (stable for stiff gains and large time steps)
    bool implicit{true};
    // maximum torque of a joint, by joint name
    std::map<std::string, double> effort_limits;
    // "pd" control with a feed-forward torque per joint, added to the PD's
    // (the control is the targets, kp, kd, then the torques)
    bool feedforward{false};
    // joint limits of actuated joints, by joint name: lower, upper, and the
    // stiffness and damping of the implicit one-sided spring that keeps the
    // joint within them (see WorldModel::apply_control)
    std::map<std::string, std::array<double, 4>> limits;
    // a joint whose PD torque is clamped at its effort limit keeps the
    // implicit PD's inertia (dt kd + dt^2 kp) instead of losing it
    bool clamp_implicit{false};
    // per-joint rotor inertia (regular expressions of joint names, the first
    // match), instead of armature
    std::vector<std::pair<std::string, double>> armatures;
    // per-joint passive damping d (regex): -d qd added to the torque after
    // the effort limit, implicit (dt d added to the joint's inertia), as
    // MuJoCo's joint damping and Metamorphysics' robots'
    std::vector<std::pair<std::string, double>> damping;
    // a joint pulled toward multiplier * q(partner) + offset by an implicit
    // spring and damper, explicit in the partner's coordinate (a gripper's
    // fingers, as Metamorphysics' coupled joints: stiffness (dt d + dt^2 k)
    // added to the joint's inertia); one way, two joints coupled to each
    // other are a symmetric coupling
    struct Coupling {
      std::string joint, partner;
      double stiffness{0}, damping{0}, multiplier{1}, offset{0};
    };
    std::vector<Coupling> couplings;
    // joint stops (solver "slots"), by joint name: lower, upper. As
    // Metamorphysics' robots' joint ranges: a joint that would pass an end in
    // the step lands on it (an implicit spring 20 D / dt^2), one past it is
    // pushed back a fifth of the way (5.25 D / dt^2, damper 20 D / dt), with
    // D the joint's inertia (the mass matrix's diagonal, with its armature)
    std::map<std::string, std::array<double, 2>> stops;
  };

  // a loop closure between two links of a body (the base: its base link's
  // name): anchors and axes in the links' frames. "hinge": the anchors held
  // together and the axes aligned (5 rows), "ball": the anchors (3 rows),
  // "planar": the anchors within the plane perpendicular to axis_a (2 rows),
  // for a linkage whose joints cannot leave that plane.
  struct Loop {
    std::string link_a, link_b;
    double anchor_a[3]{0, 0, 0}, anchor_b[3]{0, 0, 0};
    double axis_a[3]{0, 0, 1}, axis_b[3]{0, 0, 1};
    std::string kind{"hinge"};
  };

  // solver "slots": a contact manifold of a link with up to `points` points,
  // with a static surface, or with a link of another body (other, other_link:
  // its name, "" for its base link) whose Jacobian the slot's rows also have
  struct ContactSlot {
    std::string link;
    int points{4};
    std::string other;
    std::string other_link;
  };

  struct CollisionSphere {
    std::string link;  // "" for the base
    double radius{0.01};
    double position[3]{0, 0, 0};
    // the bodies the sphere collides with, if has_with, otherwise the
    // bodies of the body (Collision::with)
    bool has_with{false};
    bool with_all{true};
    std::vector<std::string> with;
  };

  struct Collision {
    // "all", "none" or "list" (links)
    std::string mode{"all"};
    std::vector<std::string> links;
    std::vector<CollisionSphere> spheres;
    // the bodies it collides with ("ground" is the ground plane), all if
    // with_all
    bool with_all{true};
    std::vector<std::string> with;
  };

  struct Body {
    std::string name;
    std::string urdf;
    bool floating{true};
    double position[3]{0, 0, 0};
    double orientation[4]{0, 0, 0, 1};
    std::map<std::string, double> joint_positions;
    Control control;
    Collision collision;
    // friction coefficient of the body, the contact friction is the square
    // root of the product of the two bodies, -1 uses the world friction
    double friction{-1};
    std::vector<Loop> loops;
    std::vector<ContactSlot> contact_slots;
    // the factor of gravity on the body (0: weightless, as a gravity
    // compensated arm)
    double gravity_scale{1};
    // (solver "slots", a floating body of one link) its mass and principal
    // inertia (about its base frame's axes, at its origin) are inputs of the
    // step (the "params" array: mass, Ixx, Iyy, Izz), so that one baked world
    // serves objects of many masses
    bool inertia_input{false};
    // Ordered (URDF link, field) pairs. The scales default to one and
    // com_offset to zero. Distinct from the slots solver's absolute values.
    std::vector<std::array<std::string, 2>> inertia_inputs;
  };

  // The soft step of the solver "slots" (Box2D v3's, as Metamorphysics'
  // MMP_GpuPgsContactSolverCUDA): a contact is a spring of `hertz` (at most
  // 1/8 of the step rate) and damping ratio, twice as stiff and half as damped
  // against a static surface, pushing out at most contact_speed; points apart
  // by less than 4 linear_slop are speculative. Loops: the Baumgarte fraction
  // loop_erp of their error per step, the regularization and pivot of their
  // block, rows whose Jacobian's squared norm is below loop_min_norm2 at the
  // initial state are left out, and a Gauss-Newton position step after the
  // integration (post_stabilization).
  struct Soft {
    double hertz{30};
    double damping_ratio{10};
    double contact_speed{3};
    double linear_slop{0.005};
    double twist_friction{1};
    double loop_erp{0.2};
    double loop_regularization{1e-5};
    double loop_pivot{1e-4};
    double loop_min_norm2{1e-8};
    bool post_stabilization{true};
    // Metamorphysics' manifold model over the whole world (see
    // WorldModel::step_manifolds): each point of a slot is an anchor in the
    // link's frame and one in the other body's link frame (or the world's),
    // with the separation when they were found, so that the same contacts
    // serve all sub-steps of a world step (the separation follows the
    // anchors); the push pass uses the separation now; slots of two bodies
    // are soft as dynamic pairs (hertz, damping_ratio), the others twice as
    // stiff and half as damped.
    bool local_anchors{false};
    // with local_anchors: the rows of the slots (Jacobians, responses,
    // effective masses, friction centres) built once per world step by a
    // function "prepare" at the world step's start, which the step function
    // of each sub-step reads (Metamorphysics' robots without their response
    // every sub-step: their rows, and the rigid bodies' lever arms, fixed for
    // the world step), see WorldModel::prepare_manifolds
    bool step_rows{false};
  };

  std::string name{"world"};
  // "tds": the kernels solve the contacts of the collision geometry,
  // "external": another engine finds and solves all contacts, and the
  // kernels only compute the dynamics of the bodies
  std::string solver{"tds"};
  Soft soft;
  double dt{1. / 360.};
  int substeps{1};
  // the normal of the ground plane: 1 (y) or 2 (z)
  int up_axis{2};
  double gravity[3]{0, 0, -9.81};
  ContactSettings contact;
  bool has_ground{true};
  double ground_height{0};
  double ground_friction{-1};
  std::vector<Body> bodies;

  static WorldSpec from_json(const std::string& text) {
    return from_json(nlohmann::json::parse(text));
  }

  static WorldSpec from_json(const nlohmann::json& j) {
    WorldSpec spec;
    spec.name = j.value("name", spec.name);
    spec.dt = j.value("dt", spec.dt);
    spec.substeps = j.value("substeps", spec.substeps);
    spec.solver = j.value("solver", spec.solver);
    if (spec.solver != "tds" && spec.solver != "external" &&
        spec.solver != "slots") {
      throw std::runtime_error(
          "solver must be \"tds\", \"external\" or \"slots\", not \"" +
          spec.solver + "\".");
    }
    if (j.contains("soft") && j.at("soft").is_object()) {
      const auto& o = j.at("soft");
      Soft& f = spec.soft;
      f.hertz = o.value("hertz", f.hertz);
      f.damping_ratio = o.value("damping_ratio", f.damping_ratio);
      f.contact_speed = o.value("contact_speed", f.contact_speed);
      f.linear_slop = o.value("linear_slop", f.linear_slop);
      f.twist_friction = o.value("twist_friction", f.twist_friction);
      f.loop_erp = o.value("loop_erp", f.loop_erp);
      f.loop_regularization =
          o.value("loop_regularization", f.loop_regularization);
      f.loop_pivot = o.value("loop_pivot", f.loop_pivot);
      f.loop_min_norm2 = o.value("loop_min_norm2", f.loop_min_norm2);
      f.post_stabilization =
          o.value("post_stabilization", f.post_stabilization);
      f.local_anchors = o.value("local_anchors", f.local_anchors);
      f.step_rows = o.value("step_rows", f.step_rows);
    }
    const std::string up_axis = j.value("up_axis", std::string("z"));
    if (up_axis != "y" && up_axis != "z") {
      throw std::runtime_error("up_axis must be \"z\" or \"y\", not \"" +
                               up_axis + "\".");
    }
    spec.up_axis = up_axis == "y" ? 1 : 2;
    read_array(j, "gravity", spec.gravity, 3);
    if (j.contains("contact")) {
      const auto& c = j.at("contact");
      spec.contact.friction = c.value("friction", spec.contact.friction);
      spec.contact.restitution =
          c.value("restitution", spec.contact.restitution);
      spec.contact.erp = c.value("erp", spec.contact.erp);
      spec.contact.cfm = c.value("cfm", spec.contact.cfm);
      spec.contact.iterations = c.value("iterations", spec.contact.iterations);
      spec.contact.nesterov = c.value("nesterov", false);
      if (spec.contact.nesterov && spec.solver != "tds") {
        throw std::invalid_argument("contact.nesterov requires solver \"tds\"");
      }
      spec.contact.split = c.value("split", spec.contact.split);
    }
    if (j.contains("ground")) {
      const auto& g = j.at("ground");
      spec.has_ground = !g.is_null() && !(g.is_boolean() && !g.get<bool>());
      if (g.is_object()) {
        spec.ground_height = g.value("height", 0.);
        spec.ground_friction = g.value("friction", -1.);
      }
    }
    for (const auto& b : j.at("bodies")) {
      Body body;
      body.name = b.at("name").get<std::string>();
      body.urdf = b.at("urdf").get<std::string>();
      body.floating = b.value("floating", body.floating);
      read_array(b, "position", body.position, 3);
      read_array(b, "orientation", body.orientation, 4);
      body.friction = b.value("friction", body.friction);
      if (b.contains("joint_positions")) {
        for (const auto& [name, value] : b.at("joint_positions").items()) {
          body.joint_positions[name] = value.get<double>();
        }
      }
      if (b.contains("control")) {
        const auto& c = b.at("control");
        Control& control = body.control;
        control.mode = c.value("mode", std::string("pd"));
        if (control.mode != "pd" && control.mode != "torque" &&
            control.mode != "none") {
          throw std::runtime_error("Body \"" + body.name +
                                   "\": unknown control mode \"" +
                                   control.mode + "\".");
        }
        control.kp = c.value("kp", control.kp);
        control.kd = c.value("kd", control.kd);
        control.armature = c.value("armature", control.armature);
        control.implicit = c.value("implicit", control.implicit);
        if (c.contains("gains")) {
          for (const auto& [pattern, gains] : c.at("gains").items()) {
            control.gains.push_back(
                {pattern, {gains.at(0).get<double>(), gains.at(1).get<double>()}});
          }
        }
        if (c.contains("effort_limits")) {
          for (const auto& [name, value] : c.at("effort_limits").items()) {
            control.effort_limits[name] = value.get<double>();
          }
        }
        control.feedforward = c.value("feedforward", control.feedforward);
        control.clamp_implicit =
            c.value("clamp_implicit", control.clamp_implicit);
        if (c.contains("limits")) {
          for (const auto& [name, value] : c.at("limits").items()) {
            if (!value.is_array() || value.size() != 4) {
              throw std::runtime_error(
                  "Body \"" + body.name + "\": the limits of joint \"" +
                  name + "\" must be [lower, upper, stiffness, damping].");
            }
            std::array<double, 4> limit;
            for (int i = 0; i < 4; ++i) limit[i] = value.at(i).get<double>();
            control.limits[name] = limit;
          }
        }
        if (c.contains("armatures")) {
          for (const auto& [pattern, value] : c.at("armatures").items()) {
            control.armatures.push_back({pattern, value.get<double>()});
          }
        }
        if (c.contains("damping")) {
          for (const auto& [pattern, value] : c.at("damping").items()) {
            control.damping.push_back({pattern, value.get<double>()});
          }
        }
        if (c.contains("couplings")) {
          for (const auto& k : c.at("couplings")) {
            Control::Coupling coupling;
            coupling.joint = k.at("joint").get<std::string>();
            coupling.partner = k.at("partner").get<std::string>();
            coupling.stiffness = k.value("stiffness", 0.);
            coupling.damping = k.value("damping", 0.);
            coupling.multiplier = k.value("multiplier", 1.);
            coupling.offset = k.value("offset", 0.);
            control.couplings.push_back(coupling);
          }
        }
        if (c.contains("stops")) {
          for (const auto& [name, value] : c.at("stops").items()) {
            if (!value.is_array() || value.size() != 2) {
              throw std::runtime_error("Body \"" + body.name +
                                       "\": the stops of joint \"" + name +
                                       "\" must be [lower, upper].");
            }
            control.stops[name] = {value.at(0).get<double>(),
                                   value.at(1).get<double>()};
          }
        }
      }
      body.gravity_scale = b.value("gravity_scale", body.gravity_scale);
      body.inertia_input = b.value("inertia_input", body.inertia_input);
      body.inertia_inputs = b.value("inertia_inputs", body.inertia_inputs);
      if (b.contains("collision")) {
        const auto& c = b.at("collision");
        Collision& collision = body.collision;
        if (c.contains("links")) {
          const auto& links = c.at("links");
          if (links.is_string()) {
            collision.mode = links.get<std::string>();
            if (collision.mode != "all" && collision.mode != "none") {
              throw std::runtime_error("Body \"" + body.name +
                                       "\": collision links must be \"all\", "
                                       "\"none\" or a list of link names.");
            }
          } else {
            collision.mode = "list";
            collision.links = links.get<std::vector<std::string>>();
          }
        }
        if (c.contains("spheres")) {
          for (const auto& s : c.at("spheres")) {
            CollisionSphere sphere;
            sphere.link = s.value("link", std::string());
            sphere.radius = s.at("radius").get<double>();
            read_array(s, "position", sphere.position, 3);
            if (s.contains("with")) {
              sphere.has_with = true;
              read_with(s.at("with"), sphere.with_all, sphere.with);
            }
            collision.spheres.push_back(sphere);
          }
        }
        if (c.contains("with")) {
          read_with(c.at("with"), collision.with_all, collision.with);
        }
      }
      if (b.contains("loops")) {
        for (const auto& l : b.at("loops")) {
          Loop loop;
          loop.link_a = l.at("link_a").get<std::string>();
          loop.link_b = l.at("link_b").get<std::string>();
          read_array(l, "anchor_a", loop.anchor_a, 3);
          read_array(l, "anchor_b", loop.anchor_b, 3);
          read_array(l, "axis_a", loop.axis_a, 3);
          read_array(l, "axis_b", loop.axis_b, 3);
          loop.kind = l.value("kind", loop.kind);
          if (loop.kind != "hinge" && loop.kind != "ball" &&
              loop.kind != "planar") {
            throw std::runtime_error("Body \"" + body.name +
                                     "\": a loop's kind must be hinge, ball "
                                     "or planar, not \"" + loop.kind + "\".");
          }
          body.loops.push_back(loop);
        }
      }
      if (b.contains("contact_slots")) {
        for (const auto& c : b.at("contact_slots")) {
          ContactSlot slot;
          slot.link = c.at("link").get<std::string>();
          slot.points = c.value("points", slot.points);
          slot.other = c.value("other", slot.other);
          slot.other_link = c.value("other_link", slot.other_link);
          if (slot.points < 1 || slot.points > 8) {
            throw std::runtime_error("Body \"" + body.name +
                                     "\": a contact slot has 1 to 8 points.");
          }
          body.contact_slots.push_back(slot);
        }
      }
      spec.bodies.push_back(body);
    }
    return spec;
  }

 private:
  static void read_with(const nlohmann::json& with, bool& with_all,
                        std::vector<std::string>& names) {
    if (with.is_string()) {
      with_all = with.get<std::string>() == "all";
      names.clear();
      if (!with_all) names = {with.get<std::string>()};
    } else {
      with_all = false;
      names = with.get<std::vector<std::string>>();
    }
  }

  static void read_array(const nlohmann::json& j, const char* key,
                         double* values, int size) {
    if (!j.contains(key)) return;
    const auto& a = j.at(key);
    if (!a.is_array() || static_cast<int>(a.size()) != size) {
      throw std::runtime_error(std::string("\"") + key + "\" must have " +
                               std::to_string(size) + " numbers.");
    }
    for (int i = 0; i < size; ++i) values[i] = a.at(i).get<double>();
  }
};

}  // namespace tds
