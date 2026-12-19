#pragma once

// A Newton engine Spec from a URDF parsed by TDS (urdf/urdf_parser.hpp), the way MuJoCo imports a URDF: a body per link
// with its frame at the joint, the joint axis in that frame, the inertial frame's tensor rotated into the body frame,
// fixed joints merged (fusestatic). TDS's parser skips <limit> and <dynamics>: pass the URDF text to read the joint
// ranges, effort limits (the force range of the joint's actuator, as MuJoCo's actuatorfrcrange) and damping from it.
// URDF has no actuators, gains, armature or contact parameters: UrdfOptions sets them.
// Collision spheres and capsules collide with the plane; collision boxes can contribute their 8 corners as small
// spheres (box-plane contacts are corner contacts); meshes and cylinders are ignored.

#include <tinyxml2.h>

#include <cmath>
#include <functional>
#include <map>
#include <string>

#include "newton_model.hpp"
#include "../geometry.hpp"
#include "../link.hpp"
#include "../urdf_structures.hpp"

namespace tds {
namespace newton {

struct UrdfOptions {
  bool floating_base = true;
  double base_pos[3] = {0, 0, 0};
  double base_quat[4] = {1, 0, 0, 0};
  double armature = 0, damping = 0;
  double kp = 0, kv = 0;        // kp > 0: a position actuator (MuJoCo's <position kp kv>) on every hinge and slide
  double effort_limit = 0;      // > 0: actuator force range [-effort_limit, effort_limit], else the URDF's effort
  bool limits = true;           // revolute / prismatic limits with lower < upper (from the URDF text)
  double box_corner_radius = -1;  // >= 0: collision boxes add their corners as spheres of this radius
  std::function<bool(const std::string& link)> collides;  // which links' shapes collide (default: all)
  double friction = 1;          // of the robot's geoms
  PlaneSpec plane;
  Options opt;
};

// What TDS's URDF parser leaves out of a joint
struct UrdfJointExtra {
  bool has_limit = false;
  double lower = 0, upper = 0, effort = 0, velocity = 0, damping = 0;
};
inline std::map<std::string, UrdfJointExtra> urdf_joint_extras(const std::string& xml) {
  std::map<std::string, UrdfJointExtra> out;
  tinyxml2::XMLDocument doc;
  if (xml.empty() || doc.Parse(xml.c_str()) != tinyxml2::XML_SUCCESS) return out;
  const tinyxml2::XMLElement* robot = doc.FirstChildElement("robot");
  for (const tinyxml2::XMLElement* j = robot ? robot->FirstChildElement("joint") : nullptr; j; j = j->NextSiblingElement("joint")) {
    const char* name = j->Attribute("name");
    if (!name) continue;
    UrdfJointExtra e;
    if (const tinyxml2::XMLElement* l = j->FirstChildElement("limit")) {
      e.has_limit = l->Attribute("lower") && l->Attribute("upper");
      e.lower = l->DoubleAttribute("lower");
      e.upper = l->DoubleAttribute("upper");
      e.effort = l->DoubleAttribute("effort");
      e.velocity = l->DoubleAttribute("velocity");
      const char* type = j->Attribute("type");
      if (type && std::string(type) == "continuous") e.has_limit = false;
    }
    if (const tinyxml2::XMLElement* d = j->FirstChildElement("dynamics")) e.damping = d->DoubleAttribute("damping");
    out[name] = e;
  }
  return out;
}

namespace detail {
// URDF rpy: R = Rz(yaw) Ry(pitch) Rx(roll), as a w x y z quaternion
inline void rpy_quat(double r, double p, double y, double* q) {
  const double cr = std::cos(r / 2), sr = std::sin(r / 2), cp = std::cos(p / 2), sp = std::sin(p / 2), cy = std::cos(y / 2),
               sy = std::sin(y / 2);
  q[0] = cr * cp * cy + sr * sp * sy;
  q[1] = sr * cp * cy - cr * sp * sy;
  q[2] = cr * sp * cy + sr * cp * sy;
  q[3] = cr * cp * sy - sr * sp * cy;
}
}  // namespace detail

template <typename Algebra>
Spec from_urdf(const UrdfStructures<Algebra>& urdf, const UrdfOptions& o = UrdfOptions(), const std::string& xml = "") {
  const std::map<std::string, UrdfJointExtra> extras = urdf_joint_extras(xml);
  detail::require(urdf.base_links.size() == 1, "one base link");
  detail::require(urdf.joints.size() == urdf.links.size(), "a joint per link");
  Spec s;
  s.plane = o.plane;
  s.opt = o.opt;
  const int nl = int(urdf.links.size());
  auto link = [&](int i) -> const UrdfLink<Algebra>& { return i ? urdf.links[i - 1] : urdf.base_links[0]; };
  std::vector<double> effort;  // the URDF's effort limit of each body's joint
  for (int i = 0; i <= nl; ++i) {
    const auto& l = link(i);
    BodySpec b;
    b.name = l.link_name;
    if (i == 0) {
      b.parent = -1;
      b.joint = o.floating_base ? JOINT_FREE : JOINT_FIXED;
      for (int k = 0; k < 3; ++k) b.pos[k] = o.base_pos[k];
      for (int k = 0; k < 4; ++k) b.quat[k] = o.base_quat[k];
      detail::require(o.floating_base, "a fixed base: weld the base link by giving its children a fixed parent (not supported yet)");
    } else {
      const auto& j = urdf.joints[i - 1];
      detail::require(j.child_name == l.link_name, "joint " + j.joint_name + " does not move link " + l.link_name);
      b.parent = l.parent_index + 1;
      detail::require(b.parent >= 0 && b.parent < i, "link " + l.link_name + ": its parent must come first");
      for (int k = 0; k < 3; ++k) b.pos[k] = double(j.joint_origin_xyz[k]);
      detail::rpy_quat(double(j.joint_origin_rpy[0]), double(j.joint_origin_rpy[1]), double(j.joint_origin_rpy[2]), b.quat);
      for (int k = 0; k < 3; ++k) b.axis[k] = double(j.joint_axis_xyz[k]);
      switch (j.joint_type) {
        case tds::JOINT_FIXED: b.joint = JOINT_FIXED; break;
        case tds::JOINT_REVOLUTE_X: b.joint = JOINT_HINGE; b.axis[0] = 1; b.axis[1] = b.axis[2] = 0; break;
        case tds::JOINT_REVOLUTE_Y: b.joint = JOINT_HINGE; b.axis[1] = 1; b.axis[0] = b.axis[2] = 0; break;
        case tds::JOINT_REVOLUTE_Z: b.joint = JOINT_HINGE; b.axis[2] = 1; b.axis[0] = b.axis[1] = 0; break;
        case tds::JOINT_REVOLUTE_AXIS: b.joint = JOINT_HINGE; break;
        case tds::JOINT_PRISMATIC_X: b.joint = JOINT_SLIDE; b.axis[0] = 1; b.axis[1] = b.axis[2] = 0; break;
        case tds::JOINT_PRISMATIC_Y: b.joint = JOINT_SLIDE; b.axis[1] = 1; b.axis[0] = b.axis[2] = 0; break;
        case tds::JOINT_PRISMATIC_Z: b.joint = JOINT_SLIDE; b.axis[2] = 1; b.axis[0] = b.axis[1] = 0; break;
        case tds::JOINT_PRISMATIC_AXIS: b.joint = JOINT_SLIDE; break;
        default: detail::require(false, "joint " + j.joint_name + ": unsupported type");
      }
      if (b.joint != JOINT_FIXED) {
        b.armature = o.armature;
        b.damping = o.damping;
        double lo = double(j.joint_lower_limit), hi = double(j.joint_upper_limit);
        const auto e = extras.find(j.joint_name);
        if (e != extras.end()) {
          if (e->second.has_limit) { lo = e->second.lower; hi = e->second.upper; }
          if (e->second.damping > 0) b.damping = e->second.damping;
          effort.resize(i + 1, 0.0);
          effort[i] = e->second.effort;
        }
        b.limited = o.limits && lo < hi;
        b.range[0] = lo;
        b.range[1] = hi;
      }
    }
    // inertial: the tensor about the center of mass in the inertial frame, rotated into the link frame
    const auto& in = l.urdf_inertial;
    b.mass = double(in.mass);
    for (int k = 0; k < 3; ++k) b.ipos[k] = double(in.origin_xyz[k]);
    double q[4];
    detail::rpy_quat(double(in.origin_rpy[0]), double(in.origin_rpy[1]), double(in.origin_rpy[2]), q);
    const detail::Mat3 R = detail::Mat3::quat(q);
    const double xx = double(in.inertia_xxyyzz[0]), yy = double(in.inertia_xxyyzz[1]), zz = double(in.inertia_xxyyzz[2]);
    const double xy = double(in.inertia_xyxzyz[0]), xz = double(in.inertia_xyxzyz[1]), yz = double(in.inertia_xyxzyz[2]);
    const detail::Mat3 I0 = {{xx, xy, xz, xy, yy, yz, xz, yz, zz}};
    const detail::Mat3 I = R * I0 * R.transpose();
    const double v[6] = {I.m[0], I.m[4], I.m[8], I.m[1], I.m[2], I.m[5]};
    for (int k = 0; k < 6; ++k) b.inertia[k] = v[k];
    s.bodies.push_back(b);
    // collision shapes
    if (o.collides && !o.collides(l.link_name)) continue;
    for (const auto& c : l.urdf_collision_shapes) {
      const auto& g = c.geometry;
      GeomSpec gs;
      gs.body = i;
      gs.friction = o.friction;
      for (int k = 0; k < 3; ++k) gs.pos[k] = double(c.origin_xyz[k]);
      detail::rpy_quat(double(c.origin_rpy[0]), double(c.origin_rpy[1]), double(c.origin_rpy[2]), gs.quat);
      if (g.geom_type == tds::TINY_SPHERE_TYPE) {
        gs.type = GEOM_SPHERE;
        gs.radius = double(g.sphere.radius);
        s.geoms.push_back(gs);
      } else if (g.geom_type == tds::TINY_CAPSULE_TYPE) {
        gs.type = GEOM_CAPSULE;
        gs.radius = double(g.capsule.radius);
        gs.halflength = 0.5 * double(g.capsule.length);
        s.geoms.push_back(gs);
      } else if (g.geom_type == tds::TINY_BOX_TYPE && o.box_corner_radius >= 0) {
        const detail::Mat3 Rb = detail::Mat3::quat(gs.quat);
        for (int corner = 0; corner < 8; ++corner) {
          const double h[3] = {0.5 * double(g.box.extents[0]) * (corner & 1 ? 1 : -1),
                               0.5 * double(g.box.extents[1]) * (corner & 2 ? 1 : -1),
                               0.5 * double(g.box.extents[2]) * (corner & 4 ? 1 : -1)};
          GeomSpec cs = gs;
          double p[3];
          Rb.apply(h, p);
          for (int k = 0; k < 3; ++k) cs.pos[k] = gs.pos[k] + p[k];
          cs.quat[0] = 1; cs.quat[1] = cs.quat[2] = cs.quat[3] = 0;
          cs.type = GEOM_SPHERE;
          cs.radius = o.box_corner_radius;
          s.geoms.push_back(cs);
        }
      }
    }
  }
  if (o.kp > 0)
    for (int i = 1; i < int(s.bodies.size()); ++i) {
      if (s.bodies[i].joint != JOINT_HINGE && s.bodies[i].joint != JOINT_SLIDE) continue;
      ActuatorSpec a = ActuatorSpec::position(i, o.kp, o.kv);
      const double lim = o.effort_limit > 0 ? o.effort_limit : (i < int(effort.size()) ? effort[i] : 0.0);
      if (lim > 0) {
        a.forcelimited = true;
        a.forcerange[0] = -lim;
        a.forcerange[1] = lim;
      }
      s.actuators.push_back(a);
    }
  return s;
}

}  // namespace newton
}  // namespace tds
