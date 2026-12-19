#pragma once

// Generates the batched kernels of a world (world_model.hpp) from its
// description (world_spec.hpp) with tds::KernelCodegen, as run time sources
// (kernels_cpu.cpp, kernels_cuda.cu and kernels.json, see kernel_loader.hpp).
// kernels.json describes the layout of the arrays in "metadata": the bodies,
// their joints, actuators, links and contacts.
//
// The generated functions are
//   contact, pgs, integrate  a time step with contacts (WorldSpec contact
//                            "split", the default), see world_model.hpp
//   step                     a whole time step, if the world has no contacts
//                            or "split" is false
//   predict, articulation,   a time step with the contacts solved by another
//   advance                  engine (WorldSpec solver "external"), see
//                            world_model.hpp
//   poses                    state -> world poses of the visual shapes
//   links                    state -> world poses of the bases and links

#include <cctype>
#include <string>
#include <vector>

#include "math/eigen_algebra.hpp"
#include "nlohmann/json.hpp"
#include "utils/kernel_codegen.hpp"
#include "world_model.hpp"

namespace tds {

// the world name as a C++ identifier, for the namespace of the kernels
inline std::string world_kernel_name(const std::string& name) {
  std::string id;
  for (char c : name) {
    id += std::isalnum(static_cast<unsigned char>(c)) ? c : '_';
  }
  if (id.empty() || std::isdigit(static_cast<unsigned char>(id[0]))) {
    id = "w" + id;
  }
  return id;
}

template <typename Algebra>
nlohmann::json world_layout(const WorldModel<Algebra>& model) {
  using nlohmann::json;
  json layout;
  layout["state_dim"] = model.state_dim();
  layout["control_dim"] = model.control_dim();
  layout["velocity_dim"] = model.velocity_dim();
  layout["num_contacts"] = model.num_contacts;
  layout["num_visuals"] = model.num_visuals();
  layout["num_links"] = model.num_links();
  layout["split"] = model.num_contacts > 0 && model.spec.contact.split;
  layout["solver"] = model.spec.solver;
  layout["factor_dim"] = model.factor_dim();
  layout["dof_axis_dim"] = model.dof_axis_dim();
  layout["contacts_dim"] = model.contacts_dim();
  layout["impulses_dim"] = model.impulses_dim();
  layout["params_dim"] = model.params_dim();
  layout["default_params"] = model.default_params();
  layout["local_anchors"] = model.local_anchors();
  layout["step_rows"] = model.step_rows();
  layout["rows_dim"] = model.rows_dim();
  if (model.slots_mode()) {
    const auto& f = model.spec.soft;
    layout["soft"] = {{"hertz", f.hertz},
                      {"damping_ratio", f.damping_ratio},
                      {"contact_speed", f.contact_speed},
                      {"linear_slop", f.linear_slop},
                      {"twist_friction", f.twist_friction},
                      {"loop_erp", f.loop_erp},
                      {"loop_regularization", f.loop_regularization},
                      {"loop_pivot", f.loop_pivot},
                      {"loop_min_norm2", f.loop_min_norm2},
                      {"post_stabilization", f.post_stabilization}};
  }
  layout["iterations"] = model.spec.contact.iterations;
  if (model.spec.contact.nesterov) layout["nesterov"] = true;
  layout["dt"] = model.spec.dt;
  layout["substeps"] = model.spec.substeps;
  layout["default_state"] = model.default_state();
  layout["default_control"] = model.default_control();
  layout["warnings"] = model.warnings;
  json bodies = json::array();
  for (const auto& b : model.bodies) {
    if (b.is_ground) continue;
    json body;
    body["name"] = b.name;
    body["floating"] = b.mb->is_floating();
    body["q_offset"] = b.q_offset;
    body["q_dim"] = b.mb->dof();
    body["qd_offset"] = b.qd_offset;
    body["qd_dim"] = b.mb->dof_qd();
    body["base_link"] = b.base_link;
    body["control_mode"] = b.control_mode;
    body["control_offset"] = b.control_offset;
    if (b.feedforward) body["feedforward"] = true;
    body["control_dim"] = b.control_dim();
    body["visual_offset"] = b.visual_offset;
    body["num_visuals"] = b.num_visuals;
    body["link_offset"] = b.link_offset;
    // the kinematic tree of the degrees of freedom and the layout of the
    // factorization of the mass matrix (WorldModel::Body), for the solver
    // "external"
    body["velocity_offset"] = b.velocity_offset;
    body["parent"] = b.parent;
    body["factor_index"] = b.factor_index;
    body["factor_offset"] = b.factor_offset;
    body["factor_size"] = b.in_contact ? b.factor_size : 0;
    body["link_dofs"] = b.link_dofs;
    json joints = json::array();
    std::vector<int> actuator_of_link(b.mb->num_links(), -1);
    for (size_t i = 0; i < b.actuated_links.size(); ++i) {
      actuator_of_link[b.actuated_links[i]] = static_cast<int>(i);
    }
    json links = json::array();
    links.push_back(b.base_link);
    for (const auto& link : *b.mb) {
      links.push_back(link.link_name);
      if (link.joint_type == JOINT_FIXED) continue;
      json joint;
      joint["name"] = link.joint_name;
      joint["link"] = link.link_name;
      joint["type"] = link.joint_type == JOINT_SPHERICAL ? "spherical"
                      : (link.joint_type == JOINT_PRISMATIC_X ||
                         link.joint_type == JOINT_PRISMATIC_Y ||
                         link.joint_type == JOINT_PRISMATIC_Z ||
                         link.joint_type == JOINT_PRISMATIC_AXIS)
                          ? "prismatic"
                          : "revolute";
      joint["q"] = b.q_offset + link.q_index;
      joint["qd"] = b.qd_offset + link.qd_index;
      joint["actuator"] = actuator_of_link[link.index];
      joints.push_back(joint);
    }
    body["joints"] = joints;
    body["links"] = links;
    json actuators = json::array();
    for (size_t i = 0; i < b.actuated_links.size(); ++i) {
      const auto& link = b.mb->links()[b.actuated_links[i]];
      json a;
      a["joint"] = link.joint_name;
      a["kp"] = b.default_kp[i];
      a["kd"] = b.default_kd[i];
      a["effort_limit"] = b.effort_limits[i];
      const auto& limit = b.limits[i];
      if (limit[2] > 0 || limit[3] > 0) {
        a["limit"] = {limit[0], limit[1], limit[2], limit[3]};
      }
      actuators.push_back(a);
    }
    body["actuators"] = actuators;
    auto name_of = [&](int link) {
      return link < 0 ? b.base_link : b.mb->links()[link].link_name;
    };
    json slots = json::array();
    for (const auto& slot : b.slots) {
      json js = {{"link", name_of(slot.link)},
                 {"points", slot.points},
                 {"contact_offset", slot.contact_offset},
                 {"impulse_offset", slot.impulse_offset}};
      if (slot.other >= 0) {
        const auto& o = model.bodies[slot.other];
        js["other"] = o.name;
        js["other_link"] = slot.other_link < 0
                               ? o.base_link
                               : o.mb->links()[slot.other_link].link_name;
      }
      slots.push_back(js);
    }
    body["contact_slots"] = slots;
    body["gravity_scale"] = b.gravity_scale;
    if (b.inertia_input) {
      body["inertia_input"] = true;
      body["param_offset"] = b.param_offset;
    }
    int param = b.param_offset;
    for (const auto& input : b.inertia_inputs) {
      body["inertia_inputs"].push_back({{"link", name_of(input.link)},
                                        {"field", input.field},
                                        {"offset", param},
                                        {"width", input.width()}});
      param += input.width();
    }
    json loops = json::array();
    for (const auto& l : b.loops) {
      loops.push_back({{"link_a", name_of(l.link_a)},
                       {"link_b", name_of(l.link_b)},
                       {"rows", l.num_rows}});
    }
    body["loops"] = loops;
    body["loop_rows"] = b.loop_rows;
    body["dropped_loop_rows"] = b.dropped_loop_rows;
    body["loop_impulse_offset"] = b.loop_impulse_offset;
    bodies.push_back(body);
  }
  layout["bodies"] = bodies;
  json contacts = json::array();
  int first = 0;
  for (const auto& pair : model.pairs) {
    const auto& a = model.bodies[pair.body_a];
    const auto& b = model.bodies[pair.body_b];
    auto link_name = [](const auto& body, int link) {
      return link < 0 ? body.base_link : body.mb->links()[link].link_name;
    };
    json c;
    c["body_a"] = a.name;
    c["link_a"] = a.is_ground ? std::string() : link_name(a, pair.link_a);
    c["body_b"] = b.name;
    c["link_b"] = link_name(b, pair.link_b);
    c["first"] = first;
    c["count"] = pair.num_points;
    c["friction"] = pair.friction;
    contacts.push_back(c);
    first += pair.num_points;
  }
  layout["contacts"] = contacts;
  return layout;
}

// Traces the functions of the world and writes the run time sources of its
// kernels to the directory. Returns the layout of the world.
inline nlohmann::json generate_world_kernels(
    const WorldSpec& spec, const std::string& directory,
    const KernelCodegen::Options& options = KernelCodegen::Options()) {
  using ADScalar = KernelCodegen::ADScalar;
  using ADAlgebra = EigenAlgebraT<ADScalar>;
  using X = std::vector<ADScalar>;
  WorldModel<ADAlgebra> model(spec);
  // the double model computes the values at which the functions are traced
  WorldModel<EigenAlgebra> double_model(spec);
  for (const auto& w : model.warnings) {
    std::cout << "Warning: " << w << std::endl;
  }

  KernelCodegen codegen(world_kernel_name(spec.name));
  codegen.options() = options;
  codegen.add_constant("dt", spec.dt);
  codegen.add_constant("substeps", spec.substeps);
  codegen.add_constant("iterations", spec.contact.iterations);
  codegen.add_constant("num_contacts", model.num_contacts);
  codegen.add_string("world", spec.name);

  const int ns = model.state_dim();
  const int nc = model.control_dim();
  const int nv = model.velocity_dim();
  const int m = model.mlcp_rows();
  const std::vector<double> state = double_model.default_state();
  const std::vector<double> control = double_model.default_control();
  auto concat = [](std::vector<double> a, const std::vector<double>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
  };
  const bool split = model.num_contacts > 0 && spec.contact.split;
  if (model.slots_mode()) {
    // the loops' rows in use, from the initial state (choose_loop_rows)
    double_model.choose_loop_rows();
    model.copy_loop_rows(double_model);
    for (const auto& b : double_model.bodies) {
      for (const auto& [l, k] : b.dropped_loop_rows) {
        std::cout << "Loop " << l << " of body " << b.name << ": row " << k
                  << " left out (its Jacobian vanishes)" << std::endl;
      }
    }
  }
  // Supply variable inertias only where dynamics or mass factors are traced.
  // With no inputs the kernel signatures and cache keys stay unchanged.
  std::vector<KernelArray> dynamics = {{"state", ns}, {"control", nc}};
  auto nominal = concat(state, control);
  if (!model.slots_mode() && model.params_dim()) {
    dynamics.push_back({"params", model.params_dim()});
    nominal = concat(nominal, double_model.default_params());
  }
  if (model.step_rows()) {
    // the slots' rows once per world step (prepare_manifolds), the sub-steps
    // with them (substep_manifolds)
    const int nk = model.contacts_dim();
    const int ni = model.impulses_dim();
    const int np = model.params_dim();
    const int nr = model.rows_dim();
    const std::vector<double> contacts = double_model.trace_contacts();
    const std::vector<double> impulses(ni, 0.);
    const std::vector<double> params = double_model.default_params();
    std::vector<KernelArray> inputs = {
        {"state", ns}, {"control", nc}, {"contacts", nk}};
    if (np > 0) inputs.push_back({"params", np});
    codegen.add_function(
        "prepare", inputs, {{"rows", nr}},
        concat(concat(concat(state, control), contacts), params),
        [&](const X& x, X& y) {
          model.prepare_manifolds(&x[0], &x[ns], &x[ns + nc],
                                  np > 0 ? &x[ns + nc + nk] : nullptr, &y[0]);
        });
    // (the step is traced at the rows of the trace's contacts)
    std::vector<double> rows(nr, 0.);
    double_model.prepare_manifolds(state.data(), control.data(),
                                   contacts.data(), params.data(),
                                   rows.data());
    inputs = {{"state", ns}, {"control", nc}, {"contacts", nk}, {"rows", nr},
              {"impulses", ni}};
    if (np > 0) inputs.push_back({"params", np});
    codegen.add_function(
        "step", inputs, {{"next_state", ns}, {"impulses_next", ni}},
        concat(concat(concat(concat(concat(state, control), contacts), rows),
                      impulses),
               params),
        [&](const X& x, X& y) {
          model.substep_manifolds(
              &x[0], &x[ns], &x[ns + nc], &x[ns + nc + nk],
              &x[ns + nc + nk + nr],
              np > 0 ? &x[ns + nc + nk + nr + ni] : nullptr, &y[0], &y[ns]);
        });
  } else if (model.local_anchors()) {
    // Metamorphysics' manifold model over the world (step_manifolds)
    const int nk = model.contacts_dim();
    const int ni = model.impulses_dim();
    const int nl = model.links_dim();
    const int np = model.params_dim();
    const std::vector<double> contacts = double_model.trace_contacts();
    const std::vector<double> impulses(ni, 0.);
    const std::vector<double> params = double_model.default_params();
    std::vector<KernelArray> inputs = {
        {"state", ns}, {"control", nc}, {"contacts", nk}, {"impulses", ni}};
    if (np > 0) inputs.push_back({"params", np});
    codegen.add_function(
        "step", inputs,
        {{"next_state", ns}, {"impulses_next", ni}, {"links", nl}},
        concat(concat(concat(concat(state, control), contacts), impulses),
               params),
        [&](const X& x, X& y) {
          model.step_manifolds(&x[0], &x[ns], &x[ns + nc], &x[ns + nc + nk],
                               np > 0 ? &x[ns + nc + nk + ni] : nullptr,
                               &y[0], &y[ns], &y[ns + ni]);
        });
  } else if (model.slots_mode()) {
    const int nk = model.contacts_dim();
    const int ni = model.impulses_dim();
    const int nl = model.links_dim();
    const int na = model.dof_axis_dim();
    const std::vector<double> contacts = double_model.trace_contacts();
    const std::vector<double> impulses(ni, 0.);
    codegen.add_function(
        "step",
        {{"state", ns}, {"control", nc}, {"contacts", nk}, {"impulses", ni}},
        {{"next_state", ns}, {"impulses_next", ni}, {"links", nl},
         {"dof_axis", na}},
        concat(concat(concat(state, control), contacts), impulses),
        [&](const X& x, X& y) {
          model.step_slots(&x[0], &x[ns], &x[ns + nc], &x[ns + nc + nk], &y[0],
                           &y[ns], &y[ns + ni], &y[ns + ni + nl]);
        });
  } else if (model.external_contacts()) {
    const int nf = model.factor_dim();
    const int na = model.dof_axis_dim();
    const int nl = model.links_dim();
    std::vector<double> velocity(nv);
    double_model.predict(state.data(), control.data(), velocity.data());
    codegen.add_function("predict", dynamics,
                         {{"velocity", nv}}, nominal,
                         [&](const X& x, X& y) {
                           model.set_inertia_params(x.data() + ns + nc);
                           model.predict(&x[0], &x[ns], &y[0]);
                         });
    codegen.add_function("articulation", dynamics,
                         {{"factor", nf}, {"dof_axis", na}},
                         nominal, [&](const X& x, X& y) {
                           model.set_inertia_params(x.data() + ns + nc);
                           model.articulation(&x[0], &x[ns], &y[0], &y[nf]);
                         });
    codegen.add_function("advance", {{"state", ns}, {"velocity", nv}},
                         {{"next_state", ns}, {"links", nl}},
                         concat(state, velocity), [&](const X& x, X& y) {
                           model.advance(&x[0], &x[ns], &y[0], &y[ns]);
                         });
  } else if (split) {
    const int nm = model.mlcp_dim();
    const int nj = model.jacobian_dim();
    const int nf = model.factor_dim();
    std::vector<double> velocity(nv), mlcp(nm), jacobian(nj), factor(nf),
        distance(model.num_contacts), lambda(m, 0.);
    double_model.contact(state.data(), control.data(), velocity.data(),
                         mlcp.data(), jacobian.data(), factor.data(),
                         distance.data());
    codegen.add_function(
        "contact", dynamics,
        {{"velocity", nv},
         {"mlcp", nm},
         {"jacobian", nj},
         {"factor", nf},
         {"contact_distance", model.num_contacts}},
        nominal, [&](const X& x, X& y) {
          model.set_inertia_params(x.data() + ns + nc);
          model.contact(&x[0], &x[ns], &y[0], &y[nv], &y[nv + nm],
                        &y[nv + nm + nj], &y[nv + nm + nj + nf]);
        });
    const int history = spec.contact.nesterov ? m + 1 : 0;
    codegen.add_loop_function(
        "pgs", {{"mlcp", nm}, {"lambda_init", m + history}}, {"lambda", m + history},
        "lambda_init", spec.contact.iterations, concat(mlcp, std::vector<double>(m + history, 0.)),
        [&](const X& x, X& y) {
          if (history) {
            model.nesterov_iteration(&x[0], &x[nm], &y[0]);
          } else {
            model.pgs_iteration(&x[0], &x[nm], &y[0]);
          }
        }, history);
    codegen.add_function(
        "integrate",
        {{"state", ns},
         {"velocity", nv},
         {"jacobian", nj},
         {"factor", nf},
         {"lambda", m}},
        {{"next_state", ns}},
        concat(concat(concat(concat(state, velocity), jacobian), factor),
               lambda),
        [&](const X& x, X& y) {
          model.integrate(&x[0], &x[ns], &x[ns + nv], &x[ns + nv + nj],
                          &x[ns + nv + nj + nf], &y[0]);
        });
  } else {
    codegen.add_function("step", dynamics,
                         {{"next_state", ns}}, nominal,
                         [&](const X& x, X& y) {
                           model.set_inertia_params(x.data() + ns + nc);
                           model.step(&x[0], &x[ns], &y[0]);
                         });
  }
  if (model.poses_dim() > 0) {
    // (a world without visual shapes has none)
    codegen.add_function("poses", {{"state", ns}},
                         {{"poses", model.poses_dim()}}, state,
                         [&](const X& x, X& y) { model.poses(&x[0], &y[0]); });
  }
  codegen.add_function("links", {{"state", ns}}, {{"links", model.links_dim()}},
                       state, [&](const X& x, X& y) {
                         model.links(&x[0], &y[0]);
                       });
  nlohmann::json layout = world_layout(double_model);
  codegen.set_metadata_json(layout.dump());
  codegen.write_runtime_sources(directory);
  return layout;
}

}  // namespace tds
