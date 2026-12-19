#pragma once

// The CUDA source of the Newton engine for one model: a preamble with the sizes and tables as compile-time constants
// (NW_STATIC_MODEL), then newton_kernel.h. python/tds_bake/coop/codegen.py writes the same preamble from Python.

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "newton_model.hpp"

namespace tds {
namespace newton {

namespace detail {

inline std::string f32(float x) {  // 9 significant digits: float32 round-trips
  char b[32];
  std::snprintf(b, sizeof(b), "%.8ef", double(x));
  return b;
}
template <typename T>
std::string array(const char* type, const char* space, const std::string& name, const std::vector<T>& v) {
  std::string s = std::string(space) + " " + type + " " + name + "[" + std::to_string(v.empty() ? 1 : v.size()) + "] = {";
  for (size_t i = 0; i < v.size(); ++i) {
    if (i) s += ", ";
    if constexpr (std::is_same<T, float>::value) s += f32(v[i]);
    else s += std::to_string(v[i]);
  }
  if (v.empty()) s += "0";
  return s + "};\n";
}

}  // namespace detail

// The text of newton_kernel.h: TDS_NEWTON_KERNEL (a file), else next to this header.
inline std::string kernel_header() {
  std::vector<std::string> paths;
  if (const char* env = std::getenv("TDS_NEWTON_KERNEL")) paths.push_back(env);
  std::string here = __FILE__;
  const size_t slash = here.find_last_of("/\\");
  paths.push_back((slash == std::string::npos ? std::string(".") : here.substr(0, slash)) + "/newton_kernel.h");
  for (const auto& p : paths) {
    std::ifstream f(p);
    if (!f) continue;
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
  }
  throw std::runtime_error("newton_kernel.h not found (set TDS_NEWTON_KERNEL), tried " + paths.back());
}

inline std::string cuda_source(const Tables& t, int worlds_per_block) {
  using detail::array;
  std::string s;
  auto def = [&](const char* k, const std::string& v) { s += std::string("#define ") + k + " " + v + "\n"; };
  def("NB", std::to_string(t.nb)); def("NV", std::to_string(t.nv)); def("NQ", std::to_string(t.nq));
  def("NU", std::to_string(std::max(t.nu, 1))); def("NUA", std::to_string(t.nu)); def("NL", std::to_string(t.nl));
  def("NC", std::to_string(t.nc)); def("NM", std::to_string(t.nm)); def("MAXD", std::to_string(t.maxd));
  def("MAXDEPTH", std::to_string(t.maxdepth)); def("MAXCON", std::to_string(t.maxcon)); def("WPB", std::to_string(worlds_per_block));
  def("IMPLICIT", std::to_string(t.implicit)); def("ITERATIONS", std::to_string(t.iterations));
  def("DT", detail::f32(t.dt)); def("TOLERANCE", detail::f32(t.tolerance)); def("IMPRATIO", detail::f32(t.impratio));
  const char* C = "__constant__";
  const char* D = "__device__ const";
  s += array("int", C, "C_madr", t.madr) + array("int", C, "C_ddepth", t.ddepth) + array("int", C, "C_fpadr", t.fpadr) +
       array("int", C, "C_mcadr", t.mcadr);
  s += array("int", D, "T_fp", t.fp) + array("int", D, "T_cl", t.cl) + array("int", D, "T_mv", t.mv) +
       array("int", D, "T_mvadr", t.mvadr) + array("int", D, "T_mrow", t.mrow) + array("int", D, "T_mcol", t.mcol);
  s += array("int", D, "T_bparent", t.bparent) + array("int", D, "T_bdepth", t.bdepth) + array("int", D, "T_jtype", t.jtype) +
       array("int", D, "T_bqadr", t.bqadr) + array("int", D, "T_bdadr", t.bdadr) + array("int", D, "T_blast", t.blast) +
       array("int", D, "T_chadr", t.chadr) + array("int", D, "T_ch", t.ch) + array("unsigned", D, "T_bmask", t.bmask);
  s += array("float", D, "T_bpos", t.bpos) + array("float", D, "T_bquat", t.bquat) + array("float", D, "T_jaxis", t.jaxis) +
       array("float", D, "T_jpos", t.jpos) + array("float", D, "T_bmass", t.bmass) + array("float", D, "T_bipos", t.bipos) +
       array("float", D, "T_binert", t.binert);
  s += array("int", D, "T_dbody", t.dbody) + array("int", D, "T_dchain", t.dchain) + array("int", D, "T_dact", t.dact) +
       array("float", D, "T_darm", t.darm) + array("float", D, "T_ddamp", t.ddamp) + array("float", D, "T_dinvw", t.dinvw);
  s += array("int", D, "T_aqpos", t.aqpos) + array("float", D, "T_again", t.again) + array("float", D, "T_agear", t.agear) +
       array("float", D, "T_abias", t.abias) + array("float", D, "T_actrl", t.actrl) + array("float", D, "T_afrc", t.afrc);
  s += array("int", D, "T_lqpos", t.lqpos) + array("int", D, "T_ldof", t.ldof) + array("float", D, "T_lrange", t.lrange) +
       array("float", D, "T_lmargin", t.lmargin) + array("float", D, "T_lsolref", t.lsolref) + array("float", D, "T_lsolimp", t.lsolimp);
  s += array("int", D, "T_cbody", t.cbody) + array("int", D, "T_ckind", t.ckind) + array("float", D, "T_cpos", t.cpos) +
       array("float", D, "T_crad", t.crad) + array("float", D, "T_caxis", t.caxis) + array("float", D, "T_cinvw", t.cinvw) +
       array("float", D, "T_cfric", t.cfric) + array("float", D, "T_cmargin", t.cmargin) + array("float", D, "T_cgap", t.cgap) +
       array("float", D, "T_csolref", t.csolref) + array("float", D, "T_csolimp", t.csolimp);
  s += array("float", D, "T_plane", t.plane) + array("float", D, "T_grav", t.grav);
  s += "#define NW_STATIC_MODEL 1\n";
  return s + kernel_header();
}

}  // namespace newton
}  // namespace tds
