#pragma once

// The Newton engine's kernel (newton_kernel.h) compiled for the CPU (and WebAssembly): one lane per world, the model
// in a run-time nw_model (newton_model.hpp: view). Its declarations live in tds::newton::kernel; the short macro names
// the shared source uses (NV, DT, T_fp, ...) are removed again below, so that including this collides with nothing.

#include <math.h>

namespace tds {
namespace newton {
namespace kernel {
#include "newton_kernel.h"
}  // namespace kernel
}  // namespace newton
}  // namespace tds

#undef CAP_MAXCON
#undef CAP_MAXD
#undef CAP_MAXROW
#undef CAP_NB
#undef CAP_NL
#undef CAP_NM
#undef CAP_NQ
#undef CAP_NU
#undef CAP_NV
#undef C_ddepth
#undef C_fpadr
#undef C_madr
#undef C_mcadr
#undef DT
#undef DUMMY_FP
#undef IMPLICIT
#undef IMPRATIO
#undef ITERATIONS
#undef MAXCON
#undef MAXD
#undef MAXDEPTH
#undef MAXIMP
#undef MAXROW
#undef MINIMP
#undef MINVAL
#undef NB
#undef NC
#undef NL
#undef NM
#undef NQ
#undef NUA
#undef NV
#undef TOLERANCE
#undef T_abias
#undef T_actrl
#undef T_afrc
#undef T_again
#undef T_agear
#undef T_aqpos
#undef T_bdadr
#undef T_bdepth
#undef T_binert
#undef T_bipos
#undef T_blast
#undef T_bmask
#undef T_bmass
#undef T_bparent
#undef T_bpos
#undef T_bqadr
#undef T_bquat
#undef T_caxis
#undef T_cbody
#undef T_cfric
#undef T_cgap
#undef T_ch
#undef T_chadr
#undef T_cinvw
#undef T_ckind
#undef T_cl
#undef T_cmargin
#undef T_cpos
#undef T_crad
#undef T_csolimp
#undef T_csolref
#undef T_dact
#undef T_darm
#undef T_dbody
#undef T_dchain
#undef T_ddamp
#undef T_dinvw
#undef T_fp
#undef T_grav
#undef T_jaxis
#undef T_jpos
#undef T_jtype
#undef T_ldof
#undef T_lmargin
#undef T_lqpos
#undef T_lrange
#undef T_lsolimp
#undef T_lsolref
#undef T_mcol
#undef T_mrow
#undef T_mv
#undef T_mvadr
#undef T_plane
