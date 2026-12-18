#ifndef TINY_PATH_TRACER_METAL_SHARED_H
#define TINY_PATH_TRACER_METAL_SHARED_H

// The types that TinyPathTracer's Metal host code (tiny_path_tracer.mm) passes
// to its MSL 3.2 kernels (tiny_path_tracer_metal.h, compiled at run time with
// Metal). TINY_PT_METAL_SHARED defines them here for C++ (with 64-bit GPU
// addresses as uint64_t) and keeps their MSL text in tiny_pt_metal_shared_source
// (with `device` pointer qualifiers) so host and device share identical layouts.
//
// Only plain C++/MSL inside TINY_PT_METAL_SHARED: no comments and no
// preprocessor directives inside the macro body.

#include <cstdint>

#define PT_DEV(T) uint64_t
#define PT_CDEV(T) uint64_t
#define PT_ULONG uint64_t

#define TINY_PT_METAL_SHARED(...) \
  __VA_ARGS__                     \
  static const char* const tiny_pt_metal_shared_source = #__VA_ARGS__;

TINY_PT_METAL_SHARED(

struct PtShape {
  int kind;
  int vertex_offset;
  int tri_offset;
  int num_tris;
  int node_offset;
  int texture;
  int material;
  float param;
  float emission[3];
  int alpha_test;
  float coat;
  float coat_fuzz;
  float coat_grazing;
  int normal_texture, roughness_texture;
  float normal_scale, roughness;
  int tangent_offset, film_offset, film_size;
  float anisotropy, tangent_cos, tangent_sin;
  float absorption[3];
  int single_sided_emission;
};

struct PtTexture {
  int offset;
  int width;
  int height;
  int filter;
};

struct PtScene {
  PT_CDEV(float) vertices;
  PT_CDEV(float) inst_pos;
  PT_CDEV(float) inst_orn;
  PT_CDEV(float) inst_color;
  PT_CDEV(float) inst_scale;
  PT_CDEV(float) prev_pos;
  PT_CDEV(float) prev_orn;
  PT_CDEV(float) prev_scale;
  PT_CDEV(int) inst_shape;
  PT_CDEV(PtShape) shapes;
  PT_CDEV(int) tri_vertices;
  PT_CDEV(int) blas_child;
  PT_CDEV(float) blas_box;
  PT_CDEV(int) blas_prim;
  PT_CDEV(float) blas_node;
  PT_CDEV(int) tlas_child;
  PT_CDEV(float) tlas_box;
  PT_CDEV(int) tlas_prim;
  PT_CDEV(unsigned int) texels;
  PT_CDEV(PtTexture) textures;
  PT_CDEV(float) srgb_lut;
  PT_CDEV(float) environments;
  PT_CDEV(float) surface_data;
  PT_CDEV(float) tri_lights;
  PT_CDEV(float) tri_light_cdf;
  int num_instances;
  int tlas_leaves;
  float eps_abs;
  float eps_rel;
  int tri_light_count;
  int pad;
  PT_CDEV(unsigned int) tile_mask;
};

struct PtLights {
  float up[3];
  float sky_zenith[3];
  float sky_horizon[3];
  float sky_ground[3];
  PtTexture environment;
  float env_rotation;
  float env_scale;
  int sun_on;
  float sun_dir[3];
  float sun_cos;
  float sun_radiance[3];
  float sun_disk[3];
  int lamp_on;
  float lamp_q[3];
  float lamp_u[3];
  float lamp_v[3];
  float lamp_n[3];
  float lamp_area;
  float lamp_emit[3];
  int lamp_seen;
  int lamp_sphere;
  float lamp_radius;
  int bg_on;
  float bg[12];
};

struct PtLook {
  PtLights lights;
  float exposure;
  int tonemap;
  float contrast;
  float saturation;
};

struct PtCamera {
  float eye[3];
  float u[3];
  float v[3];
  float w[3];
  float d;
  float corner[3];
};

struct PtFrame {
  int width;
  int height;
  int frame_idx;
  int cam_moved;
  float jitter_x;
  float jitter_y;
  int tonemap;
  float exposure;
  float contrast;
  float saturation;
  float proj_m10;
  float proj_m14;
  int write_depth;
  float clamp_indirect;
  PtCamera cam;
  PtCamera prev;
  int shade_y0;
  int shade_y1;
  int tile_y0;
  int tile_y1;
  int sharc_tile;
  int taa;
  float taa_blend;
  float taa_clamp;
  float taau_sharpness;
  float taau_floor;
  float history_frames;
  float spec_history_frames;
  float history_clamp;
  int moving_history;
  int spec_bounces;
  int coat_samples;
  int view;
  int converge_delay;
  int still_reset;
  int vp_tiles;
  int vp_tile;
  int vp_cache;
  int vp_x0;
  int vp_y0;
  int vp_w;
  int vp_h;
  int vp_cx0;
  int vp_cy0;
  int vp_cx1;
  int vp_cy1;
  int vp_hist;
  int pv_x0;
  int pv_y0;
  int pv_w;
  int pv_h;
  int pv_cx0;
  int pv_cy0;
  int pv_cx1;
  int pv_cy1;
};

struct PtReservoir {
  float light_u;
  float light_v;
  float w_sum;
  float W;
  float M;
  float target_pdf;
  int light;
};

struct PtBuffers {
  PT_DEV(float) g_pos;
  PT_DEV(float) g_norm;
  PT_DEV(float) g_albedo;
  PT_DEV(float) g_depth;
  PT_DEV(int) g_inst;
  PT_DEV(int) g_mat;
  PT_CDEV(float) prev_g_pos;
  PT_CDEV(float) prev_g_norm;
  PT_CDEV(int) prev_g_inst;
  PT_DEV(PtReservoir) res_init;
  PT_CDEV(PtReservoir) res_prev;
  PT_DEV(PtReservoir) res_out;
  PT_CDEV(PtReservoir) res_final;
  PT_DEV(float) curr_diff;
  PT_DEV(float) curr_spec;
  PT_CDEV(float) prev_hist_diff;
  PT_CDEV(float) prev_hist_spec;
  PT_CDEV(float) prev_hist_mom;
  PT_CDEV(float) prev_hist_len;
  PT_DEV(float) hist_diff;
  PT_DEV(float) hist_spec;
  PT_DEV(float) hist_mom;
  PT_DEV(float) hist_len;
  PT_DEV(float) var;
  PT_CDEV(float) prev_hist_albedo;
  PT_DEV(float) hist_albedo;
  PT_DEV(unsigned int) sharc_keys;
  PT_DEV(float) sharc_rad;
  PT_DEV(float) sharc_hist;
  PT_DEV(float) sharc_accum;
  PT_DEV(int) sharc_cnt;
  PT_DEV(float) sharc_samples;
  PT_DEV(float) shade_packed;
  PT_DEV(float) shade_packed_spec;
  PT_DEV(float) g_coat;
  PT_DEV(PT_ULONG) still;
  PT_CDEV(int) tile_of;
  PT_CDEV(PtCamera) tile_cam;
  PT_CDEV(PtCamera) tile_prev;
  PT_CDEV(int) tile_info;
  PT_CDEV(float) tile_proj;
  PT_CDEV(unsigned int) tile_vis;
  int tile_words;
  int tile_pad;
  PT_CDEV(float) moving_boxes;
  PT_CDEV(int) moving_count;
  PT_CDEV(PtLook) tile_looks;
  PT_CDEV(float) tile_light_cdf;
};

struct PtHashWordsArgs {
  PT_CDEV(unsigned int) words;
  PT_DEV(unsigned int) out;
  PT_ULONG n;
};

struct PtAtrousArgs {
  PT_CDEV(float) in_diff;
  PT_CDEV(float) in_var;
  PT_DEV(float) out_diff;
  PT_DEV(float) out_var;
  int step;
  int pad;
};

struct PtAtrousSpecArgs {
  PT_CDEV(float) in_spec;
  PT_DEV(float) out_spec;
  int step;
  int pad;
};

struct PtColorArgs {
  PT_CDEV(float) final_diff;
  PT_CDEV(float) final_spec;
  PT_DEV(float) color;
  int current_albedo;
  int pad;
};

struct PtTaaArgs {
  PT_CDEV(float) color;
  PT_CDEV(float) prev;
  PT_DEV(float) out;
  int ow;
  int oh;
};

struct PtConvergeArgs {
  PT_CDEV(float) taa;
  PT_DEV(float) mean;
  int count;
  int pad;
};

struct PtCompositeArgs {
  PT_CDEV(float) color;
  PT_DEV(unsigned int) out_rgba;
  PT_DEV(float) out_depth;
  PT_CDEV(float) diff;
  PT_CDEV(float) spec;
  int ow;
  int oh;
};

struct PtTriBoxesArgs {
  PT_CDEV(float) vertices;
  PT_CDEV(int) tri_vertices;
  PT_DEV(float) boxes;
  int first;
  int n;
};

struct PtBlasLeafArgs {
  PT_CDEV(float) vertices;
  PT_CDEV(int) tri_vertices;
  PT_CDEV(int) leaves;
  PT_CDEV(int) prim;
  PT_DEV(float) box;
  PT_DEV(float) packed;
  int count;
  int pad;
};

struct PtMovingArgs {
  PT_CDEV(float) boxes;
  PT_DEV(float) out;
  PT_DEV(int) count;
};

struct PtTriLightsArgs {
  PT_CDEV(int) ids;
  PT_DEV(float) out;
  int count;
  int pad;
};

struct PtCdfArgs {
  PT_CDEV(float) lights;
  PT_CDEV(unsigned int) vis;
  PT_DEV(float) cdf;
  int count;
  int words;
};

struct PtCentroidArgs {
  PT_CDEV(float) boxes;
  PT_DEV(unsigned int) bounds;
  int n;
  int pad;
};

struct PtMortonArgs {
  PT_CDEV(float) boxes;
  PT_CDEV(unsigned int) bounds;
  PT_DEV(unsigned int) keys;
  PT_DEV(unsigned int) vals;
  int n;
  int pad;
};

struct PtRsHistArgs {
  PT_CDEV(unsigned int) keys;
  PT_DEV(unsigned int) hist;
  int n;
  int shift;
};

struct PtRsScanArgs {
  PT_DEV(unsigned int) data;
  int count;
  int pad;
};

struct PtRsScatterArgs {
  PT_CDEV(unsigned int) keys_in;
  PT_CDEV(unsigned int) vals_in;
  PT_DEV(unsigned int) keys_out;
  PT_DEV(unsigned int) vals_out;
  PT_CDEV(unsigned int) hist;
  int n;
  int shift;
};

struct PtKarrasArgs {
  PT_CDEV(unsigned int) keys;
  PT_DEV(int) child;
  PT_DEV(int) parent;
  int n;
  int base;
};

struct PtLeavesArgs {
  PT_CDEV(unsigned int) vals;
  PT_CDEV(float) prim_boxes;
  PT_DEV(int) prim;
  PT_DEV(float) box;
  int n;
  int base;
  int prim_offset;
  int pad;
};

struct PtRefitArgs {
  PT_CDEV(int) leaves;
  PT_CDEV(int) parent;
  PT_CDEV(int) child;
  PT_DEV(float) box;
  PT_DEV(int) flags;
  PT_DEV(float) packed;
  int first_leaf;
  int count;
};

)

#undef PT_DEV
#undef PT_CDEV
#undef PT_ULONG

#endif  // TINY_PATH_TRACER_METAL_SHARED_H
