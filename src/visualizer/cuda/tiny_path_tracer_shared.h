#ifndef TINY_PATH_TRACER_SHARED_H
#define TINY_PATH_TRACER_SHARED_H

// The types that TinyPathTracer's host code (tiny_path_tracer.cpp) passes to
// its CUDA kernels (tiny_path_tracer_cuda.h, compiled at run time with NVRTC)
// as kernel parameters. TINY_PT_SHARED defines them here and keeps their text
// in tiny_pt_shared_source, which goes in front of the kernels' source, so that
// the host and the device see the same layouts. Only plain C++ inside: no
// comments (the stringified text loses line breaks) and no preprocessor lines.

#define TINY_PT_SHARED(...) \
  __VA_ARGS__               \
  static const char* const tiny_pt_shared_source = #__VA_ARGS__;

TINY_PT_SHARED(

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
  // a glossy coat on a Lambertian surface (set_shape_coat): its reflectance
  // facing it (Schlick's F0; 0: none) and the fuzz of its reflections
  float coat;
  float coat_fuzz;
  float coat_grazing;  // its reflectance at grazing angles (Schlick's F90)
  int normal_texture, roughness_texture;
  float normal_scale, roughness;  // negative roughness selects the original materials
  int tangent_offset, film_offset, film_size;  // offsets in surface_data, in floats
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
  const float* vertices;
  const float* inst_pos;
  const float* inst_orn;
  const float* inst_color;
  const float* inst_scale;
  const float* prev_pos;
  const float* prev_orn;
  const float* prev_scale;
  const int* inst_shape;
  const PtShape* shapes;
  const int* tri_vertices;
  const int* blas_child;
  const float* blas_box;
  const int* blas_prim;
  // per BLAS node, 16 floats: an internal node's children's boxes and ids,
  // a leaf's triangle (a, b - a, c - a and its index); one cache line a visit
  const float* blas_node;
  const int* tlas_child;
  const float* tlas_box;
  const int* tlas_prim;
  const unsigned int* texels;
  const PtTexture* textures;
  const float* srgb_lut;
  const float* environments;
  const float* surface_data;
  const float* tri_lights;
  const float* tri_light_cdf;
  int num_instances;
  int tlas_leaves;
  float eps_abs;
  float eps_rel;
  int tri_light_count;
  int pad;
  // tiled rendering: the instances the pixel's tile sees (a bit each), or
  // null: all of them
  const unsigned* tile_mask;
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
  int lamp_seen;  // the lamp shows in reflections (metal, glass, coats)
  int lamp_sphere;  // a sphere (centre lamp_q, radius lamp_radius), not a parallelogram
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
  // the rows this GPU shades (with two GPUs, each its part), and the rows of
  // SHARC tiles whose cache paths it traces (all of them, on each GPU)
  int shade_y0;
  int shade_y1;
  int tile_y0;
  int tile_y1;
  // the SHARC tiles' size: one cache path a tile, about kSharcPaths a frame
  int sharc_tile;
  // TinyPathTracer's settings (see tiny_path_tracer.h)
  int taa;
  float taa_blend;       // the share of a new frame in TAA's history, when still
  float taa_clamp;       // TAA's clamp: mean +- this many sigmas of the 3x3 neighbourhood
  float taau_sharpness;  // temporal upscaling's Gaussian, in output pixels
  float taau_floor;      // temporal upscaling: the least of a new frame's share
  float history_frames;       // the denoiser's diffuse history, at most
  float spec_history_frames;  // its specular history, at most (still camera)
  float history_clamp;        // the denoiser's history kept within this many sigmas of the neighbourhood (0: not)
  int moving_history;         // the denoiser's history near moving instances, at most (0: as anywhere)
  int spec_bounces;      // metal and glass: bounces, at most
  int coat_samples;      // glossy coats (set_shape_coat): reflection rays a pixel, a frame
  int view;              // TINY_PT_VIEW_*: the image, or one of the buffers
  // averaging while nothing moves: the frames still before it starts (-1: off),
  // and whether something changed this frame (the camera, the settings)
  int converge_delay;
  int still_reset;
  // Tiled rendering (render_tiled): vp_tiles tiles, each with a camera and a
  // rectangle of the image (b.tile_*); in a kernel, the pixel's tile (or -1),
  // its rectangle (x0, y0, w, h: pixels, top down, maybe partly off the image)
  // and the part of it in the image (cx0, cy0 .. cx1, cy1, exclusive), and the
  // radiance cache's cells it uses (vp_cache: -1, the shared ones; else its
  // own, for a tile that sees only some instances). Without tiles: the image.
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
  int vp_hist;  // whether the tile's last frame is history (it was traced last frame)
  // where the tile was last frame (rectangle and part in the image, as vp_*),
  // which history is read from: a tile keeps its history while it moves or
  // changes size on the image (zooming the tiles), since its camera sees the
  // same view. Without tiles: the image.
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
  int light;  // the emissive triangle (tri_lights' index), or -1 (the lamp)
};

struct PtBuffers {
  float* g_pos;
  float* g_norm;
  float* g_albedo;
  float* g_depth;
  int* g_inst;
  int* g_mat;
  const float* prev_g_pos;
  const float* prev_g_norm;
  const int* prev_g_inst;
  PtReservoir* res_init;
  const PtReservoir* res_prev;
  PtReservoir* res_out;
  const PtReservoir* res_final;
  float* curr_diff;
  float* curr_spec;
  const float* prev_hist_diff;
  const float* prev_hist_spec;
  const float* prev_hist_mom;
  const float* prev_hist_len;
  float* hist_diff;
  float* hist_spec;
  float* hist_mom;
  float* hist_len;
  float* var;
  const float* prev_hist_albedo;
  float* hist_albedo;
  unsigned long long* sharc_keys;
  float* sharc_rad;
  float* sharc_hist;
  float* sharc_accum;
  int* sharc_cnt;
  // the cache paths' vertices, 4 a SHARC tile, 3 float4 each: position and
  // distance, normal and whether the vertex is one, radiance
  float* sharc_samples;
  // with two GPUs, where the second's shading goes: a pixel's diffuse or
  // specular light (it has one of them), which the first GPU puts back in
  // curr_diff or curr_spec by its material
  float* shade_packed;
  float* shade_packed_spec;
  // the reflectance of a thin pane in front of the pixel's surface (0: none)
  float* g_coat;
  // what moves: this frame's hashes of the vertices and of the instances, last
  // frame's, and the frames since anything changed (pt_still)
  unsigned long long* still;
  // tiled rendering: each pixel's tile (-1: none); each tile's camera, last
  // frame's, its rectangles (24 ints: x0, y0, w, h, cx0, cy0, cx1, cy1, whether
  // it sees all instances, whether it has history, its id, whether its camera
  // moved, last frame's x0 .. cy1, the frames it has been still: its camera and
  // its place, its light set (-1: the frame's), whether it is frozen (not
  // traced: its last image kept), 1 unused), its projection's
  // entries 10 and 14, and the instances it sees (tile_words words of bits a
  // tile)
  const int* tile_of;
  const PtCamera* tile_cam;
  const PtCamera* tile_prev;
  const int* tile_info;
  const float* tile_proj;
  const unsigned* tile_vis;
  int tile_words;
  int tile_pad;
  // the regions of the instances that moved this frame (pt_moving: 7 floats
  // each, a box and the instance's slot), and how many
  const float* moving_boxes;
  const int* moving_count;
  // tiled rendering, scenes of their own: the light sets (TinyPathTracer::
  // store_lights: lights, exposure and tonemapping) the tiles take theirs from,
  // or null; and for each tile that sees only some instances, the running sum
  // of the powers of the emitters it sees (tri_light_count floats a tile), or
  // null
  const PtLook* tile_looks;
  const float* tile_light_cdf;
};

)

#endif  // TINY_PATH_TRACER_SHARED_H
