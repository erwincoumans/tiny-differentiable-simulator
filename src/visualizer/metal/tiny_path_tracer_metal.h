#ifndef TINY_PATH_TRACER_METAL_H
#define TINY_PATH_TRACER_METAL_H

// Metal Shading Language (MSL 3.2) kernels for TinyPathTracer, ported 1:1 from
// src/visualizer/cuda/tiny_path_tracer_cuda.h. Compiled at run time by Metal
// (no offline `xcrun metal` or full Xcode required).
//
// tiny_path_tracer.mm prepends the MSL preamble + tiny_pt_metal_shared_source
// (from tiny_path_tracer_shared.h) in front of these pieces.

static const char* const tiny_path_tracer_metal_preamble = R"TINYPT(
#include <metal_stdlib>
using namespace metal;

#define PT_DEV(T) device T*
#define PT_CDEV(T) device const T*
#define PT_ULONG ulong
)TINYPT";

static const char* const tiny_path_tracer_metal_sources[] = {
// ---------------------------------------------------------------------------
// Basics: vectors, quaternions, instance transforms, random numbers, color
// ---------------------------------------------------------------------------
R"TINYPT(
#define PT_PI 3.14159265358979323846f
#define PT_INF as_type<float>(0x7f800000u)
#define MAT_LAMBERTIAN 0
#define MAT_METAL 1
#define MAT_DIELECTRIC 2
#define MAT_EMISSIVE 3
#define KIND_MESH 0
#define KIND_SPHERE 1
#define SHARC_TABLE_SIZE (1 << 20)
#define SHARC_MASK (SHARC_TABLE_SIZE - 1)
#define SHARC_CELL_PER_DISTANCE 0.02f
#define SHARC_STALE_FRAMES 128.f
#define TONEMAP_ACES 1
#define TONEMAP_REINHARD 2
#define PT_STACK 64
#define PT_MAX_MOVING 1024

struct V3 { float x, y, z; };
inline V3 v3(float x, float y, float z) { V3 r; r.x = x; r.y = y; r.z = z; return r; }
inline V3 v3(float s) { return v3(s, s, s); }
inline V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
inline V3 operator-(V3 a) { return v3(-a.x, -a.y, -a.z); }
inline V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
inline V3 operator*(float s, V3 a) { return v3(a.x * s, a.y * s, a.z * s); }
inline V3 operator/(V3 a, float s) { return v3(a.x / s, a.y / s, a.z / s); }
inline V3 mul(V3 a, V3 b) { return v3(a.x * b.x, a.y * b.y, a.z * b.z); }
inline V3 div(V3 a, V3 b) { return v3(a.x / b.x, a.y / b.y, a.z / b.z); }
inline float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 vcross(V3 a, V3 b) {
  return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
inline float vlength(V3 a) { return sqrt(vdot(a, a)); }
inline V3 vnormalize(V3 a) {
  const float l = vlength(a);
  return l > 0.f ? a / l : v3(0.f);
}
inline V3 vabs(V3 a) { return v3(fabs(a.x), fabs(a.y), fabs(a.z)); }
inline V3 lerp3(V3 a, V3 b, float t) { return a * (1.f - t) + b * t; }
inline float maxc(V3 a) { return fmax(fmax(a.x, a.y), a.z); }

inline V3 ld3(device const float* p) { return v3(p[0], p[1], p[2]); }
inline V3 ld3(thread const float* p) { return v3(p[0], p[1], p[2]); }
inline V3 ld3(constant float* p) { return v3(p[0], p[1], p[2]); }

inline V3 ld4(device const float* p, int i) {
  const float4 f = reinterpret_cast<device const float4*>(p)[i];
  return v3(f.x, f.y, f.z);
}
inline void st4(device float* p, int i, V3 v) {
  reinterpret_cast<device float4*>(p)[i] = float4(v.x, v.y, v.z, 0.f);
}

struct Q { float x, y, z, w; };
inline Q ldq(device const float* p, int i) {
  const float4 f = reinterpret_cast<device const float4*>(p)[i];
  Q q;
  const float l = sqrt(f.x * f.x + f.y * f.y + f.z * f.z + f.w * f.w);
  if (!(l > 1e-12f)) { q.x = 0.f; q.y = 0.f; q.z = 0.f; q.w = 1.f; return q; }
  q.x = f.x / l; q.y = f.y / l; q.z = f.z / l; q.w = f.w / l;
  return q;
}
inline V3 qrot(Q q, V3 v) {
  const V3 u = v3(q.x, q.y, q.z);
  return u * (2.f * vdot(u, v)) + v * (q.w * q.w - vdot(u, u)) + vcross(u, v) * (2.f * q.w);
}
inline V3 qrot_inv(Q q, V3 v) {
  q.x = -q.x; q.y = -q.y; q.z = -q.z;
  return qrot(q, v);
}

struct Xf { V3 p; Q q; V3 s; };
inline float safe_scale(float s) {
  return fabs(s) < 1e-12f ? (s < 0.f ? -1e-12f : 1e-12f) : s;
}
inline Xf load_xf(device const float* pos, device const float* orn, device const float* scale, int i) {
  Xf x;
  x.p = ld4(pos, i);
  x.q = ldq(orn, i);
  const V3 s = ld4(scale, i);
  x.s = v3(safe_scale(s.x), safe_scale(s.y), safe_scale(s.z));
  return x;
}
inline V3 xf_to_local(thread const Xf& x, V3 p) { return div(qrot_inv(x.q, p - x.p), x.s); }
inline V3 xf_dir_to_local(thread const Xf& x, V3 d) { return div(qrot_inv(x.q, d), x.s); }
inline V3 xf_from_local(thread const Xf& x, V3 l) { return qrot(x.q, mul(l, x.s)) + x.p; }
inline V3 xf_normal_from_local(thread const Xf& x, V3 n) { return vnormalize(qrot(x.q, div(n, x.s))); }
inline V3 xf_normal_to_local(thread const Xf& x, V3 n) { return mul(qrot_inv(x.q, n), x.s); }

inline uint rand_pcg(uint state) {
  const uint b = state * 747796405u + 2891336453u;
  const uint c = ((b >> ((b >> 28u) + 4u)) ^ b) * 277803737u;
  return (c >> 22u) ^ c;
}
inline uint rand_init(int seed, int offset) {
  return rand_pcg(uint(seed) + rand_pcg(uint(offset)));
}
inline float randf(thread uint& state) {
  state = rand_pcg(state);
  return (state >> 8) * (1.0f / 16777216.0f);
}
inline void r2(uint n, uint o1, uint o2, thread float& u1, thread float& u2) {
  u1 = ((o1 + n * 3242174889u) >> 8) * (1.0f / 16777216.0f);
  u2 = ((o2 + n * 2447445414u) >> 8) * (1.0f / 16777216.0f);
}

inline float luminance(V3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

inline float ign(float x, float y) {
  const float f = 0.06711056f * x + 0.00583715f * y;
  const float g = 52.9829189f * (f - floor(f));
  return g - floor(g);
}
inline float noise_step(int k) {
  const int primes[16] = {2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53};
  const float r = sqrt(float(primes[k & 15])) + 0.31830988618f * float(k >> 4);
  return r - floor(r);
}
inline void pixel_noise(int px, int py, int frame, int dim, thread float& a, thread float& b) {
  const float t = float(frame & 255);
  a = ign(float(px + 37 * dim), float(py + 17 * dim)) + noise_step(2 * dim) * t;
  b = ign(float(px + 59 * dim + 23), float(py + 101 * dim + 7)) + noise_step(2 * dim + 1) * t;
  a -= floor(a);
  b -= floor(b);
}
inline void white_noise(int px, int py, int frame, int dim, thread float& a, thread float& b) {
  uint h = uint(px) * 73856093u ^ uint(py) * 19349663u ^ uint(frame) * 83492791u ^
           uint(dim) * 2654435761u;
  h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
  a = (h >> 8) * (1.f / 16777216.f);
  h ^= 0x9e3779b9u; h *= 0x85ebca6bu; h ^= h >> 13; h *= 0xc2b2ae35u; h ^= h >> 16;
  b = (h >> 8) * (1.f / 16777216.f);
}
inline float srgb_to_linear(float c) {
  return c <= 0.04045f ? c / 12.92f : pow((c + 0.055f) / 1.055f, 2.4f);
}
inline float linear_to_srgb(float c) {
  c = fmin(fmax(c, 0.f), 1.f);
  return c <= 0.0031308f ? 12.92f * c : 1.055f * pow(c, 1.f / 2.4f) - 0.055f;
}
inline uint srgb_byte(float s) { return uint(fmin(fmax(s * 255.f + 0.5f, 0.f), 255.f)); }
inline float aces(float x) {
  return fmin(fmax((x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f), 0.f), 1.f);
}

inline void make_onb(V3 n, thread V3& t, thread V3& b) {
  const V3 a = fabs(n.x) < 0.9f ? v3(1.f, 0.f, 0.f) : v3(0.f, 1.f, 0.f);
  t = vnormalize(vcross(n, a));
  b = vcross(n, t);
}
inline V3 sample_cosine_hemisphere(thread uint& rng, V3 n) {
  const float r1 = randf(rng), r2 = randf(rng);
  const float phi = 2.f * PT_PI * r1, sr2 = sqrt(r2), z = sqrt(fmax(0.f, 1.f - r2));
  V3 t, b;
  make_onb(n, t, b);
  return vnormalize(t * (cos(phi) * sr2) + b * (sin(phi) * sr2) + n * z);
}
inline V3 cosine_hemisphere(float r1, float r2, V3 n) {
  const float phi = 2.f * PT_PI * r1, sr2 = sqrt(r2), z = sqrt(fmax(0.f, 1.f - r2));
  V3 t, b;
  make_onb(n, t, b);
  return vnormalize(t * (cos(phi) * sr2) + b * (sin(phi) * sr2) + n * z);
}
inline V3 cone(float r1, float r2, V3 axis, float cos_max) {
  const float c = 1.f - r1 * (1.f - cos_max);
  const float s = sqrt(fmax(0.f, 1.f - c * c)), phi = 2.f * PT_PI * r2;
  V3 t, b;
  make_onb(axis, t, b);
  return vnormalize(t * (cos(phi) * s) + b * (sin(phi) * s) + axis * c);
}
inline V3 sample_cone(thread uint& rng, V3 axis, float cos_max) {
  const float c = 1.f - randf(rng) * (1.f - cos_max);
  const float s = sqrt(fmax(0.f, 1.f - c * c)), phi = 2.f * PT_PI * randf(rng);
  V3 t, b;
  make_onb(axis, t, b);
  return vnormalize(t * (cos(phi) * s) + b * (sin(phi) * s) + axis * c);
}
inline V3 random_unit_vec(thread uint& rng) {
  const float z = 1.f - 2.f * randf(rng);
  const float r = sqrt(fmax(0.f, 1.f - z * z)), phi = 2.f * PT_PI * randf(rng);
  return v3(r * cos(phi), r * sin(phi), z);
}
inline float offset_eps(thread const PtScene& s, V3 p) {
  return s.eps_abs + s.eps_rel * maxc(vabs(p));
}
)TINYPT",

// ---------------------------------------------------------------------------
// Rays: boxes, triangles, unit spheres, the two BVH levels, textures, surfaces
// ---------------------------------------------------------------------------
R"TINYPT(
inline bool ray_box(device const float* b, V3 o, V3 inv, float tmax, thread float& tnear) {
  const float t0x = ((inv.x >= 0.f ? b[0] : b[3]) - o.x) * inv.x;
  const float t1x = ((inv.x >= 0.f ? b[3] : b[0]) - o.x) * inv.x;
  const float t0y = ((inv.y >= 0.f ? b[1] : b[4]) - o.y) * inv.y;
  const float t1y = ((inv.y >= 0.f ? b[4] : b[1]) - o.y) * inv.y;
  const float t0z = ((inv.z >= 0.f ? b[2] : b[5]) - o.z) * inv.z;
  const float t1z = ((inv.z >= 0.f ? b[5] : b[2]) - o.z) * inv.z;
  const float tn = fmax(fmax(t0x, t0y), fmax(t0z, 0.f));
  const float tf = fmin(fmin(t1x, t1y), fmin(t1z, tmax));
  tnear = tn;
  return tn <= tf;
}

inline bool ray_box6(float lx, float ly, float lz, float hx, float hy, float hz, V3 o, V3 inv,
                     float tmax, thread float& tnear) {
  const float t0x = ((inv.x >= 0.f ? lx : hx) - o.x) * inv.x;
  const float t1x = ((inv.x >= 0.f ? hx : lx) - o.x) * inv.x;
  const float t0y = ((inv.y >= 0.f ? ly : hy) - o.y) * inv.y;
  const float t1y = ((inv.y >= 0.f ? hy : ly) - o.y) * inv.y;
  const float t0z = ((inv.z >= 0.f ? lz : hz) - o.z) * inv.z;
  const float t1z = ((inv.z >= 0.f ? hz : lz) - o.z) * inv.z;
  const float tn = fmax(fmax(t0x, t0y), fmax(t0z, 0.f));
  const float tf = fmin(fmin(t1x, t1y), fmin(t1z, tmax));
  tnear = tn;
  return tn <= tf;
}

inline bool ray_triangle_edges(V3 o, V3 d, V3 a, V3 e1, V3 e2, float tmax,
                               thread float& t, thread float& u, thread float& v) {
  const V3 p = vcross(d, e2);
  const float det = vdot(e1, p);
  if (det == 0.f) return false;
  const float inv = 1.f / det;
  const V3 tv = o - a;
  u = vdot(tv, p) * inv;
  if (u < 0.f || u > 1.f) return false;
  const V3 q = vcross(tv, e1);
  v = vdot(d, q) * inv;
  if (v < 0.f || u + v > 1.f) return false;
  t = vdot(e2, q) * inv;
  return t > 0.f && t < tmax;
}

inline bool ray_unit_sphere(V3 o, V3 d, float tmax, thread float& t) {
  const float a = vdot(d, d), b = vdot(o, d), c = vdot(o, o) - 0.25f;
  const float disc = b * b - a * c;
  if (!(disc >= 0.f) || a <= 0.f) return false;
  const float sq = sqrt(disc);
  t = (-b - sq) / a;
  if (t <= 0.f) t = (-b + sq) / a;
  return t > 0.f && t < tmax;
}

struct Hit { float t; int inst; int prim; float b1, b2; };

inline void tri_points(thread const PtScene& s, int tri, thread V3& a, thread V3& b, thread V3& c) {
  device const int* tv = s.tri_vertices + 3 * tri;
  a = ld3(s.vertices + 9 * tv[0]);
  b = ld3(s.vertices + 9 * tv[1]);
  c = ld3(s.vertices + 9 * tv[2]);
}

inline int wrap_index(int i, int n) {
  const int r = i % n;
  return r < 0 ? r + n : r;
}

inline bool opaque_at(thread const PtScene& s, int tex, int tri, float u, float v) {
  device const int* tv = s.tri_vertices + 3 * tri;
  device const float* a = s.vertices + 9 * tv[0];
  device const float* b = s.vertices + 9 * tv[1];
  device const float* c = s.vertices + 9 * tv[2];
  const float w0 = 1.f - u - v;
  float tu = a[7] * w0 + b[7] * u + c[7] * v, tv_ = a[8] * w0 + b[8] * u + c[8] * v;
  const PtTexture t = s.textures[tex];
  if (t.width <= 0 || t.height <= 0) return true;
  if (!(fabs(tu) < 1e6f)) tu = 0.f;
  if (!(fabs(tv_) < 1e6f)) tv_ = 0.f;
  const int x = wrap_index(int(floor(tu * t.width)), t.width);
  const int y = wrap_index(int(floor(tv_ * t.height)), t.height);
  return (s.texels[t.offset + y * t.width + x] >> 24) >= 128u;
}

template <bool any>
inline bool blas_trace(thread const PtScene& s, device const PtShape& sh, V3 o, V3 d, thread Hit& hit, int inst) {
  const int n = sh.num_tris;
  if (n <= 0) return false;
  const V3 inv = v3(1.f / d.x, 1.f / d.y, 1.f / d.z);
  const int first_leaf = sh.node_offset + n - 1;
  device const float4* packed = reinterpret_cast<device const float4*>(s.blas_node);
  int stack[PT_STACK];
  float stack_t[PT_STACK];
  int sp = 0;
  int node = sh.node_offset;
  float tn;
  if (!ray_box(s.blas_box + 6 * node, o, inv, hit.t, tn)) return false;
  for (;;) {
    if (node >= first_leaf) {
      const float4 q0 = packed[4 * node], q1 = packed[4 * node + 1];
      const float4 q2 = packed[4 * node + 2];
      const int tri = as_type<int>(q2.y);
      float t, u, v;
      if (ray_triangle_edges(o, d, v3(q0.x, q0.y, q0.z), v3(q0.w, q1.x, q1.y), v3(q1.z, q1.w, q2.x), hit.t, t, u,
                             v) &&
          (!sh.alpha_test || opaque_at(s, sh.texture, tri, u, v))) {
        hit.t = t; hit.inst = inst; hit.prim = tri; hit.b1 = u; hit.b2 = v;
        if (any) return true;
      }
    } else {
      const float4 q0 = packed[4 * node], q1 = packed[4 * node + 1];
      const float4 q2 = packed[4 * node + 2], q3 = packed[4 * node + 3];
      int c0 = as_type<int>(q3.x), c1 = as_type<int>(q3.y);
      float t0, t1;
      const bool h0 = ray_box6(q0.x, q0.y, q0.z, q0.w, q1.x, q1.y, o, inv, hit.t, t0);
      const bool h1 = ray_box6(q1.z, q1.w, q2.x, q2.y, q2.z, q2.w, o, inv, hit.t, t1);
      if (h0 && h1) {
        if (t1 < t0) { const int ci = c0; c0 = c1; c1 = ci; const float tt = t0; t0 = t1; t1 = tt; }
        if (sp < PT_STACK) { stack[sp] = c1; stack_t[sp] = t1; ++sp; }
        node = c0;
        continue;
      }
      if (h0) { node = c0; continue; }
      if (h1) { node = c1; continue; }
    }
    bool found = false;
    while (sp > 0) {
      --sp;
      if (stack_t[sp] <= hit.t) { node = stack[sp]; found = true; break; }
    }
    if (!found) return false;
  }
}

template <bool any>
inline bool instance_trace(thread const PtScene& s, int slot, V3 ro, V3 rd, thread Hit& hit) {
  const int shape = s.inst_shape[slot];
  if (shape < 0) return false;
  device const PtShape& sh = s.shapes[shape];
  if (any && (sh.material == MAT_EMISSIVE || (sh.material == MAT_DIELECTRIC && sh.param <= 1.0001f))) return false;
  const Xf x = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, slot);
  const V3 o = xf_to_local(x, ro), d = xf_dir_to_local(x, rd);
  if (sh.kind == KIND_SPHERE) {
    float t;
    if (ray_unit_sphere(o, d, hit.t, t)) {
      hit.t = t; hit.inst = slot; hit.prim = -1; hit.b1 = 0.f; hit.b2 = 0.f;
      return true;
    }
    return false;
  }
  return blas_trace<any>(s, sh, o, d, hit, slot);
}

inline bool instance_visible(thread const PtScene& s, int slot) {
  return !s.tile_mask || ((s.tile_mask[slot >> 5] >> (slot & 31)) & 1u) != 0u;
}

template <bool any>
inline bool tlas_trace(thread const PtScene& s, V3 ro, V3 rd, thread Hit& hit) {
  const int n = s.tlas_leaves;
  if (n <= 0) return false;
  const V3 inv = v3(1.f / rd.x, 1.f / rd.y, 1.f / rd.z);
  const int first_leaf = n - 1;
  int stack[PT_STACK];
  float stack_t[PT_STACK];
  int sp = 0;
  int node = 0;
  float tn;
  if (!ray_box(s.tlas_box, ro, inv, hit.t, tn)) return false;
  for (;;) {
    if (node >= first_leaf) {
      const int slot = s.tlas_prim[node];
      if (instance_visible(s, slot) && instance_trace<any>(s, slot, ro, rd, hit) && any) return true;
    } else {
      int c0 = s.tlas_child[2 * node], c1 = s.tlas_child[2 * node + 1];
      float t0, t1;
      const bool h0 = ray_box(s.tlas_box + 6 * c0, ro, inv, hit.t, t0);
      const bool h1 = ray_box(s.tlas_box + 6 * c1, ro, inv, hit.t, t1);
      if (h0 && h1) {
        if (t1 < t0) { const int ci = c0; c0 = c1; c1 = ci; const float tt = t0; t0 = t1; t1 = tt; }
        if (sp < PT_STACK) { stack[sp] = c1; stack_t[sp] = t1; ++sp; }
        node = c0;
        continue;
      }
      if (h0) { node = c0; continue; }
      if (h1) { node = c1; continue; }
    }
    bool found = false;
    while (sp > 0) {
      --sp;
      if (stack_t[sp] <= hit.t) { node = stack[sp]; found = true; break; }
    }
    if (!found) return false;
  }
}

inline Hit trace_closest(thread const PtScene& s, V3 ro, V3 rd) {
  Hit hit;
  hit.t = 1e30f; hit.inst = -1; hit.prim = -1; hit.b1 = 0.f; hit.b2 = 0.f;
  tlas_trace<false>(s, ro, rd, hit);
  return hit;
}

inline bool trace_shadow(thread const PtScene& s, V3 ro, V3 rd, float max_dist) {
  Hit hit;
  hit.t = max_dist; hit.inst = -1; hit.prim = -1; hit.b1 = 0.f; hit.b2 = 0.f;
  return tlas_trace<true>(s, ro, rd, hit);
}

template <bool linear>
inline V3 texel(thread const PtScene& s, thread const PtTexture& t, int x, int y) {
  const uint c = s.texels[t.offset + y * t.width + x];
  if (linear) return v3(float(c & 255u), float((c >> 8) & 255u), float((c >> 16) & 255u)) * (1.f / 255.f);
  return v3(s.srgb_lut[c & 255u], s.srgb_lut[(c >> 8) & 255u], s.srgb_lut[(c >> 16) & 255u]);
}

template <bool linear = false>
inline V3 sample_texture(thread const PtScene& s, int tex, float u, float v) {
  const PtTexture t = s.textures[tex];
  if (t.width <= 0 || t.height <= 0) return v3(1.f);
  if (!(fabs(u) < 1e6f)) u = 0.f;
  if (!(fabs(v) < 1e6f)) v = 0.f;
  float x = u * t.width, y = v * t.height;
  if (t.filter == 0) {
    return texel<linear>(s, t, wrap_index(int(floor(x)), t.width), wrap_index(int(floor(y)), t.height));
  }
  x -= 0.5f;
  y -= 0.5f;
  const float fx0 = floor(x), fy0 = floor(y);
  const float fx = x - fx0, fy = y - fy0;
  const int x0 = wrap_index(int(fx0), t.width), x1 = wrap_index(int(fx0) + 1, t.width);
  const int y0 = wrap_index(int(fy0), t.height), y1 = wrap_index(int(fy0) + 1, t.height);
  return lerp3(lerp3(texel<linear>(s, t, x0, y0), texel<linear>(s, t, x1, y0), fx),
               lerp3(texel<linear>(s, t, x0, y1), texel<linear>(s, t, x1, y1), fx), fy);
}

struct Surf { V3 p, ng, ns, albedo; int mat; float param; V3 emission, tangent; float roughness; };

inline V3 map_normal(thread const PtScene& s, device const PtShape& sh, thread const Hit& h,
                     thread const Xf& x, float u, float v, thread V3& n) {
  device const int* tv = s.tri_vertices + 3 * h.prim;
  device const float* t = s.surface_data + sh.tangent_offset;
  device const float* a = t + 4 * (tv[0] - sh.vertex_offset);
  device const float* b = t + 4 * (tv[1] - sh.vertex_offset);
  device const float* c = t + 4 * (tv[2] - sh.vertex_offset);
  const V3 local = ld3(a) * (1.f - h.b1 - h.b2) + ld3(b) * h.b1 + ld3(c) * h.b2;
  const V3 world = qrot(x.q, mul(local, x.s));
  const V3 T = vnormalize(world - n * vdot(n, world));
  if (vdot(T, T) < 0.5f) return v3(0.f);
  const V3 B = vcross(n, T) * copysign(1.f, a[3] * x.s.x * x.s.y * x.s.z);
  if (sh.normal_texture >= 0) {
    const V3 m = sample_texture<true>(s, sh.normal_texture, u, v) * 2.f - v3(1.f);
    n = vnormalize((T * m.x + B * m.y) * sh.normal_scale + n * fmax(m.z, 1e-5f));
  }
  const V3 axis = T * sh.tangent_cos + B * sh.tangent_sin;
  return vnormalize(axis - n * vdot(n, axis));
}

inline Surf surface(thread const PtScene& s, V3 ro, V3 rd, thread const Hit& h) {
  Surf r;
  r.p = ro + rd * h.t;
  device const PtShape& sh = s.shapes[s.inst_shape[h.inst]];
  const Xf x = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, h.inst);
  float u = 0.5f, v = 0.5f;
  if (h.prim < 0) {
    const V3 l = xf_to_local(x, r.p);
    r.ng = xf_normal_from_local(x, l);
    r.ns = r.ng;
    if (sh.texture >= 0) {
      const V3 dl = vnormalize(l);
      v = 0.5f + asin(fmin(fmax(dl.y, -1.f), 1.f)) / PT_PI;
      u = atan2(dl.z, -dl.x) / (2.f * PT_PI);
      if (u < 0.f) u += 1.f;
    }
  } else {
    device const int* tv = s.tri_vertices + 3 * h.prim;
    device const float* a = s.vertices + 9 * tv[0];
    device const float* b = s.vertices + 9 * tv[1];
    device const float* c = s.vertices + 9 * tv[2];
    const V3 pa = ld3(a), pb = ld3(b), pc = ld3(c);
    r.ng = xf_normal_from_local(x, vcross(pb - pa, pc - pa));
    const float w0 = 1.f - h.b1 - h.b2;
    const V3 nl = ld3(a + 4) * w0 + ld3(b + 4) * h.b1 + ld3(c + 4) * h.b2;
    r.ns = vdot(nl, nl) > 1e-20f ? xf_normal_from_local(x, nl) : r.ng;
    u = a[7] * w0 + b[7] * h.b1 + c[7] * h.b2;
    v = a[8] * w0 + b[8] * h.b1 + c[8] * h.b2;
  }
  r.tangent = v3(0.f);
  if (h.prim >= 0 && sh.tangent_offset >= 0) r.tangent = map_normal(s, sh, h, x, u, v, r.ns);
  r.roughness = sh.roughness;
  if (sh.roughness_texture >= 0)
    r.roughness *= sample_texture<true>(s, sh.roughness_texture, u, v).y;
  const float4 col = reinterpret_cast<device const float4*>(s.inst_color)[h.inst];
  r.albedo = v3(srgb_to_linear(col.x), srgb_to_linear(col.y), srgb_to_linear(col.z));
  if (sh.texture >= 0) r.albedo = mul(r.albedo, sample_texture(s, sh.texture, u, v));
  r.mat = sh.material;
  r.param = sh.param;
  r.emission = sh.single_sided_emission && vdot(rd, r.ng) >= 0.f ? v3(0.f) : ld3(sh.emission);
  return r;
}

inline void face_forward(thread const Surf& sf, V3 rd, thread V3& ng, thread V3& ns) {
  ng = vdot(rd, sf.ng) < 0.f ? sf.ng : -sf.ng;
  ns = vdot(sf.ns, ng) >= 0.f ? sf.ns : -sf.ns;
}

inline float pack_axis(V3 v) {
  const int x = int(v.x * 511.f + 512.f), y = int(v.y * 511.f + 512.f), z = int(v.z * 511.f + 512.f);
  return as_type<float>(x | (y << 10) | (z << 20));
}
inline V3 unpack_axis(float p) {
  const int bits = as_type<int>(p);
  return vnormalize(v3(float(bits & 1023), float((bits >> 10) & 1023), float(bits >> 20)) - v3(512.f));
}
inline V3 geometric_normal(thread const PtBuffers& b, int i, V3 n) {
  const float p = b.g_norm[4 * i + 3];
  return as_type<int>(p) ? unpack_axis(p) : n;
}
inline float surface_fuzz(thread const PtBuffers& b, int i, float fallback) {
  const float r = b.g_pos[4 * i + 3];
  return r >= 0.f ? 2.f * r * r : fallback;
}

inline V3 transmission(device const PtShape& sh, float distance) {
  const V3 a = ld3(sh.absorption);
  return v3(exp(-distance * a.x), exp(-distance * a.y), exp(-distance * a.z));
}

inline V3 sample_ggx(thread const PtScene& s, device const PtShape& sh, V3 rd, V3 n, V3 T,
                     float roughness, thread V3& weight, thread uint& rng) {
  T = T - n * vdot(n, T);
  if (vdot(T, T) < 1e-6f) T = vcross(n, fabs(n.x) < 0.9f ? v3(1, 0, 0) : v3(0, 1, 0));
  T = vnormalize(T);
  const V3 B = vcross(n, T);
  const float ay = fmax(0.0001f, roughness * roughness);
  const float ax = ay + (1.f - ay) * sh.anisotropy * sh.anisotropy;
  const float nv = fmax(1e-6f, -vdot(n, rd));
  const V3 vs = v3(-ax * vdot(T, rd), -ay * vdot(B, rd), nv);
  const V3 v = vnormalize(vs);
  const V3 right = v.z < 0.99999f ? vnormalize(v3(-v.y, v.x, 0)) : v3(1, 0, 0);
  const float phi = 2.f * PT_PI * randf(rng), r = sqrt(randf(rng));
  const float x = r * cos(phi), blend = 0.5f * (1.f + v.z);
  const float y = blend * r * sin(phi) + (1.f - blend) * sqrt(fmax(0.f, 1.f - x * x));
  const V3 h = right * x + vcross(v, right) * y + v * sqrt(fmax(0.f, 1.f - x * x - y * y));
  const V3 m = vnormalize(T * (ax * h.x) + B * (ay * h.y) + n * fmax(h.z, 1e-6f));
  const float c = fmin(1.f, fmax(0.f, -vdot(m, rd)));
  const V3 od = rd + m * (2.f * c);
  const float nl = vdot(n, od);
  if (nl <= 0.f) { weight = v3(0.f); return od; }
  const float gv = vlength(vs) / nv;
  const float gl = vlength(v3(ax * vdot(T, od), ay * vdot(B, od), nl)) / nl;
  if (sh.film_size) {
    const float u = c * (sh.film_size - 1);
    const int j = int(u);
    device const float* lut = s.surface_data + sh.film_offset;
    weight = lerp3(ld3(lut + 3 * j), ld3(lut + 3 * min(j + 1, sh.film_size - 1)), u - j);
  } else {
    weight = lerp3(weight, v3(1.f), pow(1.f - c, 5.f));
  }
  weight = weight * ((1.f + gv) / (gv + gl));
  return od;
}

inline V3 metal_ray(thread const PtScene& s, thread const Hit& h, thread const Surf& sf, V3 rd, V3 n,
                    thread V3& throughput, thread uint& rng) {
  V3 weight = sf.albedo;
  V3 od;
  if (sf.roughness >= 0.f) {
    od = sample_ggx(s, s.shapes[s.inst_shape[h.inst]], rd, n, sf.tangent, sf.roughness, weight, rng);
  } else {
    od = vnormalize(rd - n * (2.f * vdot(rd, n)) + random_unit_vec(rng) * sf.param);
  }
  throughput = mul(throughput, weight);
  return od;
}
)TINYPT",

// ---------------------------------------------------------------------------
// Lights, reprojection, the radiance cache, glass
// ---------------------------------------------------------------------------
R"TINYPT(
inline V3 environment_radiance(thread const PtScene& s, thread const PtLights& L, V3 d) {
  const PtTexture t = L.environment;
  if (L.up[2] > 0.f) d = v3(d.x, d.z, -d.y);
  else if (L.up[0] > 0.f) d = v3(-d.y, d.x, d.z);
  const float u = 0.5f + atan2(-d.z, d.x) / (2.f * PT_PI) - L.env_rotation;
  const float v = acos(fmin(1.f, fmax(-1.f, d.y))) / PT_PI;
  const float x = (u - floor(u)) * t.width - 0.5f, y = v * t.height - 0.5f;
  const int ix = int(floor(x)), iy = int(floor(y));
  const int x0 = ix < 0 ? t.width - 1 : ix, x1 = ix + 1 == t.width ? 0 : ix + 1;
  device const float* map = s.environments + 3L * long(t.offset);
  device const float* a = map + 3L * long(max(iy, 0)) * t.width;
  device const float* b = map + 3L * long(min(iy + 1, t.height - 1)) * t.width;
  return lerp3(lerp3(ld3(a + 3 * x0), ld3(a + 3 * x1), x - ix),
               lerp3(ld3(b + 3 * x0), ld3(b + 3 * x1), x - ix), y - iy) * L.env_scale;
}

inline V3 sky_radiance(thread const PtScene& s, thread const PtLights& L, V3 d) {
  if (L.environment.width) return environment_radiance(s, L, d);
  const float c = vdot(d, ld3(L.up));
  if (c >= 0.f) {
    const float t = sqrt(c);
    return ld3(L.sky_horizon) * (1.f - t) + ld3(L.sky_zenith) * t;
  }
  const float t = fmin(-c * 4.f, 1.f);
  return ld3(L.sky_horizon) * (1.f - t) + ld3(L.sky_ground) * t;
}

inline V3 sky_with_sun(thread const PtScene& scene, thread const PtLights& L, V3 d) {
  V3 s = sky_radiance(scene, L, d);
  if (L.sun_on != 0 && vdot(d, ld3(L.sun_dir)) >= L.sun_cos) s = s + ld3(L.sun_disk);
  return s;
}

inline V3 eval_lamp_unoccluded(thread const PtLights& L, V3 pos, V3 normal, float lu, float lv,
                               thread V3& l_dir, thread float& dist) {
  if (L.lamp_sphere != 0) {
    const V3 to_c = ld3(L.lamp_q) - pos;
    const float d2 = vdot(to_c, to_c), r2 = L.lamp_radius * L.lamp_radius;
    if (L.lamp_on == 0 || d2 <= r2) return v3(0.f);
    const float d = sqrt(d2), sin2 = r2 / d2, cos_max = sqrt(fmax(0.f, 1.f - sin2));
    const float one_minus = sin2 / (1.f + cos_max);
    const float ct = 1.f - lu * one_minus, st = sqrt(fmax(0.f, 1.f - ct * ct)), phi = 2.f * PT_PI * lv;
    const V3 w = to_c / d;
    V3 t, b;
    make_onb(w, t, b);
    l_dir = vnormalize(t * (cos(phi) * st) + b * (sin(phi) * st) + w * ct);
    const float proj = vdot(to_c, l_dir);
    dist = fmax(proj - sqrt(fmax(r2 - (d2 - proj * proj), 0.f)), 0.f);
    const float cos_s = vdot(normal, l_dir);
    if (cos_s <= 0.f) return v3(0.f);
    return ld3(L.lamp_emit) * (cos_s * 2.f * one_minus);
  }
  const V3 lp = ld3(L.lamp_q) + ld3(L.lamp_u) * lu + ld3(L.lamp_v) * lv;
  const V3 to_l = lp - pos;
  const float dist2 = vdot(to_l, to_l);
  dist = sqrt(dist2);
  l_dir = to_l / fmax(dist, 1e-12f);
  const float cos_s = vdot(normal, l_dir), cos_l = -vdot(l_dir, ld3(L.lamp_n));
  if (L.lamp_on == 0 || cos_s <= 0.f || cos_l <= 0.f) return v3(0.f);
  const float geom = (cos_s * cos_l * L.lamp_area) / (PT_PI * fmax(dist2, 1e-12f));
  return ld3(L.lamp_emit) * geom;
}

inline bool lamp_seen_along(thread const PtLights& L, V3 ro, V3 rd, float tmax) {
  if (L.lamp_on == 0 || L.lamp_seen == 0) return false;
  if (L.lamp_sphere != 0) {
    const V3 oc = ro - ld3(L.lamp_q);
    const float b = vdot(oc, rd), c = vdot(oc, oc) - L.lamp_radius * L.lamp_radius, disc = b * b - c;
    if (disc < 0.f) return false;
    const float t = -b - sqrt(disc);
    return t > 0.f && t < tmax;
  }
  const V3 n = ld3(L.lamp_n);
  const float dn = vdot(rd, n);
  if (dn >= 0.f) return false;
  const V3 q = ld3(L.lamp_q);
  const float t = vdot(q - ro, n) / dn;
  if (t <= 0.f || t >= tmax) return false;
  const V3 p = ro + rd * t - q, u = ld3(L.lamp_u), v = ld3(L.lamp_v);
  const float uu = vdot(u, u), vv = vdot(v, v), uv = vdot(u, v), pu = vdot(p, u), pv = vdot(p, v);
  const float det = uu * vv - uv * uv;
  if (det <= 0.f) return false;
  const float a = (pu * vv - pv * uv) / det, c = (pv * uu - pu * uv) / det;
  return a >= 0.f && a <= 1.f && c >= 0.f && c <= 1.f;
}

inline bool tri_lights_sampled(thread const PtScene& s, thread const PtLights& L) {
  return s.tri_light_count > 0 && L.lamp_on == 0 && s.tri_light_cdf[s.tri_light_count - 1] > 0.f;
}

inline bool sample_tri_light(thread const PtScene& s, thread const PtLights& L, float u0, float u1, float u2,
                             V3 pos, V3 n, thread V3& l_dir, thread float& dist, thread V3& contrib) {
  const int count = s.tri_light_count;
  if (count <= 0 || L.lamp_on != 0) return false;
  const float total = s.tri_light_cdf[count - 1];
  if (!(total > 0.f)) return false;
  const float x = u0 * total;
  int lo = 0, hi = count - 1;
  while (lo < hi) {
    const int mid = (lo + hi) >> 1;
    if (s.tri_light_cdf[mid] > x) hi = mid; else lo = mid + 1;
  }
  device const float* t = s.tri_lights + 16 * lo;
  if (!(t[13] > 0.f) || !instance_visible(s, int(t[14]))) return false;
  const float su = sqrt(u1);
  const V3 e1 = ld3(t + 3), e2 = ld3(t + 6);
  const V3 p = ld3(t) + e1 * (su * (1.f - u2)) + e2 * (su * u2);
  const V3 to = p - pos;
  const float d2 = vdot(to, to);
  dist = sqrt(d2);
  l_dir = to / fmax(dist, 1e-12f);
  const float facing = -vdot(vnormalize(vcross(e1, e2)), l_dir);
  const float cos_s = vdot(n, l_dir), cos_l = t[15] ? facing : fabs(facing);
  if (cos_s <= 0.f || cos_l <= 0.f) return false;
  const V3 emit = ld3(t + 9);
  contrib = emit * (cos_s * cos_l * total / (PT_PI * fmax(d2, 1e-12f) * fmax(luminance(emit), 1e-12f)));
  return true;
}

inline V3 light_sample_f(thread const PtScene& s, thread const PtLights& L, int light, float u, float v,
                         V3 pos, V3 n, thread V3& l_dir, thread float& dist) {
  if (L.lamp_on != 0) return eval_lamp_unoccluded(L, pos, n, u, v, l_dir, dist);
  if (light < 0 || light >= s.tri_light_count) return v3(0.f);
  device const float* t = s.tri_lights + 16 * light;
  if (!instance_visible(s, int(t[14]))) return v3(0.f);
  const float su = sqrt(u);
  const V3 e1 = ld3(t + 3), e2 = ld3(t + 6);
  const V3 p = ld3(t) + e1 * (su * (1.f - v)) + e2 * (su * v);
  const V3 to = p - pos;
  const float d2 = vdot(to, to);
  dist = sqrt(d2);
  l_dir = to / fmax(dist, 1e-12f);
  const float facing = -vdot(vnormalize(vcross(e1, e2)), l_dir);
  const float cos_s = vdot(n, l_dir), cos_l = t[15] ? facing : fabs(facing);
  if (cos_s <= 0.f || cos_l <= 0.f) return v3(0.f);
  return ld3(t + 9) * (cos_s * cos_l * t[12] / (PT_PI * fmax(d2, 1e-12f)));
}

inline float tri_light_pick_pdf(thread const PtScene& s, int light) {
  const float total = s.tri_light_cdf[s.tri_light_count - 1];
  return total > 0.f ? s.tri_lights[16 * light + 13] / total : 0.f;
}

inline int pick_tri_light(thread const PtScene& s, float u0) {
  const int count = s.tri_light_count;
  const float x = u0 * s.tri_light_cdf[count - 1];
  int lo = 0, hi = count - 1;
  while (lo < hi) {
    const int mid = (lo + hi) >> 1;
    if (s.tri_light_cdf[mid] > x) hi = mid; else lo = mid + 1;
  }
  return lo;
}

inline V3 sun_or_emitter(thread const PtScene& s, thread const PtLights& L, V3 pos, V3 n, V3 sd,
                         float u0, float u1, float u2, float pick) {
  V3 l_dir, ce;
  float d;
  const bool emitter = sample_tri_light(s, L, u0, u1, u2, pos, n, l_dir, d, ce);
  const float cos_s = vdot(n, sd);
  const V3 cs = cos_s > 0.f ? ld3(L.sun_radiance) * cos_s : v3(0.f);
  const float ws = luminance(cs), we = emitter ? luminance(ce) : 0.f;
  if (!(ws + we > 0.f)) return v3(0.f);
  if (pick * (ws + we) < ws) {
    return trace_shadow(s, pos, sd, 1e30f) ? v3(0.f) : cs * ((ws + we) / ws);
  }
  return trace_shadow(s, pos, l_dir, d * 0.999f) ? v3(0.f) : ce * ((ws + we) / we);
}

inline V3 direct_light(thread const PtScene& s, thread const PtLights& L, V3 pos, V3 n, thread uint& rng) {
  V3 out = v3(0.f);
  if (L.lamp_on != 0) {
    const float lu = randf(rng), lv = randf(rng);
    V3 l_dir;
    float l_dist;
    const V3 irr = eval_lamp_unoccluded(L, pos, n, lu, lv, l_dir, l_dist);
    if (luminance(irr) > 0.f && !trace_shadow(s, pos, l_dir, l_dist)) out = out + irr;
  }
  if (tri_lights_sampled(s, L) && L.sun_on != 0) {
    const float u0 = randf(rng), u1 = randf(rng), u2 = randf(rng);
    const V3 sd = sample_cone(rng, ld3(L.sun_dir), L.sun_cos);
    return out + sun_or_emitter(s, L, pos, n, sd, u0, u1, u2, randf(rng));
  }
  if (tri_lights_sampled(s, L)) {
    const float u0 = randf(rng), u1 = randf(rng), u2 = randf(rng);
    V3 l_dir, c;
    float d;
    if (sample_tri_light(s, L, u0, u1, u2, pos, n, l_dir, d, c) && !trace_shadow(s, pos, l_dir, d * 0.999f)) {
      out = out + c;
    }
  }
  if (L.sun_on != 0) {
    const V3 d = sample_cone(rng, ld3(L.sun_dir), L.sun_cos);
    const float c = vdot(n, d);
    if (c > 0.f && !trace_shadow(s, pos, d, 1e30f)) out = out + ld3(L.sun_radiance) * c;
  }
  return out;
}

inline bool reproject(thread const PtScene& s, thread const PtFrame& f, thread const PtBuffers& b,
                      int inst, V3 pos, V3 n, thread int& rx, thread int& ry) {
  if (inst < 0 || f.vp_hist == 0) return false;
  const Xf cur = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, inst);
  const Xf prev = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, inst);
  const V3 p_prev = xf_from_local(prev, xf_to_local(cur, pos));
  const V3 n_prev = xf_normal_from_local(prev, xf_normal_to_local(cur, n));
  const V3 rel = p_prev - ld3(f.prev.eye);
  const float z = vdot(rel, ld3(f.prev.w));
  if (z <= 0.f) return false;
  const float uf = vdot(rel, ld3(f.prev.u)) * (f.prev.d / z) + f.pv_x0 + f.pv_w * 0.5f;
  const float vf = f.pv_y0 + f.pv_h * 0.5f - vdot(rel, ld3(f.prev.v)) * (f.prev.d / z);
  if (!(uf >= f.pv_cx0 && vf >= f.pv_cy0 && uf < float(f.pv_cx1) && vf < float(f.pv_cy1))) return false;
  const int cx = int(floor(uf)), cy = int(floor(vf));
  const int dx[5] = {0, 1, -1, 0, 0}, dy[5] = {0, 0, 0, 1, -1};
  for (int k = 0; k < 5; ++k) {
    const int x = cx + dx[k], y = cy + dy[k];
    if (x < f.pv_cx0 || x >= f.pv_cx1 || y < f.pv_cy0 || y >= f.pv_cy1) continue;
    const int j = y * f.width + x;
    if (b.prev_g_inst[j] != inst) continue;
    if (vdot(n_prev, ld4(b.prev_g_norm, j)) < 0.90f) continue;
    if (vlength(p_prev - ld4(b.prev_g_pos, j)) > 0.025f * z) continue;
    rx = x;
    ry = y;
    return true;
  }
  return false;
}

inline int sharc_level(float dist) {
  return min(max(int(floor(log2(fmax(dist, 1e-12f) * SHARC_CELL_PER_DISTANCE))), -60), 60);
}

inline ulong sharc_hash_key(V3 pos, V3 normal, float dist, int tile) {
  const int level = sharc_level(dist);
  const float cell = exp2(float(level));
  const long ix = long(floor(pos.x / cell));
  const long iy = long(floor(pos.y / cell));
  const long iz = long(floor(pos.z / cell));
  const float ax = fabs(normal.x), ay = fabs(normal.y), az = fabs(normal.z);
  long nbin;
  if (ax >= ay && ax >= az) nbin = normal.x >= 0.f ? 0 : 1;
  else if (ay >= ax && ay >= az) nbin = normal.y >= 0.f ? 2 : 3;
  else nbin = normal.z >= 0.f ? 4 : 5;
  ulong key = (ulong(ix & 0xFFFF)) | (ulong(iy & 0xFFFF) << 16) |
              (ulong(iz & 0xFFFF) << 32) | (ulong(nbin + 1) << 48) |
              (ulong(level + 64) << 51);
  if (tile >= 0) key ^= ulong(tile + 1) * 0x9E3779B97F4A7C15ul;
  return key ? key : 1ul;
}

// 20-bit slot index + 32-bit non-zero hash tag (52 bits total entropy, lock-free 32-bit CAS)
inline void sharc_slot_and_tag(ulong key, thread int& base, thread uint& tag) {
  ulong h = key;
  h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ul;
  h = (h ^ (h >> 27)) * 0x94D049BB133111EBul;
  h = h ^ (h >> 31);
  base = int(h & ulong(SHARC_MASK));
  tag = uint(h >> 32);
  if (tag == 0u) tag = 1u;
}

inline bool sharc_query(V3 pos, V3 normal, float dist, int tile, thread const PtBuffers& b, thread V3& out) {
  const ulong key = sharc_hash_key(pos, normal, dist, tile);
  int base;
  uint tag;
  sharc_slot_and_tag(key, base, tag);
  for (int probe = 0; probe < 4; ++probe) {
    const int idx = (base + probe) & SHARC_MASK;
    if (b.sharc_keys[idx] == tag) { out = ld4(b.sharc_rad, idx); return true; }
  }
  return false;
}

inline bool sharc_query_jittered(V3 pos, V3 normal, float dist, int tile, thread uint& rng,
                                 thread const PtBuffers& b, thread V3& out) {
  const float cell = exp2(float(sharc_level(dist)));
  V3 t, bt;
  make_onb(normal, t, bt);
  const float j1 = (randf(rng) - 0.5f) * cell, j2 = (randf(rng) - 0.5f) * cell;
  if (sharc_query(pos + t * j1 + bt * j2, normal, dist, tile, b, out)) return true;
  return sharc_query(pos, normal, dist, tile, b, out);
}

inline void sharc_insert(V3 pos, V3 normal, float dist, int tile, V3 rad, thread const PtBuffers& b) {
  const ulong key = sharc_hash_key(pos, normal, dist, tile);
  int base;
  uint tag;
  sharc_slot_and_tag(key, base, tag);
  device atomic_uint* keys_a = reinterpret_cast<device atomic_uint*>(b.sharc_keys);
  int slot = -1;
  for (int probe = 0; probe < 4 && slot < 0; ++probe) {
    const int idx = (base + probe) & SHARC_MASK;
    if (atomic_load_explicit(keys_a + idx, memory_order_relaxed) == tag) slot = idx;
  }
  for (int probe = 0; probe < 4 && slot < 0; ++probe) {
    const int idx = (base + probe) & SHARC_MASK;
    uint expected = 0u;
    while (expected == 0u) {
      if (atomic_compare_exchange_weak_explicit(keys_a + idx, &expected, tag,
                                                memory_order_relaxed, memory_order_relaxed)) {
        slot = idx;
        break;
      }
    }
    if (expected == tag) slot = idx;
  }
  if (slot < 0) return;
  device atomic<float>* accum_a = reinterpret_cast<device atomic<float>*>(b.sharc_accum);
  atomic_fetch_add_explicit(accum_a + 4 * slot + 0, rad.x, memory_order_relaxed);
  atomic_fetch_add_explicit(accum_a + 4 * slot + 1, rad.y, memory_order_relaxed);
  atomic_fetch_add_explicit(accum_a + 4 * slot + 2, rad.z, memory_order_relaxed);
  atomic_fetch_add_explicit(reinterpret_cast<device atomic_int*>(b.sharc_cnt) + slot, 1, memory_order_relaxed);
}

inline V3 refract_or_reflect(thread uint& rng, V3 ray_dir, V3 raw_n, float ior, thread V3& nudge) {
  const bool front = vdot(ray_dir, raw_n) < 0.f;
  const V3 hn = front ? raw_n : -raw_n;
  const float eta = front ? 1.f / ior : ior;
  const float cos_t = fmin(vdot(-ray_dir, hn), 1.f);
  const float sin_t = sqrt(fmax(0.f, 1.f - cos_t * cos_t));
  float r0 = (1.f - eta) / (1.f + eta);
  r0 = r0 * r0;
  const float schlick = r0 + (1.f - r0) * pow(1.f - cos_t, 5.f);
  V3 od;
  if (eta * sin_t > 1.f || randf(rng) < schlick) {
    od = ray_dir - hn * (2.f * vdot(ray_dir, hn));
  } else {
    const V3 rp = (ray_dir + hn * cos_t) * eta;
    const V3 ra = hn * (-sqrt(fmax(0.f, 1.f - vdot(rp, rp))));
    od = vnormalize(rp + ra);
  }
  nudge = vdot(od, hn) >= 0.f ? hn : -hn;
  return od;
}

inline V3 camera_ray(thread const PtCamera& c, float x, float y) {
  return vnormalize(ld3(c.corner) + ld3(c.u) * x - ld3(c.v) * y);
}

inline void tile_view(thread const PtBuffers& b, int t, thread PtFrame& f, thread PtScene& s,
                      thread PtLights* L) {
  f.vp_tile = t;
  if (t < 0) {
    s.tlas_leaves = 0;
    f.vp_cache = -1;
    f.vp_hist = 0;
    return;
  }
  device const int* in = b.tile_info + 24 * t;
  f.cam = b.tile_cam[t];
  f.prev = b.tile_prev[t];
  f.vp_x0 = in[0]; f.vp_y0 = in[1]; f.vp_w = in[2]; f.vp_h = in[3];
  f.vp_cx0 = in[4]; f.vp_cy0 = in[5]; f.vp_cx1 = in[6]; f.vp_cy1 = in[7];
  const bool all = in[8] != 0;
  f.vp_hist = in[9];
  f.vp_cache = all ? -1 : in[10];
  f.pv_x0 = in[12]; f.pv_y0 = in[13]; f.pv_w = in[14]; f.pv_h = in[15];
  f.pv_cx0 = in[16]; f.pv_cy0 = in[17]; f.pv_cx1 = in[18]; f.pv_cy1 = in[19];
  f.cam_moved = in[11];
  f.proj_m10 = b.tile_proj[2 * t];
  f.proj_m14 = b.tile_proj[2 * t + 1];
  s.tile_mask = all ? nullptr : b.tile_vis + ulong(t) * ulong(b.tile_words);
  if (!all && b.tile_light_cdf) s.tri_light_cdf = b.tile_light_cdf + ulong(t) * ulong(s.tri_light_count);
  const int set = in[21];
  if (set >= 0 && b.tile_looks) {
    const PtLook look = b.tile_looks[set];
    f.exposure = look.exposure;
    f.tonemap = look.tonemap;
    f.contrast = look.contrast;
    f.saturation = look.saturation;
    if (L) *L = look.lights;
  }
}

inline bool pixel_frozen(thread const PtFrame& f, thread const PtBuffers& b, int i) {
  if (f.vp_tiles <= 0) return false;
  const int t = b.tile_of[i];
  return t >= 0 && b.tile_info[24 * t + 22] != 0;
}

#define PT_TILED(i, call_tiled, call)            \
  if (f.vp_tiles > 0) {                          \
    if (pixel_frozen(f, b, i)) return;           \
    PtFrame ft = f;                              \
    PtScene st = s;                              \
    tile_view(b, b.tile_of[i], ft, st, nullptr); \
    call_tiled;                                  \
  } else {                                       \
    call;                                        \
  }
#define PT_TILED_LIT(i, call_tiled, call)        \
  if (f.vp_tiles > 0) {                          \
    if (pixel_frozen(f, b, i)) return;           \
    PtFrame ft = f;                              \
    PtScene st = s;                              \
    PtLights Lt = L;                             \
    tile_view(b, b.tile_of[i], ft, st, &Lt);     \
    call_tiled;                                  \
  } else {                                       \
    call;                                        \
  }
)TINYPT",

// ---------------------------------------------------------------------------
// Passes 1-3: G-buffer, radiance cache, ReSTIR DI
// ---------------------------------------------------------------------------
R"TINYPT(
inline V3 camera_miss(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                      V3 rd, float x, float y) {
  if (L.bg_on == 0) return sky_with_sun(s, L, rd);
  const float u = fmin(fmax(x / f.vp_w, 0.f), 1.f), v = fmin(fmax(y / f.vp_h, 0.f), 1.f);
  return lerp3(lerp3(ld3(L.bg), ld3(L.bg + 3), u), lerp3(ld3(L.bg + 6), ld3(L.bg + 9), u), v);
}

inline bool thin_pane(thread const Surf& sf) { return sf.mat == MAT_DIELECTRIC && sf.param <= 1.0001f; }

inline void gbuffer_body(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                         thread const PtBuffers& b, int i) {
  const int px = i % f.width, py = i / f.width;
  if (f.vp_tiles > 0 && f.vp_tile < 0) {
    st4(b.g_pos, i, v3(0.f));
    st4(b.g_norm, i, v3(0.f));
    st4(b.g_albedo, i, v3(0.f));
    b.g_depth[i] = -1.f;
    b.g_inst[i] = -1;
    b.g_mat[i] = -1;
    b.g_coat[i] = 0.f;
    return;
  }
  const V3 eye = ld3(f.cam.eye);
  const float jx = px - f.vp_x0 + f.jitter_x, jy = py - f.vp_y0 + f.jitter_y;
  const V3 rd = camera_ray(f.cam, jx, jy);
  V3 ro = eye;
  Hit h = trace_closest(s, ro, rd);
  float coat = 0.f, travelled = 0.f;
  for (int pane = 0; pane < 2 && h.inst >= 0; ++pane) {
    const Surf p = surface(s, ro, rd, h);
    if (!thin_pane(p)) break;
    const float c = 1.f - fmin(fabs(vdot(rd, p.ns)), 1.f), c2 = c * c;
    coat = fmax(coat, c2 * c2 * c);
    const V3 back = vdot(rd, p.ns) < 0.f ? -p.ns : p.ns;
    travelled += h.t;
    ro = p.p + back * offset_eps(s, p.p);
    h = trace_closest(s, ro, rd);
  }
  b.g_coat[i] = h.inst >= 0 ? coat : 0.f;
  if (h.inst < 0) {
    st4(b.g_pos, i, v3(0.f));
    st4(b.g_norm, i, v3(0.f));
    st4(b.g_albedo, i, camera_miss(s, L, f, rd, jx, jy));
    b.g_depth[i] = -1.f;
    b.g_inst[i] = -1;
    b.g_mat[i] = -1;
    return;
  }
  const Surf sf = surface(s, ro, rd, h);
  V3 ng, ns;
  face_forward(sf, rd, ng, ns);
  device const PtShape& hs = s.shapes[s.inst_shape[h.inst]];
  if (sf.mat == MAT_LAMBERTIAN && hs.coat > 0.f) {
    const float c = 1.f - fmin(fabs(vdot(rd, ns)), 1.f), c2 = c * c;
    b.g_coat[i] = hs.coat + fmax(hs.coat_grazing - hs.coat, 0.f) * c2 * c2 * c;
  }
  st4(b.g_pos, i, sf.p);
  st4(b.g_norm, i, sf.mat == MAT_DIELECTRIC ? sf.ns : ns);
  st4(b.g_albedo, i, sf.albedo);
  b.g_pos[4 * i + 3] = sf.roughness;
  if (hs.normal_texture >= 0) b.g_norm[4 * i + 3] = pack_axis(ng);
  if (hs.anisotropy > 0.f) b.g_albedo[4 * i + 3] = pack_axis(sf.tangent);
  if (hs.single_sided_emission) st4(b.g_albedo, i, sf.emission);
  b.g_depth[i] = travelled + h.t;
  b.g_inst[i] = h.inst;
  b.g_mat[i] = sf.mat;
}

kernel void pt_gbuffer(constant PtScene& s_in [[buffer(0)]],
                       constant PtLights& L_in [[buffer(1)]],
                       constant PtFrame& f_in [[buffer(2)]],
                       constant PtBuffers& b_in [[buffer(3)]],
                       uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtScene s = s_in;
  const PtLights L = L_in;
  const PtBuffers b = b_in;
  PT_TILED_LIT(i, gbuffer_body(st, Lt, ft, b, i), gbuffer_body(s, L, f, b, i))
}

inline void sharc_path(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                       thread const PtBuffers& b, device float4* rec, int px, int py) {
  uint rng = rand_init(918273 + f.frame_idx * 4099, py * f.width + px);
  const V3 eye = ld3(f.cam.eye);
  const float jx = px - f.vp_x0 + randf(rng), jy = py - f.vp_y0 + randf(rng);
  V3 rd = camera_ray(f.cam, jx, jy), ro = eye;
  V3 P[4], N[4], A[4], D[4], through[4];
  float R[4];
  int nv = 0;
  float path = 0.f;
  V3 tail = v3(0.f);
  for (int bounce = 0; bounce < 8; ++bounce) {
    const Hit h = trace_closest(s, ro, rd);
    path += h.t;
    if (h.inst < 0) {
      if (nv > 0) tail = sky_radiance(s, L, rd);
      break;
    }
    const Surf sf = surface(s, ro, rd, h);
    if (sf.mat == MAT_EMISSIVE) {
      if (nv > 0 && L.lamp_on == 0 && !(tri_lights_sampled(s, L) && h.prim >= 0)) tail = sf.emission;
      break;
    }
    V3 ng, n;
    face_forward(sf, rd, ng, n);
    if (sf.mat == MAT_LAMBERTIAN) {
      if (nv == 4) {
        V3 cached;
        if (sharc_query(sf.p, n, vlength(sf.p - eye), f.vp_cache, b, cached)) tail = mul(sf.albedo, cached);
        break;
      }
      const V3 off = sf.p + ng * offset_eps(s, sf.p);
      P[nv] = sf.p; N[nv] = n; A[nv] = sf.albedo;
      R[nv] = nv == 0 ? path : vlength(sf.p - eye);
      D[nv] = direct_light(s, L, off, n, rng);
      through[nv] = v3(1.f);
      ++nv;
      rd = sample_cosine_hemisphere(rng, n);
      ro = off;
      if (vdot(rd, ng) <= 0.f) break;
    } else if (sf.mat == MAT_METAL) {
      V3 weight = v3(1.f);
      const V3 od = metal_ray(s, h, sf, rd, n, weight, rng);
      if (nv > 0 && sf.roughness >= 0.f) through[nv - 1] = mul(through[nv - 1], weight);
      if (vdot(od, ng) <= 0.f) break;
      ro = sf.p + ng * offset_eps(s, sf.p);
      rd = od;
    } else if (sf.mat == MAT_DIELECTRIC) {
      if (nv > 0 && vdot(rd, sf.ng) > 0.f)
        through[nv - 1] = mul(through[nv - 1], transmission(s.shapes[s.inst_shape[h.inst]], h.t));
      V3 nudge;
      rd = refract_or_reflect(rng, rd, sf.ns, sf.param, nudge);
      ro = sf.p + nudge * offset_eps(s, sf.p);
    } else {
      break;
    }
  }
  V3 incoming = tail;
  for (int k = nv - 1; k >= 0; --k) {
    V3 e = D[k] + mul(through[k], incoming);
    const float le = luminance(e);
    if (f.clamp_indirect > 0.f && le > 4.f * f.clamp_indirect) e = e * (4.f * f.clamp_indirect / le);
    rec[3 * k] = float4(P[k].x, P[k].y, P[k].z, R[k]);
    rec[3 * k + 1] = float4(N[k].x, N[k].y, N[k].z, 1.f);
    rec[3 * k + 2] = float4(e.x, e.y, e.z, float(f.vp_cache));
    incoming = mul(A[k], e);
  }
}

kernel void pt_sharc_update(constant PtScene& s_in [[buffer(0)]],
                            constant PtLights& L_in [[buffer(1)]],
                            constant PtFrame& f_in [[buffer(2)]],
                            constant PtBuffers& b_in [[buffer(3)]],
                            uint gid [[thread_position_in_grid]]) {
  const PtFrame f = f_in;
  const int tile = f.sharc_tile;
  const int tw = (f.width + tile - 1) / tile, th = (f.height + tile - 1) / tile;
  const int i = f.tile_y0 * tw + int(gid);
  if (i >= min(f.tile_y1, th) * tw) return;
  const PtBuffers b = b_in;
  device float4* rec = reinterpret_cast<device float4*>(b.sharc_samples) + 12 * i;
  for (int k = 0; k < 4; ++k) rec[3 * k + 1] = float4(0.f, 0.f, 0.f, 0.f);
  const int px = (i % tw) * tile + f.frame_idx % tile;
  const int py = (i / tw) * tile + (f.frame_idx / tile) % tile;
  if (px >= f.width || py >= f.height) return;
  const int pi = py * f.width + px;
  const PtScene s = s_in;
  const PtLights L = L_in;
  PT_TILED_LIT(pi, if (ft.vp_tile >= 0) sharc_path(st, Lt, ft, b, rec, px, py),
               sharc_path(s, L, f, b, rec, px, py))
}

kernel void pt_sharc_insert(constant PtBuffers& b_in [[buffer(0)]],
                            constant int& count [[buffer(1)]],
                            uint gid [[thread_position_in_grid]]) {
  const int j = int(gid);
  if (j >= count) return;
  const PtBuffers b = b_in;
  device const float4* rec = reinterpret_cast<device const float4*>(b.sharc_samples) + 3 * j;
  const float4 q1 = rec[1];
  if (q1.w <= 0.f) return;
  const float4 q0 = rec[0], q2 = rec[2];
  sharc_insert(v3(q0.x, q0.y, q0.z), v3(q1.x, q1.y, q1.z), q0.w, int(q2.w), v3(q2.x, q2.y, q2.z), b);
}

kernel void pt_hash_words(constant PtHashWordsArgs& args [[buffer(0)]],
                          uint gid [[thread_position_in_grid]],
                          uint tid [[thread_position_in_threadgroup]],
                          uint gdim [[threadgroups_per_grid]],
                          uint bdim [[threads_per_threadgroup]]) {
  ulong h = 0ul;
  const ulong stride = ulong(gdim) * ulong(bdim);
  for (ulong k = ulong(gid); k < args.n; k += stride) {
    ulong x = (ulong(args.words[k]) << 32) ^ (k * 0x9E3779B97F4A7C15ul);
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdul;
    x ^= x >> 33;
    x *= 0xc4ceb9fe1a85ec53ul;
    x ^= x >> 33;
    h += x;
  }
  uint h0 = uint(h);
  uint h1 = uint(h >> 32);
  for (ushort off = 16; off > 0; off >>= 1) {
    h0 += simd_shuffle_xor(h0, off);
    h1 += simd_shuffle_xor(h1, off);
  }
  if ((tid & 31u) == 0u) {
    device atomic_uint* out_a = reinterpret_cast<device atomic_uint*>(args.out);
    atomic_fetch_add_explicit(out_a + 0, h0, memory_order_relaxed);
    atomic_fetch_add_explicit(out_a + 1, h1, memory_order_relaxed);
  }
}

kernel void pt_sharc_resolve(constant PtBuffers& b_in [[buffer(0)]],
                             uint gid [[thread_position_in_grid]]) {
  const int idx = int(gid);
  if (idx >= SHARC_TABLE_SIZE) return;
  const PtBuffers b = b_in;
  const int cnt = b.sharc_cnt[idx];
  if (cnt <= 0) {
    if (b.sharc_keys[idx] == 0u) return;
    float4 r = reinterpret_cast<device float4*>(b.sharc_rad)[idx];
    r.w += 1.f;
    if (r.w > SHARC_STALE_FRAMES) {
      b.sharc_keys[idx] = 0u;
      b.sharc_hist[idx] = 0.f;
      r = float4(0.f, 0.f, 0.f, 0.f);
    }
    reinterpret_cast<device float4*>(b.sharc_rad)[idx] = r;
    return;
  }
  const V3 nr = ld4(b.sharc_accum, idx) / float(cnt);
  const float h = fmin(b.sharc_hist[idx] + 1.f, 20.f);
  const float alpha = 1.f / h;
  st4(b.sharc_rad, idx, ld4(b.sharc_rad, idx) * (1.f - alpha) + nr * alpha);
  b.sharc_hist[idx] = h;
  st4(b.sharc_accum, idx, v3(0.f));
  b.sharc_cnt[idx] = 0;
}

inline void restir_initial_body(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                                thread const PtBuffers& b, int i) {
  const int px = i % f.width, py = i / f.width;
  PtReservoir r;
  r.light_u = 0.5f; r.light_v = 0.5f; r.w_sum = 0.f; r.W = 0.f; r.M = 0.f; r.target_pdf = 0.f; r.light = -1;
  if (b.g_mat[i] != MAT_LAMBERTIAN) { b.res_init[i] = r; return; }
  const V3 pos = ld4(b.g_pos, i), n = ld4(b.g_norm, i);
  const V3 pos_off = pos + geometric_normal(b, i, n) * offset_eps(s, pos);
  uint rng = rand_init(314159 + f.frame_idx * 10007, py * f.width + px);
  V3 l_dir;
  float l_dist;
  const bool lamp = L.lamp_on != 0;
  for (int k = 0; k < 8; ++k) {
    const int light = lamp ? -1 : pick_tri_light(s, randf(rng));
    const float lu = randf(rng), lv = randf(rng);
    const float p_hat = luminance(light_sample_f(s, L, light, lu, lv, pos_off, n, l_dir, l_dist));
    const float pdf = lamp ? 1.f : tri_light_pick_pdf(s, light);
    const float w = pdf > 0.f ? p_hat / pdf : 0.f;
    r.w_sum += w;
    r.M += 1.f;
    if (r.w_sum > 0.f && randf(rng) * r.w_sum < w) {
      r.light_u = lu; r.light_v = lv; r.target_pdf = p_hat; r.light = light;
    }
  }
  if (r.target_pdf > 0.f && r.M > 0.f) {
    r.W = r.w_sum / (r.M * r.target_pdf);
    light_sample_f(s, L, r.light, r.light_u, r.light_v, pos_off, n, l_dir, l_dist);
    if (trace_shadow(s, pos_off, l_dir, lamp ? l_dist : l_dist * 0.999f)) { r.W = 0.f; r.w_sum = 0.f; }
  }
  b.res_init[i] = r;
}

kernel void pt_restir_initial(constant PtScene& s_in [[buffer(0)]],
                              constant PtLights& L_in [[buffer(1)]],
                              constant PtFrame& f_in [[buffer(2)]],
                              constant PtBuffers& b_in [[buffer(3)]],
                              uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtScene s = s_in;
  const PtLights L = L_in;
  const PtBuffers b = b_in;
  PT_TILED_LIT(i, restir_initial_body(st, Lt, ft, b, i), restir_initial_body(s, L, f, b, i))
}

inline void restir_reuse_body(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                              thread const PtBuffers& b, int i) {
  const int px = i % f.width, py = i / f.width;
  if (b.g_mat[i] != MAT_LAMBERTIAN) { b.res_out[i] = b.res_init[i]; return; }
  const V3 pos = ld4(b.g_pos, i), n = ld4(b.g_norm, i);
  const V3 pos_off = pos + geometric_normal(b, i, n) * offset_eps(s, pos);
  const float depth = b.g_depth[i];
  const int inst = b.g_inst[i];
  uint rng = rand_init(271828 + f.frame_idx * 7907, py * f.width + px);
  const PtReservoir c = b.res_init[i];
  PtReservoir out;
  out.light_u = c.light_u; out.light_v = c.light_v; out.target_pdf = c.target_pdf; out.light = c.light;
  out.w_sum = c.target_pdf * c.W * c.M; out.M = c.M; out.W = 0.f;
  V3 l_dir;
  float l_dist;
  int rx, ry;
  if (f.frame_idx > 0 && reproject(s, f, b, inst, pos, n, rx, ry)) {
    const PtReservoir p = b.res_prev[ry * f.width + rx];
    const float m_prev = fmin(p.M, 20.f);
    if (m_prev > 0.f) {
      const float p_hat = luminance(light_sample_f(s, L, p.light, p.light_u, p.light_v, pos_off, n, l_dir, l_dist));
      const float w = p_hat * p.W * m_prev;
      out.w_sum += w;
      out.M += m_prev;
      if (out.w_sum > 0.f && randf(rng) * out.w_sum < w) {
        out.light_u = p.light_u; out.light_v = p.light_v; out.target_pdf = p_hat; out.light = p.light;
      }
    }
  }
  for (int k = 0; k < 4; ++k) {
    const float ang = 2.f * PT_PI * randf(rng), rad = 12.f * sqrt(randf(rng));
    const int nx = min(max(px + int(cos(ang) * rad), f.vp_cx0), f.vp_cx1 - 1);
    const int ny = min(max(py + int(sin(ang) * rad), f.vp_cy0), f.vp_cy1 - 1);
    const int j = ny * f.width + nx;
    if (b.g_mat[j] != MAT_LAMBERTIAN || b.g_inst[j] != inst) continue;
    if (vdot(n, ld4(b.g_norm, j)) < 0.92f || fabs(depth - b.g_depth[j]) > 0.05f * depth) continue;
    const PtReservoir nb = b.res_init[j];
    const float m_nb = fmin(nb.M, 8.f);
    if (m_nb <= 0.f) continue;
    const float p_hat = luminance(light_sample_f(s, L, nb.light, nb.light_u, nb.light_v, pos_off, n, l_dir, l_dist));
    const float w = p_hat * nb.W * m_nb;
    out.w_sum += w;
    out.M += m_nb;
    if (out.w_sum > 0.f && randf(rng) * out.w_sum < w) {
      out.light_u = nb.light_u; out.light_v = nb.light_v; out.target_pdf = p_hat; out.light = nb.light;
    }
  }
  if (out.target_pdf > 0.f && out.M > 0.f) out.W = out.w_sum / (out.M * out.target_pdf);
  b.res_out[i] = out;
}

kernel void pt_restir_reuse(constant PtScene& s_in [[buffer(0)]],
                            constant PtLights& L_in [[buffer(1)]],
                            constant PtFrame& f_in [[buffer(2)]],
                            constant PtBuffers& b_in [[buffer(3)]],
                            uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtScene s = s_in;
  const PtLights L = L_in;
  const PtBuffers b = b_in;
  PT_TILED_LIT(i, restir_reuse_body(st, Lt, ft, b, i), restir_reuse_body(s, L, f, b, i))
}
)TINYPT",

// ---------------------------------------------------------------------------
// Passes 4-6: shading, temporal accumulation, a-trous, composite
// ---------------------------------------------------------------------------
R"TINYPT(
inline V3 diffuse_hit(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                      thread const PtBuffers& b, thread const Surf& sf, V3 ng, V3 n, thread uint& rng) {
  V3 cached;
  if (sharc_query_jittered(sf.p, n, vlength(sf.p - ld3(f.cam.eye)), f.vp_cache, rng, b, cached)) {
    return mul(sf.albedo, cached);
  }
  return mul(sf.albedo, direct_light(s, L, sf.p + ng * offset_eps(s, sf.p), n, rng));
}

struct GlassSplit { V3 refl, refr, refl_nudge, refr_nudge; float F; };
inline GlassSplit glass_split(V3 rd, V3 raw_n, float ior) {
  GlassSplit g;
  const bool front = vdot(rd, raw_n) < 0.f;
  const V3 hn = front ? raw_n : -raw_n;
  const float eta = front ? 1.f / ior : ior;
  const float cos_t = fmin(vdot(-rd, hn), 1.f);
  const float sin_t = sqrt(fmax(0.f, 1.f - cos_t * cos_t));
  float r0 = (1.f - eta) / (1.f + eta);
  r0 = r0 * r0;
  g.F = r0 + (1.f - r0) * pow(1.f - cos_t, 5.f);
  g.refl = rd - hn * (2.f * vdot(rd, hn));
  g.refl_nudge = hn;
  g.refr = g.refl;
  g.refr_nudge = hn;
  if (eta * sin_t > 1.f) {
    g.F = 1.f;
  } else {
    const V3 rp = (rd + hn * cos_t) * eta;
    const V3 ra = hn * (-sqrt(fmax(0.f, 1.f - vdot(rp, rp))));
    g.refr = vnormalize(rp + ra);
    g.refr_nudge = -hn;
  }
  return g;
}

inline V3 diffuse_hit_smooth(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                             thread const PtBuffers& b, thread const Surf& sf, V3 ng, V3 n,
                             float dist, thread uint& rng) {
  V3 sum = v3(0.f);
  int found = 0;
  for (int k = 0; k < 4; ++k) {
    V3 cached;
    if (sharc_query_jittered(sf.p, n, dist, f.vp_cache, rng, b, cached)) {
      sum = sum + cached;
      ++found;
    }
  }
  if (found > 0) return mul(sf.albedo, sum / float(found));
  return mul(sf.albedo, direct_light(s, L, sf.p + ng * offset_eps(s, sf.p), n, rng));
}

#define PT_SPLITS 4
inline V3 specular_radiance(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                            thread const PtBuffers& b, V3 ro0, V3 rd0, V3 tp0, float dist0,
                            thread uint& rng, int splits) {
  V3 st_o[PT_SPLITS], st_d[PT_SPLITS], st_t[PT_SPLITS];
  int st_b[PT_SPLITS];
  float st_r[PT_SPLITS];
  st_o[0] = ro0; st_d[0] = rd0; st_t[0] = tp0; st_b[0] = 0; st_r[0] = dist0;
  int sp = 1;
  V3 sum = v3(0.f);
  while (sp > 0) {
    --sp;
    V3 ro = st_o[sp], rd = st_d[sp], tp = st_t[sp];
    float dist = st_r[sp];
    for (int bounce = st_b[sp]; bounce < f.spec_bounces; ++bounce) {
      if (maxc(tp) < 1e-4f) break;
      const Hit h = trace_closest(s, ro, rd);
      if (lamp_seen_along(L, ro, rd, h.inst >= 0 ? h.t : 1e30f)) { sum = sum + mul(tp, ld3(L.lamp_emit)); break; }
      if (h.inst < 0) { sum = sum + mul(tp, sky_with_sun(s, L, rd)); break; }
      dist += h.t;
      const Surf sf = surface(s, ro, rd, h);
      if (sf.mat == MAT_EMISSIVE) { sum = sum + mul(tp, sf.emission); break; }
      V3 ng, n;
      face_forward(sf, rd, ng, n);
      if (sf.mat == MAT_LAMBERTIAN) {
        sum = sum + mul(tp, diffuse_hit_smooth(s, L, f, b, sf, ng, n, dist, rng));
        break;
      }
      if (sf.mat == MAT_DIELECTRIC) {
        if (vdot(rd, sf.ng) > 0.f) tp = mul(tp, transmission(s.shapes[s.inst_shape[h.inst]], h.t));
        const GlassSplit g = glass_split(rd, sf.ns, sf.param);
        const float eps = offset_eps(s, sf.p);
        if (splits > 0 && g.F < 1.f && sp < PT_SPLITS) {
          --splits;
          st_o[sp] = sf.p + g.refr_nudge * eps;
          st_d[sp] = g.refr;
          st_t[sp] = tp * (1.f - g.F);
          st_b[sp] = bounce + 1;
          st_r[sp] = dist;
          ++sp;
          tp = tp * g.F;
          rd = g.refl;
          ro = sf.p + g.refl_nudge * eps;
        } else if (g.F >= 1.f || randf(rng) < g.F) {
          rd = g.refl;
          ro = sf.p + g.refl_nudge * eps;
        } else {
          rd = g.refr;
          ro = sf.p + g.refr_nudge * eps;
        }
      } else {
        const V3 od = metal_ray(s, h, sf, rd, n, tp, rng);
        if (vdot(od, ng) <= 0.f) break;
        ro = sf.p + ng * offset_eps(s, sf.p);
        rd = od;
      }
    }
  }
  return sum;
}

#define PT_GLASS_SPP 2

inline void shade_out(thread const PtBuffers& b, int i, V3 diff, V3 spec) {
  st4(b.curr_diff, i, diff);
  st4(b.curr_spec, i, spec);
}

inline void shade_body(thread const PtScene& s, thread const PtLights& L, thread const PtFrame& f,
                       thread const PtBuffers& b, int i) {
  const int px = i % f.width, py = i / f.width;
  const int mtype = b.g_mat[i];
  if (mtype < 0) { shade_out(b, i, v3(0.f), v3(0.f)); return; }
  const int inst0 = b.g_inst[i];
  device const PtShape& sh0 = s.shapes[s.inst_shape[inst0]];
  const V3 pos = ld4(b.g_pos, i), n0 = ld4(b.g_norm, i);
  uint rng = rand_init(555123 + f.frame_idx * 12997, py * f.width + px);
  if (mtype == MAT_EMISSIVE) {
    shade_out(b, i, v3(0.f), sh0.single_sided_emission ? ld4(b.g_albedo, i) : ld3(sh0.emission));
    return;
  }

  if (mtype == MAT_LAMBERTIAN) {
    const V3 ng0 = geometric_normal(b, i, n0);
    const V3 pos_off = pos + ng0 * offset_eps(s, pos);
    int rx, ry;
    const bool history = f.frame_idx > 0 && reproject(s, f, b, inst0, pos, n0, rx, ry);
    const int spp = history ? 1 : 4;
    V3 direct = v3(0.f);
    const PtReservoir r = b.res_final[i];
    const bool emitters = tri_lights_sampled(s, L);
    V3 res_c = v3(0.f), res_dir = v3(0.f);
    float res_dist = 0.f;
    if (r.W > 0.f && (L.lamp_on != 0 || (emitters && r.light >= 0))) {
      res_c = light_sample_f(s, L, r.light, r.light_u, r.light_v, pos_off, n0, res_dir, res_dist) * r.W;
    }
    const float res_shadow = L.lamp_on != 0 ? res_dist : res_dist * 0.999f;
    float a, c2;
    if (L.sun_on != 0) {
      pixel_noise(px, py, f.frame_idx, 0, a, c2);
      const V3 sd = cone(a, c2, ld3(L.sun_dir), L.sun_cos);
      const float cos_s = vdot(n0, sd);
      const V3 cs = cos_s > 0.f ? ld3(L.sun_radiance) * cos_s : v3(0.f);
      const float ws = luminance(cs), we = luminance(res_c);
      if (emitters && we > 0.f) {
        float pick, unused;
        white_noise(px, py, f.frame_idx, 21, pick, unused);
        if (pick * (ws + we) < ws) {
          if (!trace_shadow(s, pos_off, sd, 1e30f)) direct = direct + cs * ((ws + we) / ws);
        } else if (!trace_shadow(s, pos_off, res_dir, res_shadow)) {
          direct = direct + res_c * ((ws + we) / we);
        }
      } else {
        if (ws > 0.f && !trace_shadow(s, pos_off, sd, 1e30f)) direct = direct + cs;
        if (we > 0.f && !trace_shadow(s, pos_off, res_dir, res_shadow)) direct = direct + res_c;
      }
    } else if (luminance(res_c) > 0.f && !trace_shadow(s, pos_off, res_dir, res_shadow)) {
      direct = direct + res_c;
    }
    V3 gi_sum = v3(0.f);
    for (int k = 0; k < spp; ++k) {
      pixel_noise(px, py, f.frame_idx, 1 + 2 * k, a, c2);
      V3 ro = pos_off, rd = cosine_hemisphere(a, c2, n0);
      if (vdot(rd, ng0) <= 0.f) continue;
      V3 gi = v3(0.f), tp = v3(1.f);
      for (int bounce = 0; bounce < 5; ++bounce) {
        const Hit h = trace_closest(s, ro, rd);
        if (h.inst < 0) { gi = gi + mul(tp, sky_radiance(s, L, rd)); break; }
        const Surf sf = surface(s, ro, rd, h);
        if (sf.mat == MAT_EMISSIVE) {
          if (bounce > 0 || (L.lamp_on == 0 && !(emitters && h.prim >= 0))) gi = gi + mul(tp, sf.emission);
          break;
        }
        V3 ng, n;
        face_forward(sf, rd, ng, n);
        if (sf.mat == MAT_LAMBERTIAN) {
          gi = gi + mul(tp, diffuse_hit(s, L, f, b, sf, ng, n, rng));
          break;
        } else if (sf.mat == MAT_DIELECTRIC) {
          if (vdot(rd, sf.ng) > 0.f) tp = mul(tp, transmission(s.shapes[s.inst_shape[h.inst]], h.t));
          V3 nudge;
          rd = refract_or_reflect(rng, rd, sf.ns, sf.param, nudge);
          ro = sf.p + nudge * offset_eps(s, sf.p);
        } else {
          const V3 od = metal_ray(s, h, sf, rd, n, tp, rng);
          if (vdot(od, ng) <= 0.f) break;
          ro = sf.p + ng * offset_eps(s, sf.p);
          rd = od;
        }
      }
      const float lg = luminance(gi);
      if (f.clamp_indirect > 0.f && lg > f.clamp_indirect) gi = gi * (f.clamp_indirect / lg);
      gi_sum = gi_sum + gi;
    }
    const float coat = b.g_coat[i];
    V3 coat_spec = v3(0.f);
    if (coat > 1e-4f && sh0.coat > 0.f) {
      const V3 rd = vnormalize(pos - ld3(f.cam.eye));
      const V3 refl = rd - n0 * (2.f * vdot(rd, n0));
      const int ns = max(f.coat_samples, 1);
      const uint o1 = rand_pcg(uint(i) * 2u + 0x9e3779b9u), o2 = rand_pcg(uint(i) * 2u + 1u);
      for (int k = 0; k < ns; ++k) {
        float u1, u2;
        r2(uint(f.frame_idx) * uint(ns) + uint(k), o1, o2, u1, u2);
        const float z = 1.f - 2.f * u1, r = sqrt(fmax(0.f, 1.f - z * z)), phi = 2.f * PT_PI * u2;
        V3 od = vnormalize(refl + v3(r * cos(phi), r * sin(phi), z) * surface_fuzz(b, i, sh0.coat_fuzz));
        if (vdot(od, n0) <= 0.f) od = refl;
        coat_spec = coat_spec + specular_radiance(s, L, f, b, pos_off, od, v3(coat), b.g_depth[i], rng, 1);
      }
      coat_spec = coat_spec / float(ns);
    } else if (coat > 1e-4f) {
      const V3 eye = ld3(f.cam.eye);
      const V3 rd = camera_ray(f.cam, px - f.vp_x0 + f.jitter_x, py - f.vp_y0 + f.jitter_y);
      const Hit hp = trace_closest(s, eye, rd);
      if (hp.inst >= 0) {
        const Surf pane = surface(s, eye, rd, hp);
        if (thin_pane(pane)) {
          const V3 front = vdot(rd, pane.ns) < 0.f ? pane.ns : -pane.ns;
          const V3 refl = rd - front * (2.f * vdot(rd, front));
          coat_spec = specular_radiance(s, L, f, b, pane.p + front * offset_eps(s, pane.p), refl, v3(coat), hp.t,
                                        rng, 1);
        }
      }
    }
    shade_out(b, i, (direct + gi_sum / float(spp)) * (1.f - coat), coat_spec);
    return;
  }

  const V3 eye = ld3(f.cam.eye);
  const V3 rd0 = vnormalize(pos - eye);
  const float eps0 = offset_eps(s, pos);
  const float dist0 = vlength(pos - eye);
  V3 spec = v3(0.f);
  const int spp = mtype == MAT_DIELECTRIC ? PT_GLASS_SPP : 1;
  for (int k = 0; k < spp; ++k) {
    if (mtype == MAT_DIELECTRIC) {
      const GlassSplit g = glass_split(rd0, n0, sh0.param);
      spec = spec + specular_radiance(s, L, f, b, pos + g.refl_nudge * eps0, g.refl, v3(g.F), dist0, rng, 0);
      if (g.F < 1.f) {
        spec = spec + specular_radiance(s, L, f, b, pos + g.refr_nudge * eps0, g.refr, v3(1.f - g.F), dist0, rng,
                                        1);
      }
    } else {
      V3 weight = ld4(b.g_albedo, i), od;
      if (sh0.roughness >= 0.f) {
        const V3 axis = sh0.anisotropy > 0.f ? unpack_axis(b.g_albedo[4 * i + 3]) : v3(0.f);
        od = sample_ggx(s, sh0, rd0, n0, axis, b.g_pos[4 * i + 3], weight, rng);
      } else {
        const V3 refl = rd0 - n0 * (2.f * vdot(rd0, n0));
        od = vnormalize(refl + random_unit_vec(rng) * sh0.param);
      }
      if (vdot(od, n0) > 0.f) {
        spec = spec + specular_radiance(s, L, f, b, pos + geometric_normal(b, i, n0) * eps0, od, weight, dist0, rng, 1);
      }
    }
  }
  shade_out(b, i, v3(0.f), spec / float(spp));
}

kernel void pt_shade(constant PtScene& s_in [[buffer(0)]],
                     constant PtLights& L_in [[buffer(1)]],
                     constant PtFrame& f_in [[buffer(2)]],
                     constant PtBuffers& b_in [[buffer(3)]],
                     uint gid [[thread_position_in_grid]]) {
  const PtFrame f = f_in;
  const int i = f.shade_y0 * f.width + int(gid);
  if (i >= f.shade_y1 * f.width) return;
  const PtScene s = s_in;
  const PtLights L = L_in;
  const PtBuffers b = b_in;
  PT_TILED_LIT(i, shade_body(st, Lt, ft, b, i), shade_body(s, L, f, b, i))
}

inline void temporal_body(thread const PtScene& s, thread const PtFrame& f, thread const PtBuffers& b, int i) {
  const int px = i % f.width, py = i / f.width;
  const V3 d_in = ld4(b.curr_diff, i), s_in = ld4(b.curr_spec, i);
  const float l_d = luminance(d_in);
  int rx = px, ry = py;
  const bool valid = f.frame_idx > 0 && reproject(s, f, b, b.g_inst[i], ld4(b.g_pos, i), ld4(b.g_norm, i), rx, ry);
  const V3 a_in = ld4(b.g_albedo, i);
  if (!valid) {
    st4(b.hist_diff, i, d_in);
    st4(b.hist_spec, i, s_in);
    st4(b.hist_albedo, i, a_in);
    b.hist_mom[2 * i] = l_d;
    b.hist_mom[2 * i + 1] = l_d * l_d;
    b.hist_len[i] = 1.f;
    b.var[i] = 1.f;
    return;
  }
  const int j = ry * f.width + rx;
  V3 hd = ld4(b.prev_hist_diff, j), hs = ld4(b.prev_hist_spec, j);
  float prev_len = b.prev_hist_len[j];
  bool near_moving = false;
  if (f.moving_history > 0 && b.moving_count) {
    const int count = min(*b.moving_count, PT_MAX_MOVING);
    const V3 p = ld4(b.g_pos, i);
    const int own = b.g_inst[i];
    for (int k = 0; k < count; ++k) {
      device const float* m = b.moving_boxes + 13 * k;
      if (int(m[12]) == own) continue;
      const bool now = p.x >= m[0] && p.y >= m[1] && p.z >= m[2] && p.x <= m[3] && p.y <= m[4] && p.z <= m[5];
      const bool was = p.x >= m[6] && p.y >= m[7] && p.z >= m[8] && p.x <= m[9] && p.y <= m[10] && p.z <= m[11];
      if (was && !now) {
        prev_len = 0.f;
        near_moving = true;
        break;
      }
      if (now || was) {
        prev_len = fmin(prev_len, float(f.moving_history - 1));
        near_moving = true;
      }
    }
  }
  if (f.history_clamp > 0.f || near_moving) {
    V3 dm1 = v3(0.f), dm2 = v3(0.f), sm1 = v3(0.f), sm2 = v3(0.f);
    float count = 0.f;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int qx = min(max(px + dx, f.vp_cx0), f.vp_cx1 - 1);
        const int qy = min(max(py + dy, f.vp_cy0), f.vp_cy1 - 1);
        const int q = qy * f.width + qx;
        const V3 dq = ld4(b.curr_diff, q), sq = ld4(b.curr_spec, q);
        dm1 = dm1 + dq; dm2 = dm2 + mul(dq, dq);
        sm1 = sm1 + sq; sm2 = sm2 + mul(sq, sq);
        count += 1.f;
      }
    }
    const float k = near_moving ? (f.history_clamp > 0.f ? fmin(f.history_clamp, 1.f) : 1.f) : f.history_clamp;
    const V3 dmean = dm1 / count, smean = sm1 / count;
    const V3 dvar = dm2 / count - mul(dmean, dmean), svar = sm2 / count - mul(smean, smean);
    V3 dsig = v3(sqrt(fmax(dvar.x, 0.f)), sqrt(fmax(dvar.y, 0.f)), sqrt(fmax(dvar.z, 0.f))) * k;
    if (!near_moving) {
      const float m1 = b.prev_hist_mom[2 * j], m2 = b.prev_hist_mom[2 * j + 1];
      const float tsig = sqrt(fmax(m2 - m1 * m1, 0.f)) * k;
      dsig = v3(fmax(dsig.x, tsig), fmax(dsig.y, tsig), fmax(dsig.z, tsig));
    }
    const V3 ssig = v3(sqrt(fmax(svar.x, 0.f)), sqrt(fmax(svar.y, 0.f)), sqrt(fmax(svar.z, 0.f))) * k;
    const V3 hd_c = v3(fmin(fmax(hd.x, dmean.x - dsig.x), dmean.x + dsig.x),
                       fmin(fmax(hd.y, dmean.y - dsig.y), dmean.y + dsig.y),
                       fmin(fmax(hd.z, dmean.z - dsig.z), dmean.z + dsig.z));
    const V3 hs_c = v3(fmin(fmax(hs.x, smean.x - ssig.x), smean.x + ssig.x),
                       fmin(fmax(hs.y, smean.y - ssig.y), smean.y + ssig.y),
                       fmin(fmax(hs.z, smean.z - ssig.z), smean.z + ssig.z));
    const float moved = luminance(vabs(hd_c - hd)) + luminance(vabs(hs_c - hs));
    const float level = luminance(hd) + luminance(hs) + luminance(dmean) + luminance(smean);
    if (moved > 0.25f * level + 1e-4f) prev_len = fmin(prev_len, 1.f);
    hd = hd_c;
    hs = hs_c;
  }
  const float n = fmin(prev_len + 1.f, fmax(f.history_frames, f.spec_history_frames));
  const float alpha = 1.f / fmin(n, f.history_frames);
  float max_spec_n = f.cam_moved != 0 ? fmin(6.f, f.spec_history_frames) : f.spec_history_frames;
  if (f.cam_moved != 0 && b.g_mat[i] == MAT_LAMBERTIAN && b.g_inst[i] >= 0) {
    device const PtShape& sh = s.shapes[s.inst_shape[b.g_inst[i]]];
    if (sh.coat > 0.f && sh.coat_fuzz >= 0.1f) max_spec_n = fmin(16.f, f.spec_history_frames);
  }
  const float alpha_s = 1.f / fmin(n, max_spec_n);
  st4(b.hist_diff, i, hd * (1.f - alpha) + d_in * alpha);
  st4(b.hist_spec, i, hs * (1.f - alpha_s) + s_in * alpha_s);
  st4(b.hist_albedo, i, ld4(b.prev_hist_albedo, j) * (1.f - alpha) + a_in * alpha);
  const float m1 = b.prev_hist_mom[2 * j] * (1.f - alpha) + l_d * alpha;
  const float m2 = b.prev_hist_mom[2 * j + 1] * (1.f - alpha) + l_d * l_d * alpha;
  b.hist_mom[2 * i] = m1;
  b.hist_mom[2 * i + 1] = m2;
  b.hist_len[i] = n;
  b.var[i] = fmax(0.f, m2 - m1 * m1);
}

kernel void pt_temporal(constant PtScene& s_in [[buffer(0)]],
                        constant PtFrame& f_in [[buffer(1)]],
                        constant PtBuffers& b_in [[buffer(2)]],
                        uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtScene s = s_in;
  const PtBuffers b = b_in;
  PT_TILED(i, temporal_body(st, ft, b, i), temporal_body(s, f, b, i))
}

kernel void pt_atrous(constant PtFrame& f_in [[buffer(0)]],
                      constant PtBuffers& b_in [[buffer(1)]],
                      constant PtAtrousArgs& args [[buffer(2)]],
                      uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtBuffers b = b_in;
  if (pixel_frozen(f, b, i)) return;
  const int px = i % f.width, py = i / f.width;
  if (b.g_mat[i] != MAT_LAMBERTIAN) {
    st4(args.out_diff, i, ld4(args.in_diff, i));
    args.out_var[i] = args.in_var[i];
    return;
  }
  const V3 c_p = ld4(args.in_diff, i), n_p = ld4(b.g_norm, i);
  const float v_p = args.in_var[i], l_p = luminance(c_p), d_p = b.g_depth[i];
  const int s_p = b.g_inst[i];
  const bool young = b.hist_len[i] < 4.f;
  const float n_pow = young ? 8.f : 64.f;
  const float sigma_l = 4.f * sqrt(fmax(v_p, 1e-5f)) + 0.05f;
  const float sigma_z = 0.04f * fmax(d_p, 1e-6f);
  V3 sum_c = v3(0.f);
  float sum_v = 0.f, sum_w = 0.f;
  for (int dy = -1; dy <= 1; ++dy) {
    const float wy = dy == 0 ? 0.5f : 0.25f;
    const int qy = py + dy * args.step;
    if (qy < 0 || qy >= f.height) continue;
    for (int dx = -1; dx <= 1; ++dx) {
      const float wx = dx == 0 ? 0.5f : 0.25f;
      const int qx = px + dx * args.step;
      if (qx < 0 || qx >= f.width) continue;
      const int q = qy * f.width + qx;
      if (b.g_mat[q] != MAT_LAMBERTIAN || (!young && b.g_inst[q] != s_p)) continue;
      if (f.vp_tiles > 0 && b.tile_of[q] != b.tile_of[i]) continue;
      const V3 c_q = ld4(args.in_diff, q);
      const float w_n = pow(fmax(0.f, vdot(n_p, ld4(b.g_norm, q))), n_pow);
      const float w_z = exp(-fabs(d_p - b.g_depth[q]) / sigma_z);
      const float w_l = young ? 1.f : exp(-fabs(l_p - luminance(c_q)) / sigma_l);
      const float w = wx * wy * w_n * w_z * w_l;
      sum_c = sum_c + c_q * w;
      sum_v += args.in_var[q] * w * w;
      sum_w += w;
    }
  }
  if (sum_w > 1e-6f) {
    st4(args.out_diff, i, sum_c / sum_w);
    args.out_var[i] = sum_v / (sum_w * sum_w);
  } else {
    st4(args.out_diff, i, c_p);
    args.out_var[i] = v_p;
  }
}

kernel void pt_atrous_spec(constant PtScene& s_in [[buffer(0)]],
                           constant PtFrame& f_in [[buffer(1)]],
                           constant PtBuffers& b_in [[buffer(2)]],
                           constant PtAtrousSpecArgs& args [[buffer(3)]],
                           uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtBuffers b = b_in;
  if (pixel_frozen(f, b, i)) return;
  const PtScene s = s_in;
  const int px = i % f.width, py = i / f.width;
  const V3 c_p = ld4(args.in_spec, i);
  const int inst = b.g_inst[i];
  const int mat = b.g_mat[i];
  float fuzz = 0.f;
  if (inst >= 0) {
    device const PtShape& sh = s.shapes[s.inst_shape[inst]];
    if (mat == MAT_METAL) fuzz = surface_fuzz(b, i, sh.param);
    else if (mat == MAT_LAMBERTIAN && sh.coat > 0.f) fuzz = surface_fuzz(b, i, sh.coat_fuzz);
  }
  if (fuzz < 0.02f || (mat == MAT_METAL && args.step > 2)) { st4(args.out_spec, i, c_p); return; }
  const V3 n_p = ld4(b.g_norm, i);
  const float d_p = b.g_depth[i], l_p = luminance(c_p);
  const float sigma_z = 0.03f * fmax(d_p, 1e-6f);
  const float sigma_l = mat == MAT_LAMBERTIAN ? 1e30f : 0.25f + 2.f * l_p;
  const float reach = fmin(fuzz * 10.f, 1.f);
  V3 sum = c_p;
  float wsum = 1.f;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) continue;
      const int qx = px + dx * args.step, qy = py + dy * args.step;
      if (qx < 0 || qy < 0 || qx >= f.width || qy >= f.height) continue;
      const int q = qy * f.width + qx;
      if (b.g_inst[q] != inst || b.g_mat[q] != mat) continue;
      if (f.vp_tiles > 0 && b.tile_of[q] != b.tile_of[i]) continue;
      const V3 c_q = ld4(args.in_spec, q);
      const float w = reach * (dx == 0 || dy == 0 ? 0.5f : 0.25f) *
                      pow(fmax(0.f, vdot(n_p, ld4(b.g_norm, q))), 32.f) *
                      exp(-fabs(d_p - b.g_depth[q]) / sigma_z) * exp(-fabs(l_p - luminance(c_q)) / sigma_l);
      sum = sum + c_q * w;
      wsum += w;
    }
  }
  st4(args.out_spec, i, sum / wsum);
}

kernel void pt_color(constant PtFrame& f_in [[buffer(0)]],
                     constant PtBuffers& b_in [[buffer(1)]],
                     constant PtColorArgs& args [[buffer(2)]],
                     uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtBuffers b = b_in;
  if (pixel_frozen(f, b, i)) return;
  const int mt = b.g_mat[i];
  V3 lin = ld4(b.g_albedo, i);
  if (mt == MAT_LAMBERTIAN) {
    lin = mul(args.current_albedo ? lin : ld4(b.hist_albedo, i), ld4(args.final_diff, i)) + ld4(args.final_spec, i);
  } else if (mt >= 0) {
    lin = ld4(args.final_spec, i);
  }
  st4(args.color, i, lin);
}
)TINYPT",

// ---------------------------------------------------------------------------
// TAA, TAAU, Convergence, Composite
// ---------------------------------------------------------------------------
R"TINYPT(
inline V3 to_ycocg(V3 c) {
  return v3(0.25f * c.x + 0.5f * c.y + 0.25f * c.z, 0.5f * c.x - 0.5f * c.z, -0.25f * c.x + 0.5f * c.y - 0.25f * c.z);
}
inline V3 from_ycocg(V3 y) {
  const float t = y.x - y.z;
  return v3(t + y.y, y.x + y.z, t - y.y);
}

inline V3 history_catmull_rom(device const float* prev, int width, int x_lo, int y_lo, int x_hi, int y_hi,
                              float x, float y) {
  const float x1f = floor(x), y1f = floor(y);
  const float tx = x - x1f, ty = y - y1f;
  float wx[4], wy[4];
  const float t[2] = {tx, ty};
  for (int a = 0; a < 2; ++a) {
    const float u = t[a], u2 = u * u, u3 = u2 * u;
    thread float* w = a == 0 ? wx : wy;
    w[0] = -0.5f * u3 + u2 - 0.5f * u;
    w[1] = 1.5f * u3 - 2.5f * u2 + 1.f;
    w[2] = -1.5f * u3 + 2.f * u2 + 0.5f * u;
    w[3] = 0.5f * u3 - 0.5f * u2;
  }
  V3 sum = v3(0.f);
  for (int j = 0; j < 4; ++j) {
    const int yy = min(max(int(y1f) - 1 + j, y_lo), y_hi);
    V3 row = v3(0.f);
    for (int k = 0; k < 4; ++k) {
      const int xx = min(max(int(x1f) - 1 + k, x_lo), x_hi);
      row = row + ld4(prev, yy * width + xx) * wx[k];
    }
    sum = sum + row * wy[j];
  }
  return sum;
}

inline float taa_weight(thread const PtFrame& f, V3 c, float k) {
  return 1.f / (1.f + k * f.exposure * luminance(c));
}
inline float taa_still(float speed) { return fmax(0.f, 1.f - 0.5f * speed); }
inline V3 taa_blend(thread const PtFrame& f, V3 hist, V3 cur, float alpha, float k) {
  const float wh = (1.f - alpha) * taa_weight(f, hist, k), wc = alpha * taa_weight(f, cur, k);
  return (hist * wh + cur * wc) / fmax(wh + wc, 1e-12f);
}

inline void taa_body(thread const PtScene& s, thread const PtFrame& f, thread const PtBuffers& b,
                     device const float* color, device const float* prev, device float* out, int i) {
  const int px = i % f.width, py = i / f.width;
  const V3 c = ld4(color, i);
  if (!f.taa || f.frame_idx == 0) { st4(out, i, c); return; }
  V3 m1 = v3(0.f), m2 = v3(0.f);
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int qx = min(max(px + dx, f.vp_cx0), f.vp_cx1 - 1);
      const int qy = min(max(py + dy, f.vp_cy0), f.vp_cy1 - 1);
      const V3 y = to_ycocg(ld4(color, qy * f.width + qx));
      m1 = m1 + y;
      m2 = m2 + mul(y, y);
    }
  }
  m1 = m1 / 9.f;
  const V3 var = m2 / 9.f - mul(m1, m1);
  const V3 sigma = v3(sqrt(fmax(var.x, 0.f)), sqrt(fmax(var.y, 0.f)), sqrt(fmax(var.z, 0.f)));
  const V3 lo = m1 - sigma * f.taa_clamp, hi = m1 + sigma * f.taa_clamp;

  const int inst = b.g_inst[i];
  V3 rel;
  if (inst >= 0) {
    const Xf cur = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, inst);
    const Xf pr = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, inst);
    rel = xf_from_local(pr, xf_to_local(cur, ld4(b.g_pos, i))) - ld3(f.prev.eye);
  } else {
    rel = camera_ray(f.cam, px - f.vp_x0 + 0.5f, py - f.vp_y0 + 0.5f);
  }
  const float z = vdot(rel, ld3(f.prev.w));
  bool have = false;
  V3 hist = v3(0.f);
  float speed = 0.f;
  if (z > 0.f && f.vp_hist != 0) {
    const float psx = float(f.pv_w) / float(f.vp_w), psy = float(f.pv_h) / float(f.vp_h);
    float uf = vdot(rel, ld3(f.prev.u)) * (f.prev.d / z) + f.pv_x0 + f.pv_w * 0.5f;
    float vf = f.pv_y0 + f.pv_h * 0.5f - vdot(rel, ld3(f.prev.v)) * (f.prev.d / z);
    if (inst >= 0) {
      uf += (0.5f - f.jitter_x) * psx;
      vf += (0.5f - f.jitter_y) * psy;
    }
    const float x = uf - 0.5f, y = vf - 0.5f;
    if (x >= f.pv_cx0 - 0.5f && y >= f.pv_cy0 - 0.5f && x <= f.pv_cx1 - 0.5f && y <= f.pv_cy1 - 0.5f) {
      hist = history_catmull_rom(prev, f.width, f.pv_cx0, f.pv_cy0, f.pv_cx1 - 1, f.pv_cy1 - 1, x, y);
      const float hx = f.vp_x0 + (uf - f.pv_x0) / psx - 0.5f, hy = f.vp_y0 + (vf - f.pv_y0) / psy - 0.5f;
      speed = sqrt((hx - px) * (hx - px) + (hy - py) * (hy - py));
      have = true;
    }
  }
  if (!have) { st4(out, i, c); return; }
  V3 hy = to_ycocg(hist);
  hy = v3(fmin(fmax(hy.x, lo.x), hi.x), fmin(fmax(hy.y, lo.y), hi.y), fmin(fmax(hy.z, lo.z), hi.z));
  st4(out, i, taa_blend(f, from_ycocg(hy), c, fmin(f.taa_blend + 0.3f * fmin(speed * 0.25f, 1.f), 1.f),
                        taa_still(speed)));
}

kernel void pt_taa(constant PtScene& s_in [[buffer(0)]],
                   constant PtFrame& f_in [[buffer(1)]],
                   constant PtBuffers& b_in [[buffer(2)]],
                   constant PtTaaArgs& args [[buffer(3)]],
                   uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const PtFrame f = f_in;
  if (i >= f.width * f.height) return;
  const PtBuffers b = b_in;
  if (pixel_frozen(f, b, i)) { st4(args.out, i, ld4(args.prev, i)); return; }
  const PtScene s = s_in;
  PT_TILED(i, taa_body(st, ft, b, args.color, args.prev, args.out, i),
           taa_body(s, f, b, args.color, args.prev, args.out, i))
}

kernel void pt_taau(constant PtScene& s_in [[buffer(0)]],
                    constant PtFrame& f_in [[buffer(1)]],
                    constant PtBuffers& b_in [[buffer(2)]],
                    constant PtTaaArgs& args [[buffer(3)]],
                    uint gid [[thread_position_in_grid]]) {
  const int io = int(gid);
  const int ow = args.ow, oh = args.oh;
  if (io >= ow * oh) return;
  const PtFrame f = f_in;
  const PtScene s = s_in;
  const PtBuffers b = b_in;
  const int X = io % ow, Y = io / ow;
  const float sx = float(f.width) / ow, sy = float(f.height) / oh;
  const float cx = (X + 0.5f) * sx, cy = (Y + 0.5f) * sy;
  const int ix0 = min(max(int(floor(cx - f.jitter_x + 0.5f)), 0), f.width - 1);
  const int iy0 = min(max(int(floor(cy - f.jitter_y + 0.5f)), 0), f.height - 1);
  V3 sum = v3(0.f), m1 = v3(0.f), m2 = v3(0.f);
  float wsum = 0.f;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int qx = min(max(ix0 + dx, 0), f.width - 1), qy = min(max(iy0 + dy, 0), f.height - 1);
      const V3 c = ld4(args.color, qy * f.width + qx);
      const float ox = (qx + f.jitter_x - cx) / sx, oy = (qy + f.jitter_y - cy) / sy;
      const float w = exp(-f.taau_sharpness * (ox * ox + oy * oy)) * taa_weight(f, c, f.cam_moved ? 0.f : 1.f);
      sum = sum + c * w;
      wsum += w;
      const V3 y = to_ycocg(c);
      m1 = m1 + y;
      m2 = m2 + mul(y, y);
    }
  }
  const V3 cur = wsum > 1e-4f ? sum / wsum : ld4(args.color, iy0 * f.width + ix0);
  if (!f.taa || f.frame_idx == 0) { st4(args.out, io, cur); return; }
  m1 = m1 / 9.f;
  const V3 var = m2 / 9.f - mul(m1, m1);
  const V3 sigma = v3(sqrt(fmax(var.x, 0.f)), sqrt(fmax(var.y, 0.f)), sqrt(fmax(var.z, 0.f)));
  const V3 lo = m1 - sigma * f.taa_clamp, hi = m1 + sigma * f.taa_clamp;

  const int i0 = iy0 * f.width + ix0;
  const int inst = b.g_inst[i0];
  V3 rel;
  if (inst >= 0) {
    const Xf cu = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, inst);
    const Xf pr = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, inst);
    rel = xf_from_local(pr, xf_to_local(cu, ld4(b.g_pos, i0))) - ld3(f.prev.eye);
  } else {
    rel = camera_ray(f.cam, cx, cy);
  }
  const float z = vdot(rel, ld3(f.prev.w));
  bool have = false;
  V3 hist = v3(0.f);
  float speed = 0.f;
  if (z > 0.f) {
    const float d = f.prev.d / sx;
    float uf = vdot(rel, ld3(f.prev.u)) * (d / z) + ow * 0.5f;
    float vf = oh * 0.5f - vdot(rel, ld3(f.prev.v)) * (d / z);
    if (inst >= 0) {
      uf += (X + 0.5f) - (ix0 + f.jitter_x) / sx;
      vf += (Y + 0.5f) - (iy0 + f.jitter_y) / sy;
    }
    const float x = uf - 0.5f, y = vf - 0.5f;
    if (x >= -0.5f && y >= -0.5f && x <= ow - 0.5f && y <= oh - 0.5f) {
      hist = history_catmull_rom(args.prev, ow, 0, 0, ow - 1, oh - 1, x, y);
      speed = sqrt((x - X) * (x - X) + (y - Y) * (y - Y));
      have = true;
    }
  }
  if (!have) { st4(args.out, io, cur); return; }
  V3 hy = to_ycocg(hist);
  hy = v3(fmin(fmax(hy.x, lo.x), hi.x), fmin(fmax(hy.y, lo.y), hi.y), fmin(fmax(hy.z, lo.z), hi.z));
  const int mt = b.g_mat[i0];
  const float near = (mt == MAT_METAL || mt == MAT_DIELECTRIC) ? 1.f
                                                               : f.taau_floor + (1.f - f.taau_floor) * fmin(1.f, wsum);
  const float alpha = fmin(f.taa_blend + 0.3f * fmin(speed * 0.25f, 1.f), 1.f) * near;
  st4(args.out, io, taa_blend(f, from_ycocg(hy), cur, alpha, taa_still(speed)));
}

kernel void pt_still(constant PtFrame& f_in [[buffer(0)]],
                     constant PtBuffers& b_in [[buffer(1)]],
                     uint gid [[thread_position_in_grid]]) {
  if (gid != 0u) return;
  const PtFrame f = f_in;
  const PtBuffers b = b_in;
  device ulong* st = b.still;
  const bool changed = f.still_reset != 0 || st[0] != st[2] || st[1] != st[3];
  if (changed) {
    st[4] = 0ul;
    st[5] = ulong(max(f.converge_delay, 0));
  } else {
    st[4] += 1ul;
  }
  st[2] = st[0];
  st[3] = st[1];
}

kernel void pt_converge(constant PtFrame& f_in [[buffer(0)]],
                        constant PtBuffers& b_in [[buffer(1)]],
                        constant PtConvergeArgs& args [[buffer(2)]],
                        uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  if (i >= args.count) return;
  const PtFrame f = f_in;
  const PtBuffers b = b_in;
  long still = long(b.still[4]);
  if (f.vp_tiles > 0) {
    if (pixel_frozen(f, b, i)) return;
    const int t = b.tile_of[i];
    still = t < 0 ? 0L : min(still, long(b.tile_info[24 * t + 20]));
  }
  const long n = still - long(b.still[5]);
  const V3 c = ld4(args.taa, i);
  if (n <= 0L) { st4(args.mean, i, c); return; }
  const float k = float(min(n + 1L, 1L << 22));
  const V3 m = ld4(args.mean, i);
  st4(args.mean, i, m + (c - m) * (1.f / k));
}

inline V3 heat(float t) {
  t = fmin(fmax(t, 0.f), 1.f);
  const V3 k[5] = {v3(0.05f, 0.05f, 0.6f), v3(0.f, 0.7f, 0.9f), v3(0.1f, 0.8f, 0.1f), v3(1.f, 0.9f, 0.f),
                   v3(0.9f, 0.1f, 0.05f)};
  const float x = t * 4.f;
  const int a = min(int(x), 3);
  return k[a] + (k[a + 1] - k[a]) * (x - a);
}

#define VIEW_IMAGE 0
#define VIEW_ALBEDO 1
#define VIEW_NORMAL 2
#define VIEW_DEPTH 3
#define VIEW_DIFFUSE 4
#define VIEW_SPECULAR 5
#define VIEW_NOISY 6
#define VIEW_HISTORY 7
#define VIEW_VARIANCE 8
#define VIEW_MATERIAL 9
#define VIEW_COAT 10

kernel void pt_composite(constant PtFrame& f_in [[buffer(0)]],
                         constant PtBuffers& b_in [[buffer(1)]],
                         constant PtCompositeArgs& args [[buffer(2)]],
                         uint gid [[thread_position_in_grid]]) {
  const int io = int(gid);
  const int ow = args.ow, oh = args.oh;
  if (io >= ow * oh) return;
  PtFrame f = f_in;
  const PtBuffers b = b_in;
  const int px = io % ow, py = io / ow;
  const int tx = min(int((px + 0.5f) * f.width / ow), f.width - 1);
  const int ty = min(int((py + 0.5f) * f.height / oh), f.height - 1);
  const int i = ty * f.width + tx;
  const int mt = b.g_mat[i];
  const int o = (oh - 1 - py) * ow + px;
  PtCamera cam = f.cam;
  float m10 = f.proj_m10, m14 = f.proj_m14;
  if (f.vp_tiles > 0) {
    const int t = b.tile_of[i];
    if (t < 0) {
      args.out_rgba[o] = 0u;
      if (args.out_depth) args.out_depth[o] = 1.f;
      return;
    }
    cam = b.tile_cam[t];
    m10 = b.tile_proj[2 * t];
    m14 = b.tile_proj[2 * t + 1];
    const int set = b.tile_info[24 * t + 21];
    if (set >= 0 && b.tile_looks) {
      f.exposure = b.tile_looks[set].exposure;
      f.tonemap = b.tile_looks[set].tonemap;
      f.contrast = b.tile_looks[set].contrast;
      f.saturation = b.tile_looks[set].saturation;
    }
  }
  V3 lin = ld4(args.color, io);
  bool tonemapped = true;
  if (f.view == VIEW_ALBEDO) {
    lin = ld4(b.g_albedo, i);
    tonemapped = false;
  } else if (f.view == VIEW_NORMAL) {
    lin = mt >= 0 ? ld4(b.g_norm, i) * 0.5f + v3(0.5f) : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_DEPTH) {
    const float near = m14 / (m10 - 1.f);
    const float z = mt >= 0 ? fmax(vdot(ld4(b.g_pos, i) - ld3(cam.eye), ld3(cam.w)), 0.f) : 1e30f;
    lin = v3(1.f - z / (z + 100.f * fabs(near)));
    tonemapped = false;
  } else if (f.view == VIEW_DIFFUSE) {
    lin = mt == MAT_LAMBERTIAN ? ld4(args.diff, i) : v3(0.f);
  } else if (f.view == VIEW_SPECULAR) {
    lin = mt >= 0 ? ld4(args.spec, i) : v3(0.f);
  } else if (f.view == VIEW_NOISY) {
    lin = ld4(b.g_albedo, i);
    if (mt == MAT_LAMBERTIAN) lin = mul(lin, ld4(b.curr_diff, i)) + ld4(b.curr_spec, i);
    else if (mt >= 0) lin = ld4(b.curr_spec, i);
  } else if (f.view == VIEW_HISTORY) {
    lin = mt >= 0 ? heat(b.hist_len[i] / fmax(f.history_frames, 1.f)) : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_VARIANCE) {
    const float l = luminance(ld4(args.diff, i));
    lin = mt == MAT_LAMBERTIAN ? heat(sqrt(b.var[i]) / fmax(l, 1e-3f)) : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_MATERIAL) {
    const V3 m[4] = {v3(0.5f), v3(0.9f, 0.7f, 0.2f), v3(0.3f, 0.6f, 1.f), v3(1.f)};
    lin = mt >= 0 && mt < 4 ? m[mt] : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_COAT) {
    lin = b.g_coat[i] > 0.f ? heat(b.g_coat[i] * 4.f) : v3(0.f);
    tonemapped = false;
  }
  if (tonemapped) {
    lin = lin * f.exposure;
    if (f.tonemap == TONEMAP_ACES) {
      lin = v3(aces(lin.x), aces(lin.y), aces(lin.z));
    } else if (f.tonemap == TONEMAP_REINHARD) {
      lin = v3(fmax(lin.x, 0.f), fmax(lin.y, 0.f), fmax(lin.z, 0.f));
      lin = lin / (1.f + maxc(lin));
    }
  }
  V3 sc = v3(linear_to_srgb(lin.x), linear_to_srgb(lin.y), linear_to_srgb(lin.z));
  if (tonemapped && (f.contrast != 1.f || f.saturation != 1.f)) {
    sc = v3(fmin(fmax(0.5f + (sc.x - 0.5f) * f.contrast, 0.f), 1.f),
            fmin(fmax(0.5f + (sc.y - 0.5f) * f.contrast, 0.f), 1.f),
            fmin(fmax(0.5f + (sc.z - 0.5f) * f.contrast, 0.f), 1.f));
    const float luma = 0.299f * sc.x + 0.587f * sc.y + 0.114f * sc.z;
    sc = v3(luma) + (sc - v3(luma)) * f.saturation;
  }
  args.out_rgba[o] = srgb_byte(sc.x) | (srgb_byte(sc.y) << 8) | (srgb_byte(sc.z) << 16) | (255u << 24);
  if (args.out_depth) {
    float depth = 1.f;
    if (f.write_depth != 0 && mt >= 0) {
      const float z = fmax(vdot(ld4(b.g_pos, i) - ld3(cam.eye), ld3(cam.w)), 1e-12f);
      depth = fmin(fmax(0.5f * (m14 / z - m10) + 0.5f, 0.f), 1.f);
    }
    args.out_depth[o] = depth;
  }
}
)TINYPT",

// ---------------------------------------------------------------------------
// BVH construction: bounds, Morton codes, radix sort, Karras, bottom-up refit
// ---------------------------------------------------------------------------
R"TINYPT(
inline uint float_flip(float f) {
  const uint u = as_type<uint>(f);
  return (u & 0x80000000u) ? ~u : (u | 0x80000000u);
}
inline float float_unflip(uint u) {
  return as_type<float>((u & 0x80000000u) ? (u & 0x7fffffffu) : ~u);
}
inline void empty_box(device float* o) {
  o[0] = o[1] = o[2] = PT_INF;
  o[3] = o[4] = o[5] = -PT_INF;
}

kernel void pt_triangle_boxes(constant PtTriBoxesArgs& args [[buffer(0)]],
                              uint gid [[thread_position_in_grid]]) {
  const int k = int(gid);
  if (k >= args.n) return;
  device const int* tv = args.tri_vertices + 3 * (args.first + k);
  const V3 a = ld3(args.vertices + 9 * tv[0]), b = ld3(args.vertices + 9 * tv[1]), c = ld3(args.vertices + 9 * tv[2]);
  device float* o = args.boxes + 6 * k;
  o[0] = fmin(fmin(a.x, b.x), c.x); o[1] = fmin(fmin(a.y, b.y), c.y); o[2] = fmin(fmin(a.z, b.z), c.z);
  o[3] = fmax(fmax(a.x, b.x), c.x); o[4] = fmax(fmax(a.y, b.y), c.y); o[5] = fmax(fmax(a.z, b.z), c.z);
}

kernel void pt_blas_leaf_boxes(constant PtBlasLeafArgs& args [[buffer(0)]],
                               uint gid [[thread_position_in_grid]]) {
  const int k = int(gid);
  if (k >= args.count) return;
  const int node = args.leaves[k];
  const int tri = args.prim[node];
  device const int* tv = args.tri_vertices + 3 * tri;
  const V3 a = ld3(args.vertices + 9 * tv[0]), b = ld3(args.vertices + 9 * tv[1]), c = ld3(args.vertices + 9 * tv[2]);
  device float* o = args.box + 6 * node;
  o[0] = fmin(fmin(a.x, b.x), c.x); o[1] = fmin(fmin(a.y, b.y), c.y); o[2] = fmin(fmin(a.z, b.z), c.z);
  o[3] = fmax(fmax(a.x, b.x), c.x); o[4] = fmax(fmax(a.y, b.y), c.y); o[5] = fmax(fmax(a.z, b.z), c.z);
  const V3 e1 = b - a, e2 = c - a;
  device float4* q = reinterpret_cast<device float4*>(args.packed) + 4 * node;
  q[0] = float4(a.x, a.y, a.z, e1.x);
  q[1] = float4(e1.y, e1.z, e2.x, e2.y);
  q[2] = float4(e2.z, as_type<float>(tri), 0.f, 0.f);
}

kernel void pt_instance_boxes(constant PtScene& s_in [[buffer(0)]],
                              device float* boxes [[buffer(1)]],
                              uint gid [[thread_position_in_grid]]) {
  const int slot = int(gid);
  const PtScene s = s_in;
  if (slot >= s.num_instances) return;
  device float* o = boxes + 6 * slot;
  const int shape = s.inst_shape[slot];
  const float4 col = reinterpret_cast<device const float4*>(s.inst_color)[slot];
  if (shape < 0 || !(col.w > 0.f)) { empty_box(o); return; }
  device const PtShape& sh = s.shapes[shape];
  V3 lo, hi;
  if (sh.kind == KIND_SPHERE) {
    lo = v3(-0.5f); hi = v3(0.5f);
  } else {
    if (sh.num_tris <= 0) { empty_box(o); return; }
    device const float* rb = s.blas_box + 6 * sh.node_offset;
    lo = ld3(rb); hi = ld3(rb + 3);
    if (!(lo.x <= hi.x)) { empty_box(o); return; }
  }
  const Xf x = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, slot);
  const V3 c = mul((lo + hi) * 0.5f, x.s), e = vabs(mul((hi - lo) * 0.5f, x.s));
  const V3 r0 = qrot(x.q, v3(1.f, 0.f, 0.f)), r1 = qrot(x.q, v3(0.f, 1.f, 0.f)), r2 = qrot(x.q, v3(0.f, 0.f, 1.f));
  const V3 we = vabs(r0) * e.x + vabs(r1) * e.y + vabs(r2) * e.z;
  const V3 wc = qrot(x.q, c) + x.p;
  o[0] = wc.x - we.x; o[1] = wc.y - we.y; o[2] = wc.z - we.z;
  o[3] = wc.x + we.x; o[4] = wc.y + we.y; o[5] = wc.z + we.z;
}

kernel void pt_moving(constant PtScene& s_in [[buffer(0)]],
                      constant PtMovingArgs& args [[buffer(1)]],
                      uint gid [[thread_position_in_grid]]) {
  const int slot = int(gid);
  const PtScene s = s_in;
  if (slot >= s.num_instances) return;
  device const float* bx = args.boxes + 6 * slot;
  if (!(bx[0] <= bx[3])) return;
  const Xf cur = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, slot);
  const Xf pr = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, slot);
  V3 lo = ld3(bx), hi = ld3(bx + 3);
  const float size = vlength(hi - lo);
  const float turn = fabs(cur.q.x * pr.q.x + cur.q.y * pr.q.y + cur.q.z * pr.q.z + cur.q.w * pr.q.w);
  const bool moved = vlength(cur.p - pr.p) > 0.002f * size || turn < 0.9999985f ||
                     vlength(cur.s - pr.s) > 1e-4f * vlength(cur.s);
  if (!moved) return;
  const int shape = s.inst_shape[slot];
  device const PtShape& sh = s.shapes[shape];
  V3 llo = v3(-0.5f), lhi = v3(0.5f);
  if (sh.kind != KIND_SPHERE) {
    device const float* rb = s.blas_box + 6 * sh.node_offset;
    llo = ld3(rb);
    lhi = ld3(rb + 3);
  }
  const V3 c = mul((llo + lhi) * 0.5f, pr.s), e = vabs(mul((lhi - llo) * 0.5f, pr.s));
  const V3 r0 = qrot(pr.q, v3(1.f, 0.f, 0.f)), r1 = qrot(pr.q, v3(0.f, 1.f, 0.f)), r2 = qrot(pr.q, v3(0.f, 0.f, 1.f));
  const V3 we = vabs(r0) * e.x + vabs(r1) * e.y + vabs(r2) * e.z;
  const V3 wc = qrot(pr.q, c) + pr.p;
  const V3 plo = wc - we, phi = wc + we;
  const float pad = 0.5f * fmax(fmax(hi.x - lo.x, hi.y - lo.y), hi.z - lo.z);
  const int k = atomic_fetch_add_explicit(reinterpret_cast<device atomic_int*>(args.count), 1, memory_order_relaxed);
  if (k >= PT_MAX_MOVING) return;
  device float* o = args.out + 13 * k;
  o[0] = lo.x - pad; o[1] = lo.y - pad; o[2] = lo.z - pad;
  o[3] = hi.x + pad; o[4] = hi.y + pad; o[5] = hi.z + pad;
  o[6] = plo.x - pad; o[7] = plo.y - pad; o[8] = plo.z - pad;
  o[9] = phi.x + pad; o[10] = phi.y + pad; o[11] = phi.z + pad;
  o[12] = float(slot);
}

kernel void pt_tri_lights(constant PtScene& s_in [[buffer(0)]],
                          constant PtTriLightsArgs& args [[buffer(1)]],
                          uint gid [[thread_position_in_grid]]) {
  const int k = int(gid);
  if (k >= args.count) return;
  const PtScene s = s_in;
  const int slot = args.ids[2 * k], tri = args.ids[2 * k + 1];
  const Xf x = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, slot);
  V3 a, b, c;
  tri_points(s, tri, a, b, c);
  a = xf_from_local(x, a);
  b = xf_from_local(x, b);
  c = xf_from_local(x, c);
  const V3 e1 = b - a, e2 = c - a;
  const float area = 0.5f * vlength(vcross(e1, e2));
  const V3 emit = ld3(s.shapes[s.inst_shape[slot]].emission);
  const float4 col = reinterpret_cast<device const float4*>(s.inst_color)[slot];
  device float* o = args.out + 16 * k;
  o[0] = a.x; o[1] = a.y; o[2] = a.z; o[3] = e1.x; o[4] = e1.y; o[5] = e1.z; o[6] = e2.x; o[7] = e2.y; o[8] = e2.z;
  o[9] = emit.x; o[10] = emit.y; o[11] = emit.z;
  o[12] = area;
  o[13] = (col.w > 0.f && area > 0.f) ? luminance(emit) * area : 0.f;
  o[14] = float(slot); o[15] = float(s.shapes[s.inst_shape[slot]].single_sided_emission);
}

#define PT_CDF_THREADS 1024
kernel void pt_tri_light_cdf(constant PtCdfArgs& args [[buffer(0)]],
                             uint tid [[thread_position_in_threadgroup]]) {
  threadgroup float part[PT_CDF_THREADS];
  const int t = int(tid);
  const int count = args.count;
  const int chunk = (count + PT_CDF_THREADS - 1) / PT_CDF_THREADS;
  const int lo = min(t * chunk, count), hi = min(lo + chunk, count);
  float sum = 0.f;
  for (int k = lo; k < hi; ++k) sum += args.lights[16 * k + 13];
  part[t] = sum;
  threadgroup_barrier(mem_flags::mem_threadgroup);
  for (int off = 1; off < PT_CDF_THREADS; off <<= 1) {
    const float add = t >= off ? part[t - off] : 0.f;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    part[t] += add;
    threadgroup_barrier(mem_flags::mem_threadgroup);
  }
  float run = t > 0 ? part[t - 1] : 0.f;
  for (int k = lo; k < hi; ++k) {
    run += args.lights[16 * k + 13];
    args.cdf[k] = run;
  }
}

inline float tile_light_power(device const float* lights, device const uint* vis, int k) {
  const int slot = int(lights[16 * k + 14]);
  return ((vis[slot >> 5] >> (slot & 31)) & 1u) ? lights[16 * k + 13] : 0.f;
}

kernel void pt_tile_light_cdf(constant PtCdfArgs& args [[buffer(0)]],
                              uint tid [[thread_position_in_threadgroup]],
                              uint bid [[threadgroup_position_in_grid]]) {
  threadgroup float part[PT_CDF_THREADS];
  device const uint* v = args.vis + ulong(bid) * ulong(args.words);
  device float* out = args.cdf + ulong(bid) * ulong(args.count);
  const int t = int(tid);
  const int count = args.count;
  const int chunk = (count + PT_CDF_THREADS - 1) / PT_CDF_THREADS;
  const int lo = min(t * chunk, count), hi = min(lo + chunk, count);
  float sum = 0.f;
  for (int k = lo; k < hi; ++k) sum += tile_light_power(args.lights, v, k);
  part[t] = sum;
  threadgroup_barrier(mem_flags::mem_threadgroup);
  for (int off = 1; off < PT_CDF_THREADS; off <<= 1) {
    const float add = t >= off ? part[t - off] : 0.f;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    part[t] += add;
    threadgroup_barrier(mem_flags::mem_threadgroup);
  }
  float run = t > 0 ? part[t - 1] : 0.f;
  for (int k = lo; k < hi; ++k) {
    run += tile_light_power(args.lights, v, k);
    out[k] = run;
  }
}

kernel void pt_bounds_init(device uint* bounds [[buffer(0)]],
                           uint tid [[thread_position_in_threadgroup]]) {
  if (tid < 3u) { bounds[tid] = 0xffffffffu; bounds[3u + tid] = 0u; }
}

kernel void pt_centroid_bounds(constant PtCentroidArgs& args [[buffer(0)]],
                               uint gid [[thread_position_in_grid]],
                               uint tid [[thread_position_in_threadgroup]]) {
  const int k = int(gid);
  uint lo[3] = {0xffffffffu, 0xffffffffu, 0xffffffffu}, hi[3] = {0u, 0u, 0u};
  if (k < args.n) {
    device const float* b = args.boxes + 6 * k;
    if (b[0] <= b[3]) {
      for (int a = 0; a < 3; ++a) {
        const uint c = float_flip(0.5f * (b[a] + b[3 + a]));
        lo[a] = c; hi[a] = c;
      }
    }
  }
  for (ushort off = 16; off > 0; off >>= 1) {
    for (int a = 0; a < 3; ++a) {
      lo[a] = min(lo[a], simd_shuffle_xor(lo[a], off));
      hi[a] = max(hi[a], simd_shuffle_xor(hi[a], off));
    }
  }
  if ((tid & 31u) == 0u) {
    device atomic_uint* ba = reinterpret_cast<device atomic_uint*>(args.bounds);
    for (int a = 0; a < 3; ++a) {
      if (lo[a] != 0xffffffffu) atomic_fetch_min_explicit(ba + a, lo[a], memory_order_relaxed);
      if (hi[a] != 0u) atomic_fetch_max_explicit(ba + 3 + a, hi[a], memory_order_relaxed);
    }
  }
}

inline uint expand_bits(uint v) {
  v = (v * 0x00010001u) & 0xFF0000FFu;
  v = (v * 0x00000101u) & 0x0F00F00Fu;
  v = (v * 0x00000011u) & 0xC30C30C3u;
  v = (v * 0x00000005u) & 0x49249249u;
  return v;
}

kernel void pt_morton(constant PtMortonArgs& args [[buffer(0)]],
                      uint gid [[thread_position_in_grid]]) {
  const int k = int(gid);
  if (k >= args.n) return;
  args.vals[k] = uint(k);
  device const float* b = args.boxes + 6 * k;
  if (!(b[0] <= b[3])) { args.keys[k] = 0xffffffffu; return; }
  uint code = 0u;
  for (int a = 0; a < 3; ++a) {
    const float lo = float_unflip(args.bounds[a]), hi = float_unflip(args.bounds[3 + a]);
    const float c = 0.5f * (b[a] + b[3 + a]);
    const float t = hi > lo ? (c - lo) / (hi - lo) : 0.5f;
    const uint q = uint(fmin(fmax(t * 1024.f, 0.f), 1023.f));
    code |= expand_bits(q) << (2 - a);
  }
  args.keys[k] = code;
}

#define RS_THREADS 256
#define RS_ITEMS 16
#define RS_TILE (RS_THREADS * RS_ITEMS)

kernel void pt_rs_histogram(constant PtRsHistArgs& args [[buffer(0)]],
                            uint tid [[thread_position_in_threadgroup]],
                            uint bid [[threadgroup_position_in_grid]],
                            uint gdim [[threadgroups_per_grid]]) {
  threadgroup atomic_uint h[256];
  atomic_store_explicit(&h[tid], 0u, memory_order_relaxed);
  threadgroup_barrier(mem_flags::mem_threadgroup);
  const int base = int(bid) * RS_TILE;
  for (int k = 0; k < RS_ITEMS; ++k) {
    const int i = base + k * RS_THREADS + int(tid);
    if (i < args.n) atomic_fetch_add_explicit(&h[(args.keys[i] >> args.shift) & 255u], 1u, memory_order_relaxed);
  }
  threadgroup_barrier(mem_flags::mem_threadgroup);
  args.hist[tid * gdim + bid] = atomic_load_explicit(&h[tid], memory_order_relaxed);
}

kernel void pt_rs_scan(constant PtRsScanArgs& args [[buffer(0)]],
                       uint tid [[thread_position_in_threadgroup]]) {
  threadgroup uint sums[1024];
  const int t = int(tid);
  const int count = args.count;
  const int per = (count + 1023) / 1024;
  const int begin = min(t * per, count), end = min(begin + per, count);
  uint sum = 0u;
  for (int k = begin; k < end; ++k) sum += args.data[k];
  sums[t] = sum;
  threadgroup_barrier(mem_flags::mem_threadgroup);
  for (int off = 1; off < 1024; off <<= 1) {
    const uint v = t >= off ? sums[t - off] : 0u;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    sums[t] += v;
    threadgroup_barrier(mem_flags::mem_threadgroup);
  }
  uint run = t > 0 ? sums[t - 1] : 0u;
  for (int k = begin; k < end; ++k) {
    const uint x = args.data[k];
    args.data[k] = run;
    run += x;
  }
}

kernel void pt_rs_scatter(constant PtRsScatterArgs& args [[buffer(0)]],
                          uint tid [[thread_position_in_threadgroup]],
                          uint bid [[threadgroup_position_in_grid]],
                          uint gdim [[threadgroups_per_grid]]) {
  threadgroup uint digit_base[256];
  threadgroup uint warp_count[8][256];
  const uint t = tid, lane = t & 31u, warp = t >> 5;
  digit_base[t] = args.hist[t * gdim + bid];
  const int base = int(bid) * RS_TILE;
  for (int k = 0; k < RS_ITEMS; ++k) {
    for (int w = 0; w < 8; ++w) warp_count[w][t] = 0u;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    const int i = base + k * RS_THREADS + int(t);
    const bool valid = i < args.n;
    const uint key = valid ? args.keys_in[i] : 0u;
    const uint digit = (key >> args.shift) & 255u;
    const uint valid_mask = uint(simd_vote::vote_t(simd_ballot(valid)));
    uint peers = valid_mask;
    for (uint bit = 0u; bit < 8u; ++bit) {
      const bool bset = ((digit >> bit) & 1u) != 0u;
      const uint bmask = uint(simd_vote::vote_t(simd_ballot(bset)));
      peers &= bset ? bmask : ~bmask;
    }
    const uint rank = popcount(peers & ((1u << lane) - 1u));
    if (valid && rank == 0u) warp_count[warp][digit] = popcount(peers);
    threadgroup_barrier(mem_flags::mem_threadgroup);
    uint run = 0u;
    for (int w = 0; w < 8; ++w) {
      const uint c = warp_count[w][t];
      warp_count[w][t] = run;
      run += c;
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (valid) {
      const uint dst = digit_base[digit] + warp_count[warp][digit] + rank;
      args.keys_out[dst] = key;
      args.vals_out[dst] = args.vals_in[i];
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);
    digit_base[t] += run;
    threadgroup_barrier(mem_flags::mem_threadgroup);
  }
}

inline int pt_delta(device const uint* keys, int n, int i, int j) {
  if (j < 0 || j >= n) return -1;
  const uint a = keys[i], b = keys[j];
  if (a == b) return 32 + int(clz(uint(i ^ j)));
  return int(clz(a ^ b));
}

kernel void pt_karras(constant PtKarrasArgs& args [[buffer(0)]],
                      uint gid [[thread_position_in_grid]]) {
  const int i = int(gid);
  const int n = args.n, base = args.base;
  if (i >= n - 1) return;
  const int d = (pt_delta(args.keys, n, i, i + 1) - pt_delta(args.keys, n, i, i - 1)) >= 0 ? 1 : -1;
  const int dmin = pt_delta(args.keys, n, i, i - d);
  int lmax = 2;
  while (pt_delta(args.keys, n, i, i + lmax * d) > dmin) lmax <<= 1;
  int l = 0;
  for (int t = lmax >> 1; t >= 1; t >>= 1) {
    if (pt_delta(args.keys, n, i, i + (l + t) * d) > dmin) l += t;
  }
  const int j = i + l * d;
  const int dnode = pt_delta(args.keys, n, i, j);
  int s = 0, t = l;
  do {
    t = (t + 1) >> 1;
    if (pt_delta(args.keys, n, i, i + (s + t) * d) > dnode) s += t;
  } while (t > 1);
  const int gamma = i + s * d + min(d, 0);
  const int first_leaf = base + n - 1;
  const int left = min(i, j) == gamma ? first_leaf + gamma : base + gamma;
  const int right = max(i, j) == gamma + 1 ? first_leaf + gamma + 1 : base + gamma + 1;
  args.child[2 * (base + i)] = left;
  args.child[2 * (base + i) + 1] = right;
  args.parent[left] = base + i;
  args.parent[right] = base + i;
}

kernel void pt_leaves(constant PtLeavesArgs& args [[buffer(0)]],
                      uint gid [[thread_position_in_grid]]) {
  const int j = int(gid);
  if (j >= args.n) return;
  const int node = args.base + args.n - 1 + j;
  const int p = int(args.vals[j]);
  args.prim[node] = args.prim_offset + p;
  for (int a = 0; a < 6; ++a) args.box[6 * node + a] = args.prim_boxes[6 * p + a];
}

// Device-coherent bottom-up BVH refit using atomic loads/stores on box floats
// plus device-scope fences around the parent visit counter.
kernel void pt_refit(constant PtRefitArgs& args [[buffer(0)]],
                     uint gid [[thread_position_in_grid]]) {
  const int k = int(gid);
  if (k >= args.count) return;
  int node = args.leaves ? args.leaves[k] : args.first_leaf + k;
  int p = args.parent[node];
  device atomic_int* flags_a = reinterpret_cast<device atomic_int*>(args.flags);
  device atomic_uint* box_a = reinterpret_cast<device atomic_uint*>(args.box);
  while (p >= 0) {
    atomic_thread_fence(mem_flags::mem_device, memory_order_seq_cst, thread_scope_device);
    if (atomic_fetch_add_explicit(flags_a + p, 1, memory_order_relaxed) == 0) return;
    atomic_thread_fence(mem_flags::mem_device, memory_order_seq_cst, thread_scope_device);
    const int c0 = args.child[2 * p], c1 = args.child[2 * p + 1];
    float a[6], b[6];
    for (int c = 0; c < 6; ++c) {
      a[c] = as_type<float>(atomic_load_explicit(box_a + 6 * c0 + c, memory_order_relaxed));
      b[c] = as_type<float>(atomic_load_explicit(box_a + 6 * c1 + c, memory_order_relaxed));
    }
    for (int c = 0; c < 3; ++c) {
      atomic_store_explicit(box_a + 6 * p + c, as_type<uint>(fmin(a[c], b[c])), memory_order_relaxed);
      atomic_store_explicit(box_a + 6 * p + 3 + c, as_type<uint>(fmax(a[3 + c], b[3 + c])), memory_order_relaxed);
    }
    if (args.packed) {
      device float4* q = reinterpret_cast<device float4*>(args.packed) + 4 * p;
      q[0] = float4(a[0], a[1], a[2], a[3]);
      q[1] = float4(a[4], a[5], b[0], b[1]);
      q[2] = float4(b[2], b[3], b[4], b[5]);
      q[3] = float4(as_type<float>(c0), as_type<float>(c1), 0.f, 0.f);
    }
    p = args.parent[p];
  }
}
)TINYPT",
};

#endif  // TINY_PATH_TRACER_METAL_H
