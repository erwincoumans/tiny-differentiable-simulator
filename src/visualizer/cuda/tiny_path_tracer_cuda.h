#ifndef TINY_PATH_TRACER_CUDA_H
#define TINY_PATH_TRACER_CUDA_H

// The CUDA kernels of TinyPathTracer (tiny_path_tracer.h), compiled at run
// time with NVRTC (src/utils/kernel_nvrtc.hpp): no CUDA toolkit is needed to
// build. The source comes in pieces (MSVC limits the length of a string
// literal); tiny_path_tracer.cpp puts tiny_pt_shared_source
// (tiny_path_tracer_shared.h) in front of them.
//
// Each frame:
//   bvh     the shapes' triangle BVHs refitted to the vertex buffer, the
//           instances' BVH rebuilt (LBVH: Morton codes, a radix sort,
//           Karras' hierarchy, bottom-up bounds)
//   1.      G-buffer: one jittered camera ray per pixel
//   2.      SHARC, a spatial hash radiance cache, updated from a sixteenth of
//           the output's pixels (at most 2^17 paths); it stores what a white
//           surface reflects, so that a query multiplies in the (textured)
//           albedo where it lands
//   3.      ReSTIR DI for a quad lamp
//   4.      shading: direct light, one diffuse bounce into the cache or the
//           sky, up to 8 bounces through metal and glass
//   5.      SVGF temporal accumulation, reprojected through each instance's
//           motion and the camera's
//   6.      four a-trous passes, then the composite: tone mapping, sRGB and
//           OpenGL depth

static const char* const tiny_path_tracer_cuda_sources[] = {
// ---------------------------------------------------------------------------
// Basics: vectors, quaternions, instance transforms, random numbers, color
// ---------------------------------------------------------------------------
R"TINYPT(
#define PT_PI 3.14159265358979323846f
#define PT_INF __int_as_float(0x7f800000)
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
#define PT_MAX_MOVING 1024  // moving instances whose regions the denoiser tracks (pt_moving)

struct V3 { float x, y, z; };
__device__ __forceinline__ V3 v3(float x, float y, float z) { V3 r; r.x = x; r.y = y; r.z = z; return r; }
__device__ __forceinline__ V3 v3(float s) { return v3(s, s, s); }
__device__ __forceinline__ V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
__device__ __forceinline__ V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
__device__ __forceinline__ V3 operator-(V3 a) { return v3(-a.x, -a.y, -a.z); }
__device__ __forceinline__ V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
__device__ __forceinline__ V3 operator*(float s, V3 a) { return v3(a.x * s, a.y * s, a.z * s); }
__device__ __forceinline__ V3 operator/(V3 a, float s) { return v3(a.x / s, a.y / s, a.z / s); }
__device__ __forceinline__ V3 mul(V3 a, V3 b) { return v3(a.x * b.x, a.y * b.y, a.z * b.z); }
__device__ __forceinline__ V3 div(V3 a, V3 b) { return v3(a.x / b.x, a.y / b.y, a.z / b.z); }
__device__ __forceinline__ float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
__device__ __forceinline__ V3 cross(V3 a, V3 b) {
  return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
__device__ __forceinline__ float length(V3 a) { return sqrtf(dot(a, a)); }
__device__ __forceinline__ V3 normalize(V3 a) {
  const float l = length(a);
  return l > 0.f ? a / l : v3(0.f);
}
__device__ __forceinline__ V3 vabs(V3 a) { return v3(fabsf(a.x), fabsf(a.y), fabsf(a.z)); }
__device__ __forceinline__ V3 lerp3(V3 a, V3 b, float t) { return a * (1.f - t) + b * t; }
__device__ __forceinline__ float maxc(V3 a) { return fmaxf(fmaxf(a.x, a.y), a.z); }
__device__ __forceinline__ V3 ld3(const float* p) { return v3(p[0], p[1], p[2]); }
// element i of an array of 4 floats per element (16-byte aligned)
__device__ __forceinline__ V3 ld4(const float* p, int i) {
  const float4 f = reinterpret_cast<const float4*>(p)[i];
  return v3(f.x, f.y, f.z);
}
__device__ __forceinline__ void st4(float* p, int i, V3 v) {
  float4 f;
  f.x = v.x; f.y = v.y; f.z = v.z; f.w = 0.f;
  reinterpret_cast<float4*>(p)[i] = f;
}

struct Q { float x, y, z, w; };
__device__ __forceinline__ Q ldq(const float* p, int i) {
  const float4 f = reinterpret_cast<const float4*>(p)[i];
  Q q;
  const float l = sqrtf(f.x * f.x + f.y * f.y + f.z * f.z + f.w * f.w);
  if (!(l > 1e-12f)) { q.x = 0.f; q.y = 0.f; q.z = 0.f; q.w = 1.f; return q; }
  q.x = f.x / l; q.y = f.y / l; q.z = f.z / l; q.w = f.w / l;
  return q;
}
__device__ __forceinline__ V3 qrot(Q q, V3 v) {
  const V3 u = v3(q.x, q.y, q.z);
  return u * (2.f * dot(u, v)) + v * (q.w * q.w - dot(u, u)) + cross(u, v) * (2.f * q.w);
}
__device__ __forceinline__ V3 qrot_inv(Q q, V3 v) {
  q.x = -q.x; q.y = -q.y; q.z = -q.z;
  return qrot(q, v);
}

// An instance's transform, as pytinyopengl3 draws it: scale, rotate, move.
struct Xf { V3 p; Q q; V3 s; };
__device__ __forceinline__ float safe_scale(float s) {
  return fabsf(s) < 1e-12f ? (s < 0.f ? -1e-12f : 1e-12f) : s;
}
__device__ __forceinline__ Xf load_xf(const float* pos, const float* orn, const float* scale, int i) {
  Xf x;
  x.p = ld4(pos, i);
  x.q = ldq(orn, i);
  const V3 s = ld4(scale, i);
  x.s = v3(safe_scale(s.x), safe_scale(s.y), safe_scale(s.z));
  return x;
}
__device__ __forceinline__ V3 xf_to_local(const Xf& x, V3 p) { return div(qrot_inv(x.q, p - x.p), x.s); }
__device__ __forceinline__ V3 xf_dir_to_local(const Xf& x, V3 d) { return div(qrot_inv(x.q, d), x.s); }
__device__ __forceinline__ V3 xf_from_local(const Xf& x, V3 l) { return qrot(x.q, mul(l, x.s)) + x.p; }
// normals take the inverse transpose: divided by the scale going out, times it coming in
__device__ __forceinline__ V3 xf_normal_from_local(const Xf& x, V3 n) { return normalize(qrot(x.q, div(n, x.s))); }
__device__ __forceinline__ V3 xf_normal_to_local(const Xf& x, V3 n) { return mul(qrot_inv(x.q, n), x.s); }

// Warp's PCG random numbers (warp/native/rand.h)
__device__ __forceinline__ unsigned rand_pcg(unsigned state) {
  const unsigned b = state * 747796405u + 2891336453u;
  const unsigned c = ((b >> ((b >> 28u) + 4u)) ^ b) * 277803737u;
  return (c >> 22u) ^ c;
}
__device__ __forceinline__ unsigned rand_init(int seed, int offset) {
  return rand_pcg((unsigned)seed + rand_pcg((unsigned)offset));
}
__device__ __forceinline__ float randf(unsigned& state) {
  state = rand_pcg(state);
  return (state >> 8) * (1.0f / 16777216.0f);
}
// Sample n of Roberts' R2 low-discrepancy sequence, shifted by (o1, o2) (a
// pixel's own: Cranley-Patterson rotation), in fixed point (exact for any n)
__device__ __forceinline__ void r2(unsigned n, unsigned o1, unsigned o2, float& u1, float& u2) {
  u1 = ((o1 + n * 3242174889u) >> 8) * (1.0f / 16777216.0f);
  u2 = ((o2 + n * 2447445414u) >> 8) * (1.0f / 16777216.0f);
}

__device__ __forceinline__ float luminance(V3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

// Per-pixel noise that neighbouring pixels do not share and that changes
// every frame: interleaved gradient noise (Jimenez), its frames offset by the
// golden ratio (as Voxagon's blog does for blue noise), one 2D sample per
// dimension `dim`. The denoiser averages such well-spread samples much
// better than white noise.
__device__ __forceinline__ float ign(float x, float y) {
  const float f = 0.06711056f * x + 0.00583715f * y;
  const float g = 52.9829189f * (f - floorf(f));
  return g - floorf(g);
}
// A pixel's two random numbers of a dimension of its sampling, in a frame:
// interleaved gradient noise across the pixels (blue-noise-like: neighbours'
// errors cancel), each moved on each frame by its own irrational step (the
// fractional parts of the square roots of primes): no two numbers move in step
// (when they did, samples of an area light fell on fixed curves across it,
// frame after frame). For the sun's cone and the bounce's direction; area
// lights' samples use white_noise(), as interleaved gradient noise's diagonal
// structure shows as bands next to a large emitter.
__device__ __forceinline__ float noise_step(int k) {
  const int primes[16] = {2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53};
  const float r = sqrtf((float)primes[k & 15]) + 0.31830988618f * (float)(k >> 4);
  return r - floorf(r);
}
__device__ __forceinline__ void pixel_noise(int px, int py, int frame, int dim, float& a, float& b) {
  const float t = (float)(frame & 255);
  a = ign((float)(px + 37 * dim), (float)(py + 17 * dim)) + noise_step(2 * dim) * t;
  b = ign((float)(px + 59 * dim + 23), (float)(py + 101 * dim + 7)) + noise_step(2 * dim + 1) * t;
  a -= floorf(a);
  b -= floorf(b);
}
// two independent uniform numbers of a pixel, frame and dimension (a hash)
__device__ __forceinline__ void white_noise(int px, int py, int frame, int dim, float& a, float& b) {
  unsigned h = (unsigned)px * 73856093u ^ (unsigned)py * 19349663u ^ (unsigned)frame * 83492791u ^
               (unsigned)dim * 2654435761u;
  h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
  a = (h >> 8) * (1.f / 16777216.f);
  h ^= 0x9e3779b9u; h *= 0x85ebca6bu; h ^= h >> 13; h *= 0xc2b2ae35u; h ^= h >> 16;
  b = (h >> 8) * (1.f / 16777216.f);
}
__device__ __forceinline__ float srgb_to_linear(float c) {
  return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}
__device__ __forceinline__ float linear_to_srgb(float c) {
  c = fminf(fmaxf(c, 0.f), 1.f);
  return c <= 0.0031308f ? 12.92f * c : 1.055f * powf(c, 1.f / 2.4f) - 0.055f;
}
__device__ __forceinline__ unsigned srgb_byte(float s) { return (unsigned)fminf(fmaxf(s * 255.f + 0.5f, 0.f), 255.f); }
__device__ __forceinline__ unsigned linear_to_srgb_byte(float c) { return srgb_byte(linear_to_srgb(c)); }
// Narkowicz's fit of the ACES filmic curve
__device__ __forceinline__ float aces(float x) {
  return fminf(fmaxf((x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f), 0.f), 1.f);
}

__device__ __forceinline__ void make_onb(V3 n, V3& t, V3& b) {
  const V3 a = fabsf(n.x) < 0.9f ? v3(1.f, 0.f, 0.f) : v3(0.f, 1.f, 0.f);
  t = normalize(cross(n, a));
  b = cross(n, t);
}
__device__ __forceinline__ V3 sample_cosine_hemisphere(unsigned& rng, V3 n) {
  const float r1 = randf(rng), r2 = randf(rng);
  const float phi = 2.f * PT_PI * r1, sr2 = sqrtf(r2), z = sqrtf(fmaxf(0.f, 1.f - r2));
  V3 t, b;
  make_onb(n, t, b);
  return normalize(t * (cosf(phi) * sr2) + b * (sinf(phi) * sr2) + n * z);
}
__device__ __forceinline__ V3 cosine_hemisphere(float r1, float r2, V3 n) {
  const float phi = 2.f * PT_PI * r1, sr2 = sqrtf(r2), z = sqrtf(fmaxf(0.f, 1.f - r2));
  V3 t, b;
  make_onb(n, t, b);
  return normalize(t * (cosf(phi) * sr2) + b * (sinf(phi) * sr2) + n * z);
}
__device__ __forceinline__ V3 cone(float r1, float r2, V3 axis, float cos_max) {
  const float c = 1.f - r1 * (1.f - cos_max);
  const float s = sqrtf(fmaxf(0.f, 1.f - c * c)), phi = 2.f * PT_PI * r2;
  V3 t, b;
  make_onb(axis, t, b);
  return normalize(t * (cosf(phi) * s) + b * (sinf(phi) * s) + axis * c);
}
__device__ __forceinline__ V3 sample_cone(unsigned& rng, V3 axis, float cos_max) {
  const float c = 1.f - randf(rng) * (1.f - cos_max);
  const float s = sqrtf(fmaxf(0.f, 1.f - c * c)), phi = 2.f * PT_PI * randf(rng);
  V3 t, b;
  make_onb(axis, t, b);
  return normalize(t * (cosf(phi) * s) + b * (sinf(phi) * s) + axis * c);
}
__device__ __forceinline__ V3 random_unit_vec(unsigned& rng) {
  const float z = 1.f - 2.f * randf(rng);
  const float r = sqrtf(fmaxf(0.f, 1.f - z * z)), phi = 2.f * PT_PI * randf(rng);
  return v3(r * cosf(phi), r * sinf(phi), z);
}
__device__ __forceinline__ float offset_eps(const PtScene& s, V3 p) {
  return s.eps_abs + s.eps_rel * maxc(vabs(p));
}
)TINYPT",

// ---------------------------------------------------------------------------
// Rays: boxes, triangles, unit spheres, the two BVH levels, textures, surfaces
// ---------------------------------------------------------------------------
R"TINYPT(
// The slab test, with each axis' near and far planes chosen by the ray's
// direction, so that an empty box (min +inf, max -inf) is never hit.
__device__ __forceinline__ bool ray_box(const float* b, V3 o, V3 inv, float tmax, float& tnear) {
  const float t0x = ((inv.x >= 0.f ? b[0] : b[3]) - o.x) * inv.x;
  const float t1x = ((inv.x >= 0.f ? b[3] : b[0]) - o.x) * inv.x;
  const float t0y = ((inv.y >= 0.f ? b[1] : b[4]) - o.y) * inv.y;
  const float t1y = ((inv.y >= 0.f ? b[4] : b[1]) - o.y) * inv.y;
  const float t0z = ((inv.z >= 0.f ? b[2] : b[5]) - o.z) * inv.z;
  const float t1z = ((inv.z >= 0.f ? b[5] : b[2]) - o.z) * inv.z;
  const float tn = fmaxf(fmaxf(t0x, t0y), fmaxf(t0z, 0.f));
  const float tf = fminf(fminf(t1x, t1y), fminf(t1z, tmax));
  tnear = tn;
  return tn <= tf;
}

// the slab test of a box given as its 6 floats (min x y z, max x y z)
__device__ __forceinline__ bool ray_box6(float lx, float ly, float lz, float hx, float hy, float hz, V3 o, V3 inv,
                                         float tmax, float& tnear) {
  const float t0x = ((inv.x >= 0.f ? lx : hx) - o.x) * inv.x;
  const float t1x = ((inv.x >= 0.f ? hx : lx) - o.x) * inv.x;
  const float t0y = ((inv.y >= 0.f ? ly : hy) - o.y) * inv.y;
  const float t1y = ((inv.y >= 0.f ? hy : ly) - o.y) * inv.y;
  const float t0z = ((inv.z >= 0.f ? lz : hz) - o.z) * inv.z;
  const float t1z = ((inv.z >= 0.f ? hz : lz) - o.z) * inv.z;
  const float tn = fmaxf(fmaxf(t0x, t0y), fmaxf(t0z, 0.f));
  const float tf = fminf(fminf(t1x, t1y), fminf(t1z, tmax));
  tnear = tn;
  return tn <= tf;
}

// Moller-Trumbore, both sides, with the edges e1 = b - a, e2 = c - a; the hit
// is (1 - u - v) a + u b + v c
__device__ __forceinline__ bool ray_triangle_edges(V3 o, V3 d, V3 a, V3 e1, V3 e2, float tmax, float& t, float& u,
                                                   float& v) {
  const V3 p = cross(d, e2);
  const float det = dot(e1, p);
  if (det == 0.f) return false;
  const float inv = 1.f / det;
  const V3 tv = o - a;
  u = dot(tv, p) * inv;
  if (u < 0.f || u > 1.f) return false;
  const V3 q = cross(tv, e1);
  v = dot(d, q) * inv;
  if (v < 0.f || u + v > 1.f) return false;
  t = dot(e2, q) * inv;
  return t > 0.f && t < tmax;
}

// Moller-Trumbore, both sides; the hit is (1 - u - v) a + u b + v c
__device__ __forceinline__ bool ray_triangle(V3 o, V3 d, V3 a, V3 b, V3 c, float tmax, float& t, float& u,
                                             float& v) {
  const V3 e1 = b - a, e2 = c - a;
  const V3 p = cross(d, e2);
  const float det = dot(e1, p);
  if (det == 0.f) return false;
  const float inv = 1.f / det;
  const V3 tv = o - a;
  u = dot(tv, p) * inv;
  if (u < 0.f || u > 1.f) return false;
  const V3 q = cross(tv, e1);
  v = dot(d, q) * inv;
  if (v < 0.f || u + v > 1.f) return false;
  t = dot(e2, q) * inv;
  return t > 0.f && t < tmax;
}

// pytinyopengl3's unit sphere: radius 0.5, in the instance's local frame,
// where the ray's direction is not of unit length (t carries over)
__device__ __forceinline__ bool ray_unit_sphere(V3 o, V3 d, float tmax, float& t) {
  const float a = dot(d, d), b = dot(o, d), c = dot(o, o) - 0.25f;
  const float disc = b * b - a * c;
  if (!(disc >= 0.f) || a <= 0.f) return false;
  const float sq = sqrtf(disc);
  t = (-b - sq) / a;
  if (t <= 0.f) t = (-b + sq) / a;
  return t > 0.f && t < tmax;
}

struct Hit { float t; int inst; int prim; float b1, b2; };

__device__ __forceinline__ void tri_points(const PtScene& s, int tri, V3& a, V3& b, V3& c) {
  const int* tv = s.tri_vertices + 3 * tri;
  a = ld3(s.vertices + 9 * tv[0]);
  b = ld3(s.vertices + 9 * tv[1]);
  c = ld3(s.vertices + 9 * tv[2]);
}

__device__ __forceinline__ int wrap_index(int i, int n) {
  const int r = i % n;
  return r < 0 ? r + n : r;
}

// Whether the triangle's texture is opaque at the hit (u, v): an RGBA
// texture's alpha below 0.5 is a hole (nearest texel).
__device__ bool opaque_at(const PtScene& s, int tex, int tri, float u, float v) {
  const int* tv = s.tri_vertices + 3 * tri;
  const float* a = s.vertices + 9 * tv[0];
  const float* b = s.vertices + 9 * tv[1];
  const float* c = s.vertices + 9 * tv[2];
  const float w0 = 1.f - u - v;
  float tu = a[7] * w0 + b[7] * u + c[7] * v, tv_ = a[8] * w0 + b[8] * u + c[8] * v;
  const PtTexture t = s.textures[tex];
  if (t.width <= 0 || t.height <= 0) return true;
  if (!(fabsf(tu) < 1e6f)) tu = 0.f;
  if (!(fabsf(tv_) < 1e6f)) tv_ = 0.f;
  const int x = wrap_index((int)floorf(tu * t.width), t.width), y = wrap_index((int)floorf(tv_ * t.height), t.height);
  return (s.texels[t.offset + y * t.width + x] >> 24) >= 128u;
}

// A shape's BVH: internal nodes node_offset .. node_offset + n - 2, leaves
// after them, a triangle each, read from the packed nodes (blas_node): an
// internal node holds its children's boxes, a leaf its triangle, so that a
// visit reads one cache line instead of five. any: stop at the first hit
// (shadow rays). Hits in an alpha-tested texture's holes do not count.
template <bool any>
__device__ bool blas_trace(const PtScene& s, const PtShape& sh, V3 o, V3 d, Hit& hit, int inst) {
  const int n = sh.num_tris;
  if (n <= 0) return false;
  const V3 inv = v3(1.f / d.x, 1.f / d.y, 1.f / d.z);
  const int first_leaf = sh.node_offset + n - 1;
  const float4* packed = reinterpret_cast<const float4*>(s.blas_node);
  int stack[PT_STACK];
  float stack_t[PT_STACK];
  int sp = 0;
  int node = sh.node_offset;
  float tn;
  if (!ray_box(s.blas_box + 6 * node, o, inv, hit.t, tn)) return false;
  for (;;) {
    if (node >= first_leaf) {
      const float4 q0 = __ldg(packed + 4 * node), q1 = __ldg(packed + 4 * node + 1);
      const float4 q2 = __ldg(packed + 4 * node + 2);
      const int tri = __float_as_int(q2.y);
      float t, u, v;
      if (ray_triangle_edges(o, d, v3(q0.x, q0.y, q0.z), v3(q0.w, q1.x, q1.y), v3(q1.z, q1.w, q2.x), hit.t, t, u,
                             v) &&
          (!sh.alpha_test || opaque_at(s, sh.texture, tri, u, v))) {
        hit.t = t; hit.inst = inst; hit.prim = tri; hit.b1 = u; hit.b2 = v;
        if (any) return true;
      }
    } else {
      const float4 q0 = __ldg(packed + 4 * node), q1 = __ldg(packed + 4 * node + 1);
      const float4 q2 = __ldg(packed + 4 * node + 2), q3 = __ldg(packed + 4 * node + 3);
      int c0 = __float_as_int(q3.x), c1 = __float_as_int(q3.y);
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
__device__ __forceinline__ bool instance_trace(const PtScene& s, int slot, V3 ro, V3 rd, Hit& hit) {
  const int shape = s.inst_shape[slot];
  if (shape < 0) return false;
  const PtShape& sh = s.shapes[shape];
  // lamps cast no shadows, and thin panes (glass of index 1) let light through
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

// tiled rendering: whether the pixel's tile sees the instance in slot
__device__ __forceinline__ bool instance_visible(const PtScene& s, int slot) {
  return !s.tile_mask || ((s.tile_mask[slot >> 5] >> (slot & 31)) & 1u) != 0u;
}

// The instances' BVH: internal nodes 0 .. n - 2, leaves after them. (With
// tiles, one BVH for all of them: the instances a tile does not see are
// skipped.)
template <bool any>
__device__ bool tlas_trace(const PtScene& s, V3 ro, V3 rd, Hit& hit) {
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

__device__ __forceinline__ Hit trace_closest(const PtScene& s, V3 ro, V3 rd) {
  Hit hit;
  hit.t = 1e30f; hit.inst = -1; hit.prim = -1; hit.b1 = 0.f; hit.b2 = 0.f;
  tlas_trace<false>(s, ro, rd, hit);
  return hit;
}

// whether anything but a lamp lies along the ray within max_dist
__device__ __forceinline__ bool trace_shadow(const PtScene& s, V3 ro, V3 rd, float max_dist) {
  Hit hit;
  hit.t = max_dist; hit.inst = -1; hit.prim = -1; hit.b1 = 0.f; hit.b2 = 0.f;
  return tlas_trace<true>(s, ro, rd, hit);
}

// Textures as pytinyopengl3 samples them: repeating, bilinear (or nearest),
// rows from v = 0 up; the texels are sRGB, filtered here in linear.
template<bool linear>
__device__ __forceinline__ V3 texel(const PtScene& s, const PtTexture& t, int x, int y) {
  const unsigned c = s.texels[t.offset + y * t.width + x];
  if (linear) return v3(c & 255u, (c >> 8) & 255u, (c >> 16) & 255u) * (1.f / 255.f);
  return v3(s.srgb_lut[c & 255u], s.srgb_lut[(c >> 8) & 255u], s.srgb_lut[(c >> 16) & 255u]);
}
template<bool linear = false>
__device__ V3 sample_texture(const PtScene& s, int tex, float u, float v) {
  const PtTexture t = s.textures[tex];
  if (t.width <= 0 || t.height <= 0) return v3(1.f);
  if (!(fabsf(u) < 1e6f)) u = 0.f;
  if (!(fabsf(v) < 1e6f)) v = 0.f;
  float x = u * t.width, y = v * t.height;
  if (t.filter == 0) {
    return texel<linear>(s, t, wrap_index((int)floorf(x), t.width), wrap_index((int)floorf(y), t.height));
  }
  x -= 0.5f;
  y -= 0.5f;
  const float fx0 = floorf(x), fy0 = floorf(y);
  const float fx = x - fx0, fy = y - fy0;
  const int x0 = wrap_index((int)fx0, t.width), x1 = wrap_index((int)fx0 + 1, t.width);
  const int y0 = wrap_index((int)fy0, t.height), y1 = wrap_index((int)fy0 + 1, t.height);
  return lerp3(lerp3(texel<linear>(s, t, x0, y0), texel<linear>(s, t, x1, y0), fx),
               lerp3(texel<linear>(s, t, x0, y1), texel<linear>(s, t, x1, y1), fx), fy);
}

// What a hit point is: ng and ns, the geometric and the shading normal, point
// out of the surface (by the triangle's winding and its vertex normals; a
// sphere's outward); the albedo is the instance's color (sRGB, made linear)
// times the shape's texture.
struct Surf { V3 p, ng, ns, albedo; int mat; float param; V3 emission, tangent; float roughness; };

// Only meshes with tangent-space data use the extra float4 stream.
__device__ __noinline__ V3 map_normal(const PtScene& s, const PtShape& sh, const Hit& h, const Xf& x,
                                     float u, float v, V3& n) {
  const int* tv = s.tri_vertices + 3 * h.prim;
  const float* t = s.surface_data + sh.tangent_offset;
  const float* a = t + 4 * (tv[0] - sh.vertex_offset);
  const float* b = t + 4 * (tv[1] - sh.vertex_offset);
  const float* c = t + 4 * (tv[2] - sh.vertex_offset);
  const V3 local = ld3(a) * (1.f - h.b1 - h.b2) + ld3(b) * h.b1 + ld3(c) * h.b2;
  const V3 world = qrot(x.q, mul(local, x.s));
  const V3 T = normalize(world - n * dot(n, world));
  if (dot(T, T) < 0.5f) return v3(0.f);
  const V3 B = cross(n, T) * copysignf(1.f, a[3] * x.s.x * x.s.y * x.s.z);
  if (sh.normal_texture >= 0) {
    const V3 m = sample_texture<true>(s, sh.normal_texture, u, v) * 2.f - v3(1.f);
    n = normalize((T * m.x + B * m.y) * sh.normal_scale + n * fmaxf(m.z, 1e-5f));
  }
  const V3 axis = T * sh.tangent_cos + B * sh.tangent_sin;
  return normalize(axis - n * dot(n, axis));
}

__device__ Surf surface(const PtScene& s, V3 ro, V3 rd, const Hit& h) {
  Surf r;
  r.p = ro + rd * h.t;
  const PtShape& sh = s.shapes[s.inst_shape[h.inst]];
  const Xf x = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, h.inst);
  float u = 0.5f, v = 0.5f;
  if (h.prim < 0) {
    const V3 l = xf_to_local(x, r.p);
    r.ng = xf_normal_from_local(x, l);
    r.ns = r.ng;
    if (sh.texture >= 0) {
      // the UVs of pytinyopengl3's sphere mesh: latitude about local y
      const V3 dl = normalize(l);
      v = 0.5f + asinf(fminf(fmaxf(dl.y, -1.f), 1.f)) / PT_PI;
      u = atan2f(dl.z, -dl.x) / (2.f * PT_PI);
      if (u < 0.f) u += 1.f;
    }
  } else {
    const int* tv = s.tri_vertices + 3 * h.prim;
    const float* a = s.vertices + 9 * tv[0];
    const float* b = s.vertices + 9 * tv[1];
    const float* c = s.vertices + 9 * tv[2];
    const V3 pa = ld3(a), pb = ld3(b), pc = ld3(c);
    r.ng = xf_normal_from_local(x, cross(pb - pa, pc - pa));
    const float w0 = 1.f - h.b1 - h.b2;
)TINYPT",
R"TINYPT(    const V3 nl = ld3(a + 4) * w0 + ld3(b + 4) * h.b1 + ld3(c + 4) * h.b2;
    r.ns = dot(nl, nl) > 1e-20f ? xf_normal_from_local(x, nl) : r.ng;
    u = a[7] * w0 + b[7] * h.b1 + c[7] * h.b2;
    v = a[8] * w0 + b[8] * h.b1 + c[8] * h.b2;
  }
  r.tangent = v3(0.f);
  if (h.prim >= 0 && sh.tangent_offset >= 0) r.tangent = map_normal(s, sh, h, x, u, v, r.ns);
  r.roughness = sh.roughness;
  if (sh.roughness_texture >= 0)
    r.roughness *= sample_texture<true>(s, sh.roughness_texture, u, v).y;
  const float4 col = reinterpret_cast<const float4*>(s.inst_color)[h.inst];
  r.albedo = v3(srgb_to_linear(col.x), srgb_to_linear(col.y), srgb_to_linear(col.z));
  if (sh.texture >= 0) r.albedo = mul(r.albedo, sample_texture(s, sh.texture, u, v));
  r.mat = sh.material;
  r.param = sh.param;
  r.emission = sh.single_sided_emission && dot(rd, r.ng) >= 0.f ? v3(0.f) : ld3(sh.emission);
  return r;
}

// the geometric normal turned toward the ray's side, the shading normal to
// that side of the surface
__device__ __forceinline__ void face_forward(const Surf& sf, V3 rd, V3& ng, V3& ns) {
  ng = dot(rd, sf.ng) < 0.f ? sf.ng : -sf.ng;
  ns = dot(sf.ns, ng) >= 0.f ? sf.ns : -sf.ns;
}

// Spare G-buffer components: position.w = roughness, normal.w = geometric
// normal for mapped surfaces, albedo.w = the anisotropic axis. XYZ stays
// unchanged, including the previous frame's positions and shading normals.
__device__ __forceinline__ float pack_axis(V3 v) {
  const int x = (int)(v.x * 511.f + 512.f), y = (int)(v.y * 511.f + 512.f), z = (int)(v.z * 511.f + 512.f);
  return __int_as_float(x | (y << 10) | (z << 20));
}
__device__ __forceinline__ V3 unpack_axis(float p) {
  const int bits = __float_as_int(p);
  return normalize(v3(float(bits & 1023), float((bits >> 10) & 1023), float(bits >> 20)) - v3(512.f));
}
__device__ __forceinline__ V3 geometric_normal(const PtBuffers& b, int i, V3 n) {
  const float p = b.g_norm[4*i+3];
  return __float_as_int(p) ? unpack_axis(p) : n;
}
__device__ __forceinline__ float surface_fuzz(const PtBuffers& b, int i, float fallback) {
  const float r = b.g_pos[4*i+3];
  return r >= 0.f ? 2.f * r * r : fallback;
}

// A ray ending on the inside of a closed dielectric travelled h.t in it.
__device__ __forceinline__ V3 transmission(const PtShape& sh, float distance) {
  const V3 a = ld3(sh.absorption);
  return v3(__expf(-distance * a.x), __expf(-distance * a.y), __expf(-distance * a.z));
}

// Sample visible anisotropic GGX normals by stretching the view, sampling
// the projected disk, then unstretching the normal (Heitz 2018).
// With this PDF, f*cos/pdf is Fresnel times the Smith G2/G1 ratio.
__device__ __noinline__ V3 sample_ggx(const PtScene& s, const PtShape& sh, V3 rd, V3 n, V3 T,
                                    float roughness, V3& weight, unsigned& rng) {
  T = T - n * dot(n,T);
  if (dot(T,T) < 1e-6f) T = cross(n, fabsf(n.x) < 0.9f ? v3(1,0,0) : v3(0,1,0));
  T = normalize(T);
  const V3 B = cross(n,T);
  const float ay = fmaxf(0.0001f, roughness * roughness);
  const float ax = ay + (1.f - ay) * sh.anisotropy * sh.anisotropy;
  const float nv = fmaxf(1e-6f, -dot(n, rd));
  const V3 vs = v3(-ax * dot(T, rd), -ay * dot(B, rd), nv);
  const V3 v = normalize(vs);
  const V3 right = v.z < 0.99999f ? normalize(v3(-v.y, v.x, 0)) : v3(1,0,0);
  const float phi = 2.f * PT_PI * randf(rng), r = sqrtf(randf(rng));
  const float x = r * cosf(phi), blend = 0.5f * (1.f + v.z);
  const float y = blend * r * sinf(phi) + (1.f - blend) * sqrtf(fmaxf(0.f, 1.f - x*x));
  const V3 h = right*x + cross(v, right)*y + v*sqrtf(fmaxf(0.f, 1.f - x*x - y*y));
  const V3 m = normalize(T*(ax*h.x) + B*(ay*h.y) + n*fmaxf(h.z, 1e-6f));
  const float c = fminf(1.f, fmaxf(0.f, -dot(m, rd)));
  const V3 od = rd + m * (2.f*c);
  const float nl = dot(n, od);
  if (nl <= 0.f) { weight = v3(0.f); return od; }
  const float gv = length(vs) / nv;
  const float gl = length(v3(ax * dot(T, od), ay * dot(B, od), nl)) / nl;
  if (sh.film_size) {
    const float u = c * (sh.film_size - 1);
    const int j = (int)u;
    const float* lut = s.surface_data + sh.film_offset;
    weight = lerp3(ld3(lut + 3*j), ld3(lut + 3*min(j+1, sh.film_size-1)), u-j);
  } else {
    weight = lerp3(weight, v3(1.f), powf(1.f-c, 5.f));
  }
  weight = weight * ((1.f + gv)/(gv + gl));
  return od;
}

__device__ __forceinline__ V3 metal_ray(const PtScene& s, const Hit& h, const Surf& sf, V3 rd, V3 n,
                                        V3& throughput, unsigned& rng) {
  V3 weight = sf.albedo;
  V3 od;
  if (sf.roughness >= 0.f) {
    od = sample_ggx(s, s.shapes[s.inst_shape[h.inst]], rd, n, sf.tangent, sf.roughness, weight, rng);
  } else {
    od = normalize(rd - n * (2.f * dot(rd, n)) + random_unit_vec(rng) * sf.param);
  }
  throughput = mul(throughput, weight);
  return od;
}
)TINYPT",

// ---------------------------------------------------------------------------
// Lights, reprojection, the radiance cache, glass
// ---------------------------------------------------------------------------
R"TINYPT(
// Linear HDR texels in latitude/longitude order. Wrap across the seam and
// clamp at the poles. The Y-up convention puts -Z at u=0.75.
__device__ __noinline__ V3 environment_radiance(const PtScene& s, const PtLights& L, V3 d) {
  const PtTexture t = L.environment;
  if (L.up[2] > 0.f) d = v3(d.x, d.z, -d.y);
  else if (L.up[0] > 0.f) d = v3(-d.y, d.x, d.z);
  const float u = 0.5f + atan2f(-d.z, d.x) / (2.f * PT_PI) - L.env_rotation;
  const float v = acosf(fminf(1.f, fmaxf(-1.f, d.y))) / PT_PI;
  const float x = (u - floorf(u)) * t.width - 0.5f, y = v * t.height - 0.5f;
  const int ix = (int)floorf(x), iy = (int)floorf(y);
  const int x0 = ix < 0 ? t.width - 1 : ix, x1 = ix + 1 == t.width ? 0 : ix + 1;
  const float* map = s.environments + 3LL * t.offset;
  const float* a = map + 3LL * max(iy, 0) * t.width;
  const float* b = map + 3LL * min(iy + 1, t.height - 1) * t.width;
  return lerp3(lerp3(ld3(a + 3*x0), ld3(a + 3*x1), x - ix),
               lerp3(ld3(b + 3*x0), ld3(b + 3*x1), x - ix), y - iy) * L.env_scale;
}

__device__ __forceinline__ V3 sky_radiance(const PtScene& s, const PtLights& L, V3 d) {
  if (L.environment.width) return environment_radiance(s, L, d);
  const float c = dot(d, ld3(L.up));
  if (c >= 0.f) {
    const float t = sqrtf(c);
    return ld3(L.sky_horizon) * (1.f - t) + ld3(L.sky_zenith) * t;
  }
  const float t = fminf(-c * 4.f, 1.f);
  return ld3(L.sky_horizon) * (1.f - t) + ld3(L.sky_ground) * t;
}

// the sky where a camera ray or a mirror sees it: with the sun's disc
__device__ __forceinline__ V3 sky_with_sun(const PtScene& scene, const PtLights& L, V3 d) {
  V3 s = sky_radiance(scene, L, d);
  if (L.sun_on != 0 && dot(d, ld3(L.sun_dir)) >= L.sun_cos) s = s + ld3(L.sun_disk);
  return s;
}

// The lamp's point (lu, lv) seen from pos: what a white surface there reflects
// from the whole lamp, were all of it like this point (1 / pdf included), the
// direction and the distance.
// A sphere lamp's (lu, lv) is a direction in the cone it fills, seen from pos
// (uniform in solid angle), and its point the nearest along it.
__device__ V3 eval_lamp_unoccluded(const PtLights& L, V3 pos, V3 normal, float lu, float lv, V3& l_dir,
                                   float& dist) {
  if (L.lamp_sphere != 0) {
    const V3 to_c = ld3(L.lamp_q) - pos;
    const float d2 = dot(to_c, to_c), r2 = L.lamp_radius * L.lamp_radius;
    if (L.lamp_on == 0 || d2 <= r2) return v3(0.f);
    const float d = sqrtf(d2), sin2 = r2 / d2, cos_max = sqrtf(fmaxf(0.f, 1.f - sin2));
    const float one_minus = sin2 / (1.f + cos_max);  // 1 - cos_max
    const float ct = 1.f - lu * one_minus, st = sqrtf(fmaxf(0.f, 1.f - ct * ct)), phi = 2.f * PT_PI * lv;
    const V3 w = to_c / d;
    V3 t, b;
    make_onb(w, t, b);
    l_dir = normalize(t * (cosf(phi) * st) + b * (sinf(phi) * st) + w * ct);
    const float proj = dot(to_c, l_dir);
    dist = fmaxf(proj - sqrtf(fmaxf(r2 - (d2 - proj * proj), 0.f)), 0.f);
    const float cos_s = dot(normal, l_dir);
    if (cos_s <= 0.f) return v3(0.f);
    return ld3(L.lamp_emit) * (cos_s * 2.f * one_minus);  // cos_s / pi over the cone's pdf
  }
  const V3 lp = ld3(L.lamp_q) + ld3(L.lamp_u) * lu + ld3(L.lamp_v) * lv;
  const V3 to_l = lp - pos;
  const float dist2 = dot(to_l, to_l);
  dist = sqrtf(dist2);
  l_dir = to_l / fmaxf(dist, 1e-12f);
  const float cos_s = dot(normal, l_dir), cos_l = -dot(l_dir, ld3(L.lamp_n));
  if (L.lamp_on == 0 || cos_s <= 0.f || cos_l <= 0.f) return v3(0.f);
  const float geom = (cos_s * cos_l * L.lamp_area) / (PT_PI * fmaxf(dist2, 1e-12f));
  return ld3(L.lamp_emit) * geom;
}

// whether a reflection along rd from ro sees the lamp (its front, nearer than
// tmax): with L.lamp_seen, metal, glass and coats show it
__device__ bool lamp_seen_along(const PtLights& L, V3 ro, V3 rd, float tmax) {
  if (L.lamp_on == 0 || L.lamp_seen == 0) return false;
  if (L.lamp_sphere != 0) {
    const V3 oc = ro - ld3(L.lamp_q);
    const float b = dot(oc, rd), c = dot(oc, oc) - L.lamp_radius * L.lamp_radius, disc = b * b - c;
    if (disc < 0.f) return false;
    const float t = -b - sqrtf(disc);
    return t > 0.f && t < tmax;
  }
  const V3 n = ld3(L.lamp_n);
  const float dn = dot(rd, n);
  if (dn >= 0.f) return false;  // its back, or along it
  const V3 q = ld3(L.lamp_q);
  const float t = dot(q - ro, n) / dn;
  if (t <= 0.f || t >= tmax) return false;
  const V3 p = ro + rd * t - q, u = ld3(L.lamp_u), v = ld3(L.lamp_v);
  const float uu = dot(u, u), vv = dot(v, v), uv = dot(u, v), pu = dot(p, u), pv = dot(p, v);
  const float det = uu * vv - uv * uv;
  if (det <= 0.f) return false;
  const float a = (pu * vv - pv * uv) / det, c = (pv * uu - pu * uv) / det;
  return a >= 0.f && a <= 1.f && c >= 0.f && c <= 1.f;
}

// The scene's emissive triangles, sampled as lights when there is no lamp
// (with one, emitters are taken to be it): 16 floats each, the corner, two
// edges, the radiance, the area and the power (luminance times area; 0 for a
// hidden instance's), and tri_light_cdf, the running sum of the powers.
__device__ __forceinline__ bool tri_lights_sampled(const PtScene& s, const PtLights& L) {
  // (with tiles of their own scenes, a tile's emitters: there may be none)
  return s.tri_light_count > 0 && L.lamp_on == 0 && s.tri_light_cdf[s.tri_light_count - 1] > 0.f;
}

// A point on the emissive triangles, a triangle by its power then uniformly
// over it (u0, u1, u2 in [0, 1)): what a white surface at pos (normal n)
// reflects of the emitters, were all of them like this point (unoccluded,
// divided by the sample's pdf), the direction and the distance to it.
__device__ bool sample_tri_light(const PtScene& s, const PtLights& L, float u0, float u1, float u2, V3 pos, V3 n,
                                 V3& l_dir, float& dist, V3& contrib) {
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
  const float* t = s.tri_lights + 16 * lo;
  if (!(t[13] > 0.f) || !instance_visible(s, (int)t[14])) return false;
  const float su = sqrtf(u1);
  const V3 e1 = ld3(t + 3), e2 = ld3(t + 6);
  const V3 p = ld3(t) + e1 * (su * (1.f - u2)) + e2 * (su * u2);
  const V3 to = p - pos;
  const float d2 = dot(to, to);
  dist = sqrtf(d2);
  l_dir = to / fmaxf(dist, 1e-12f);
  const float facing = -dot(normalize(cross(e1, e2)), l_dir);
  const float cos_s = dot(n, l_dir), cos_l = t[15] ? facing : fabsf(facing);
  if (cos_s <= 0.f || cos_l <= 0.f) return false;
  const V3 emit = ld3(t + 9);
  // the pdf over area: power / total / area = luminance(emit) / total
  contrib = emit * (cos_s * cos_l * total / (PT_PI * fmaxf(d2, 1e-12f) * fmaxf(luminance(emit), 1e-12f)));
  return true;
}

// ReSTIR's light samples: the lamp's point (u, v), or emissive triangle
// `light`'s (its point by u, v as sample_tri_light places it). The light a
// white surface at pos reflects from it, unoccluded, per unit of (u, v)
// (the lamp's as eval_lamp_unoccluded gives it; a triangle's times its area),
// with its direction and distance.
__device__ V3 light_sample_f(const PtScene& s, const PtLights& L, int light, float u, float v, V3 pos, V3 n,
                             V3& l_dir, float& dist) {
  if (L.lamp_on != 0) return eval_lamp_unoccluded(L, pos, n, u, v, l_dir, dist);
  if (light < 0 || light >= s.tri_light_count) return v3(0.f);
  const float* t = s.tri_lights + 16 * light;
  if (!instance_visible(s, (int)t[14])) return v3(0.f);  // (another tile's)
  const float su = sqrtf(u);
  const V3 e1 = ld3(t + 3), e2 = ld3(t + 6);
  const V3 p = ld3(t) + e1 * (su * (1.f - v)) + e2 * (su * v);
  const V3 to = p - pos;
  const float d2 = dot(to, to);
  dist = sqrtf(d2);
  l_dir = to / fmaxf(dist, 1e-12f);
  const float facing = -dot(normalize(cross(e1, e2)), l_dir);
  const float cos_s = dot(n, l_dir), cos_l = t[15] ? facing : fabsf(facing);
  if (cos_s <= 0.f || cos_l <= 0.f) return v3(0.f);
  return ld3(t + 9) * (cos_s * cos_l * t[12] / (PT_PI * fmaxf(d2, 1e-12f)));
}
// the chance that power sampling picks emissive triangle `light`
__device__ __forceinline__ float tri_light_pick_pdf(const PtScene& s, int light) {
  const float total = s.tri_light_cdf[s.tri_light_count - 1];
  return total > 0.f ? s.tri_lights[16 * light + 13] / total : 0.f;
}
// an emissive triangle picked by power (u0 in 0..1), as sample_tri_light does
__device__ __forceinline__ int pick_tri_light(const PtScene& s, float u0) {
  const int count = s.tri_light_count;
  const float x = u0 * s.tri_light_cdf[count - 1];
  int lo = 0, hi = count - 1;
  while (lo < hi) {
    const int mid = (lo + hi) >> 1;
    if (s.tri_light_cdf[mid] > x) hi = mid; else lo = mid + 1;
  }
  return lo;
}

// one shadowed sample of the lamp (or of the emissive triangles) and one of
// the sun, from pos (already off the surface): what a white Lambertian
// surface there reflects
// With both a sun and emitters: one shadow ray, toward the sun (direction sd)
// or toward an emitter (sampled by u0 u1 u2), chosen by `pick` in proportion to
// what each would bring unoccluded; the chosen one's light over its chance (the
// two's sum, if not occluded). Half the shadow rays, at some noise where one is
// occluded and the other is not.
__device__ V3 sun_or_emitter(const PtScene& s, const PtLights& L, V3 pos, V3 n, V3 sd, float u0, float u1,
                             float u2, float pick) {
  V3 l_dir, ce;
  float d;
  const bool emitter = sample_tri_light(s, L, u0, u1, u2, pos, n, l_dir, d, ce);
  const float cos_s = dot(n, sd);
  const V3 cs = cos_s > 0.f ? ld3(L.sun_radiance) * cos_s : v3(0.f);
  const float ws = luminance(cs), we = emitter ? luminance(ce) : 0.f;
  if (!(ws + we > 0.f)) return v3(0.f);
  if (pick * (ws + we) < ws) {
    return trace_shadow(s, pos, sd, 1e30f) ? v3(0.f) : cs * ((ws + we) / ws);
  }
  return trace_shadow(s, pos, l_dir, d * 0.999f) ? v3(0.f) : ce * ((ws + we) / we);
}

__device__ V3 direct_light(const PtScene& s, const PtLights& L, V3 pos, V3 n, unsigned& rng) {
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
    const float c = dot(n, d);
    if (c > 0.f && !trace_shadow(s, pos, d, 1e30f)) out = out + ld3(L.sun_radiance) * c;
  }
  return out;
}

// The pixel the surface point pos (on instance inst) showed last frame:
// carried back by the instance's motion and projected with last frame's
// camera, valid if that pixel showed the same instance, facing the same way,
// at the same place.
__device__ bool reproject(const PtScene& s, const PtFrame& f, const PtBuffers& b, int inst, V3 pos, V3 n,
                          int& rx, int& ry) {
  if (inst < 0 || f.vp_hist == 0) return false;
  const Xf cur = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, inst);
  const Xf prev = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, inst);
  const V3 p_prev = xf_from_local(prev, xf_to_local(cur, pos));
  const V3 n_prev = xf_normal_from_local(prev, xf_normal_to_local(cur, n));
  const V3 rel = p_prev - ld3(f.prev.eye);
  const float z = dot(rel, ld3(f.prev.w));
  if (z <= 0.f) return false;
  // (in the tile's rectangle last frame: the whole image without tiles)
  const float uf = dot(rel, ld3(f.prev.u)) * (f.prev.d / z) + f.pv_x0 + f.pv_w * 0.5f;
  const float vf = f.pv_y0 + f.pv_h * 0.5f - dot(rel, ld3(f.prev.v)) * (f.prev.d / z);
  if (!(uf >= f.pv_cx0 && vf >= f.pv_cy0 && uf < (float)f.pv_cx1 && vf < (float)f.pv_cy1)) return false;
  const int cx = (int)floorf(uf), cy = (int)floorf(vf);
  // that pixel, or else one of its four neighbours: with the frames' jitter,
  // a thin leaf or an edge is often a pixel off
  const int dx[5] = {0, 1, -1, 0, 0}, dy[5] = {0, 0, 0, 1, -1};
  for (int k = 0; k < 5; ++k) {
    const int x = cx + dx[k], y = cy + dy[k];
    if (x < f.pv_cx0 || x >= f.pv_cx1 || y < f.pv_cy0 || y >= f.pv_cy1) continue;
    const int j = y * f.width + x;
    if (b.prev_g_inst[j] != inst) continue;
    if (dot(n_prev, ld4(b.prev_g_norm, j)) < 0.90f) continue;
    if (length(p_prev - ld4(b.prev_g_pos, j)) > 0.025f * z) continue;
    rx = x;
    ry = y;
    return true;
  }
  return false;
}

// SHARC: a cell's size is a power of two near SHARC_CELL_PER_DISTANCE of the
// distance the camera sees it at (along the path, for a surface seen in a
// mirror or through glass); open addressing, 4 probes. A cell holds what a
// white Lambertian surface there reflects. Cells no sample reached for
// SHARC_STALE_FRAMES frames are evicted, so the table holds what the camera
// sees now, not everything it has seen.
__device__ __forceinline__ int sharc_level(float dist) {
  return min(max((int)floorf(log2f(fmaxf(dist, 1e-12f) * SHARC_CELL_PER_DISTANCE)), -60), 60);
}

// cell coordinates (16 bits each, wrapping), the normal's dominant axis and
// sign (3 bits), the level (7 bits); never 0, which marks an empty slot
__device__ unsigned long long sharc_hash_key(V3 pos, V3 normal, float dist, int tile) {
)TINYPT",
R"TINYPT(  const int level = sharc_level(dist);
  const float cell = exp2f((float)level);
  const long long ix = (long long)floorf(pos.x / cell);
  const long long iy = (long long)floorf(pos.y / cell);
  const long long iz = (long long)floorf(pos.z / cell);
  const float ax = fabsf(normal.x), ay = fabsf(normal.y), az = fabsf(normal.z);
  long long nbin;
  if (ax >= ay && ax >= az) nbin = normal.x >= 0.f ? 0 : 1;
  else if (ay >= ax && ay >= az) nbin = normal.y >= 0.f ? 2 : 3;
  else nbin = normal.z >= 0.f ? 4 : 5;
  unsigned long long key = ((unsigned long long)(ix & 0xFFFF)) | ((unsigned long long)(iy & 0xFFFF) << 16) |
                           ((unsigned long long)(iz & 0xFFFF) << 32) | ((unsigned long long)(nbin + 1) << 48) |
                           ((unsigned long long)(level + 64) << 51);
  // a tile that sees only some instances has cells of its own (its world differs)
  if (tile >= 0) key ^= (unsigned long long)(tile + 1) * 0x9E3779B97F4A7C15ull;
  return key ? key : 1ull;
}

__device__ __forceinline__ int sharc_slot(unsigned long long key) {
  unsigned long long h = key;
  h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ull;
  h = (h ^ (h >> 27)) * 0x94D049BB133111EBull;
  h = h ^ (h >> 31);
  return (int)(h & (unsigned long long)SHARC_MASK);
}

// all 4 probes: eviction leaves holes, so an empty slot ends nothing
__device__ bool sharc_query(V3 pos, V3 normal, float dist, int tile, const PtBuffers& b, V3& out) {
  const unsigned long long key = sharc_hash_key(pos, normal, dist, tile);
  const int base = sharc_slot(key);
  for (int probe = 0; probe < 4; ++probe) {
    const int idx = (base + probe) & SHARC_MASK;
    if (b.sharc_keys[idx] == key) { out = ld4(b.sharc_rad, idx); return true; }
  }
  return false;
}

// the cache at a point jittered within a cell across the surface, which blurs
// the cells' edges; else at pos
__device__ bool sharc_query_jittered(V3 pos, V3 normal, float dist, int tile, unsigned& rng, const PtBuffers& b,
                                     V3& out) {
  const float cell = exp2f((float)sharc_level(dist));
  V3 t, bt;
  make_onb(normal, t, bt);
  const float j1 = (randf(rng) - 0.5f) * cell, j2 = (randf(rng) - 0.5f) * cell;
  if (sharc_query(pos + t * j1 + bt * j2, normal, dist, tile, b, out)) return true;
  return sharc_query(pos, normal, dist, tile, b, out);
}

// to the cell's slot if it has one (an evicted cell's hole may come before
// it), else to the first empty slot
__device__ void sharc_insert(V3 pos, V3 normal, float dist, int tile, V3 rad, const PtBuffers& b) {
  const unsigned long long key = sharc_hash_key(pos, normal, dist, tile);
  const int base = sharc_slot(key);
  int slot = -1;
  for (int probe = 0; probe < 4 && slot < 0; ++probe) {
    const int idx = (base + probe) & SHARC_MASK;
    if (b.sharc_keys[idx] == key) slot = idx;
  }
  for (int probe = 0; probe < 4 && slot < 0; ++probe) {
    const int idx = (base + probe) & SHARC_MASK;
    const unsigned long long old = atomicCAS(b.sharc_keys + idx, 0ull, key);
    if (old == 0ull || old == key) slot = idx;
  }
  if (slot < 0) return;
  atomicAdd(b.sharc_accum + 4 * slot + 0, rad.x);
  atomicAdd(b.sharc_accum + 4 * slot + 1, rad.y);
  atomicAdd(b.sharc_accum + 4 * slot + 2, rad.z);
  atomicAdd(b.sharc_cnt + slot, 1);
}

// Glass: the new direction (reflected with Schlick's probability, else
// refracted) and the side to offset the next ray to. raw_n points out.
__device__ V3 refract_or_reflect(unsigned& rng, V3 ray_dir, V3 raw_n, float ior, V3& nudge) {
  const bool front = dot(ray_dir, raw_n) < 0.f;
  const V3 hn = front ? raw_n : -raw_n;
  const float eta = front ? 1.f / ior : ior;
  const float cos_t = fminf(dot(-ray_dir, hn), 1.f);
  const float sin_t = sqrtf(fmaxf(0.f, 1.f - cos_t * cos_t));
  float r0 = (1.f - eta) / (1.f + eta);
  r0 = r0 * r0;
  const float schlick = r0 + (1.f - r0) * powf(1.f - cos_t, 5.f);
  V3 od;
  if (eta * sin_t > 1.f || randf(rng) < schlick) {
    od = ray_dir - hn * (2.f * dot(ray_dir, hn));
  } else {
    const V3 rp = (ray_dir + hn * cos_t) * eta;
    const V3 ra = hn * (-sqrtf(fmaxf(0.f, 1.f - dot(rp, rp))));
    od = normalize(rp + ra);
  }
  nudge = dot(od, hn) >= 0.f ? hn : -hn;
  return od;
}

__device__ __forceinline__ int pixel_index(const PtFrame& f, int& px, int& py) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.width * f.height) return -1;
  px = i % f.width;
  py = i / f.width;
  return i;
}
__device__ __forceinline__ V3 camera_ray(const PtCamera& c, float x, float y) {
  return normalize(ld3(c.corner) + ld3(c.u) * x - ld3(c.v) * y);
}

// Tiled rendering: f and s as tile t (-1: none, whose rays hit nothing) sees
// them: its camera, last frame's, its rectangle, its projection, the instances
// it sees and its radiance cache cells; with light sets (a scene of its own),
// its exposure and tonemapping, its lights (into L, if given) and the emitters
// it samples (only those it sees). Kernels over pixels call their body with
// these copies (PT_TILED, PT_TILED_LIT), so that it reads the tile's camera
// where it would read the frame's.
__device__ __forceinline__ void tile_view(const PtBuffers& b, int t, PtFrame& f, PtScene& s, PtLights* L) {
  f.vp_tile = t;
  if (t < 0) {
    s.tlas_leaves = 0;
    f.vp_cache = -1;
    f.vp_hist = 0;
    return;
  }
  const int* in = b.tile_info + 24 * t;
  f.cam = b.tile_cam[t];
  f.prev = b.tile_prev[t];
  f.vp_x0 = in[0]; f.vp_y0 = in[1]; f.vp_w = in[2]; f.vp_h = in[3];
  f.vp_cx0 = in[4]; f.vp_cy0 = in[5]; f.vp_cx1 = in[6]; f.vp_cy1 = in[7];
  const bool all = in[8] != 0;
  f.vp_hist = in[9];
  f.vp_cache = all ? -1 : in[10];  // (by the tile's id: its cells stay its own when tiles come and go)
  f.pv_x0 = in[12]; f.pv_y0 = in[13]; f.pv_w = in[14]; f.pv_h = in[15];
  f.pv_cx0 = in[16]; f.pv_cy0 = in[17]; f.pv_cx1 = in[18]; f.pv_cy1 = in[19];
  f.cam_moved = in[11];  // (this tile's camera: another tile's turning leaves its history as it is)
  f.proj_m10 = b.tile_proj[2 * t];
  f.proj_m14 = b.tile_proj[2 * t + 1];
  s.tile_mask = all ? nullptr : b.tile_vis + (size_t)t * b.tile_words;
  if (!all && b.tile_light_cdf) s.tri_light_cdf = b.tile_light_cdf + (size_t)t * s.tri_light_count;
  const int set = in[21];
  if (set >= 0 && b.tile_looks) {
    const PtLook& look = b.tile_looks[set];
    f.exposure = look.exposure;
    f.tonemap = look.tonemap;
    f.contrast = look.contrast;
    f.saturation = look.saturation;
    if (L) *L = look.lights;
  }
}
// Whether pixel i is in a frozen tile (TinyViewportTile::frozen: the caller's
// choice, honored while the tile is where it was, with the same camera): it
// is not traced, and keeps showing its last image (the average, or TAA's).
__device__ __forceinline__ bool pixel_frozen(const PtFrame& f, const PtBuffers& b, int i) {
  if (f.vp_tiles <= 0) return false;
  const int t = b.tile_of[i];
  return t >= 0 && b.tile_info[24 * t + 22] != 0;
}
// body(s, ..., f, b, args) for pixel i: as its tile sees them, with tiles
// (nothing in a frozen one); PT_TILED_LIT also with its lights (Lt in
// call_tiled for the frame's L)
#define PT_TILED(i, call_tiled, call)              \
  if (f.vp_tiles > 0) {                            \
    if (pixel_frozen(f, b, i)) return;             \
    PtFrame ft = f;                                \
    PtScene st = s;                                \
    tile_view(b, b.tile_of[i], ft, st, nullptr);   \
    call_tiled;                                    \
  } else {                                         \
    call;                                          \
  }
#define PT_TILED_LIT(i, call_tiled, call)          \
  if (f.vp_tiles > 0) {                            \
    if (pixel_frozen(f, b, i)) return;             \
    PtFrame ft = f;                                \
    PtScene st = s;                                \
    PtLights Lt = L;                               \
    tile_view(b, b.tile_of[i], ft, st, &Lt);       \
    call_tiled;                                    \
  } else {                                         \
    call;                                          \
  }
)TINYPT",

// ---------------------------------------------------------------------------
// Passes 1-3: G-buffer, radiance cache, ReSTIR DI
// ---------------------------------------------------------------------------
R"TINYPT(
// what a camera ray that misses shows: the background (its corners top
// left, top right, bottom left, bottom right, interpolated across the frame),
// or else the sky with the sun's disc
__device__ __forceinline__ V3 camera_miss(const PtScene& s, const PtLights& L, const PtFrame& f, V3 rd, float x, float y) {
  if (L.bg_on == 0) return sky_with_sun(s, L, rd);
  const float u = fminf(fmaxf(x / f.vp_w, 0.f), 1.f), v = fminf(fmaxf(y / f.vp_h, 0.f), 1.f);
  return lerp3(lerp3(ld3(L.bg), ld3(L.bg + 3), u), lerp3(ld3(L.bg + 6), ld3(L.bg + 9), u), v);
}

// a miss stores what the camera sees there as its albedo, which the
// composite shows
// A thin pane (glass of index 1: a window, or a clear coat such as a polished
// floor's) is seen through: the surface behind it is the pixel's, shaded and
// denoised as any, and the pane's reflectance (Schlick's, for index 1) goes in
// g_coat, for pt_shade to add its reflection.
__device__ __forceinline__ bool thin_pane(const Surf& sf) { return sf.mat == MAT_DIELECTRIC && sf.param <= 1.0001f; }

__device__ __forceinline__ void gbuffer_body(const PtScene& s, const PtLights& L, const PtFrame& f,
                                             const PtBuffers& b) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  if (f.vp_tiles > 0 && f.vp_tile < 0) {  // in no tile: nothing (the composite leaves it to what is under it)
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
  // (pixels from the tile's corner: the image's without tiles)
  const float jx = px - f.vp_x0 + f.jitter_x, jy = py - f.vp_y0 + f.jitter_y;
  const V3 rd = camera_ray(f.cam, jx, jy);
  V3 ro = eye;
  Hit h = trace_closest(s, ro, rd);
  float coat = 0.f, travelled = 0.f;
  for (int pane = 0; pane < 2 && h.inst >= 0; ++pane) {
    const Surf p = surface(s, ro, rd, h);
    if (!thin_pane(p)) break;
    const float c = 1.f - fminf(fabsf(dot(rd, p.ns)), 1.f), c2 = c * c;
    coat = fmaxf(coat, c2 * c2 * c);
    const V3 back = dot(rd, p.ns) < 0.f ? -p.ns : p.ns;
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
  const PtShape& hs = s.shapes[s.inst_shape[h.inst]];
  if (sf.mat == MAT_LAMBERTIAN && hs.coat > 0.f) {
    // the surface's own coat (set_shape_coat): Schlick's reflectance, from
    // hs.coat facing it to hs.coat_grazing at grazing angles
    const float c = 1.f - fminf(fabsf(dot(rd, ns)), 1.f), c2 = c * c;
    b.g_coat[i] = hs.coat + fmaxf(hs.coat_grazing - hs.coat, 0.f) * c2 * c2 * c;
  }
  st4(b.g_pos, i, sf.p);
  st4(b.g_norm, i, sf.mat == MAT_DIELECTRIC ? sf.ns : ns);
  st4(b.g_albedo, i, sf.albedo);
  b.g_pos[4*i+3] = sf.roughness;
  if (hs.normal_texture >= 0) b.g_norm[4*i+3] = pack_axis(ng);
  if (hs.anisotropy > 0.f) b.g_albedo[4*i+3] = pack_axis(sf.tangent);
  if (hs.single_sided_emission) st4(b.g_albedo, i, sf.emission);
  b.g_depth[i] = travelled + h.t;
  b.g_inst[i] = h.inst;
  b.g_mat[i] = sf.mat;
}
extern "C" __global__ void pt_gbuffer(PtScene s, PtLights L, PtFrame f, PtBuffers b) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.width * f.height) return;
  PT_TILED_LIT(i, gbuffer_body(st, Lt, ft, b), gbuffer_body(s, L, f, b))
}

// A path of up to 4 diffuse vertices (metal and glass redirect it without
// making one) from one pixel of each f.sharc_tile x f.sharc_tile tile (of the tile
// rows f.tile_y0 .. f.tile_y1). Its tail is the cache at the 5th vertex, or
// the sky; every vertex's white-surface radiance is a sample of its cell,
// written to b.sharc_samples for pt_sharc_insert: the first vertex's at the
// distance along the path (a surface in a mirror is as far as it looks), the
// others' at their distance from the camera, which is how the shading looks
// them up. A sample over 4 times the firefly clamp is scaled down to that,
// since a cell that caught one would show as a bright square for frames.
__device__ __forceinline__ void sharc_path(const PtScene& s, const PtLights& L, const PtFrame& f,
                                           const PtBuffers& b, float4* rec, int px, int py) {
  unsigned rng = rand_init(918273 + f.frame_idx * 4099, py * f.width + px);
  const V3 eye = ld3(f.cam.eye);
  const float jx = px - f.vp_x0 + randf(rng), jy = py - f.vp_y0 + randf(rng);  // (from the tile's corner)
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
      // with a lamp, an emitter is the lamp, whose light the vertex had as direct light; without one,
      // emissive surfaces light the scene through the bounces that find them
      if (nv > 0 && L.lamp_on == 0 && !(tri_lights_sampled(s, L) && h.prim >= 0)) tail = sf.emission;
      break;
    }
    V3 ng, n;
    face_forward(sf, rd, ng, n);
    if (sf.mat == MAT_LAMBERTIAN) {
      if (nv == 4) {
        V3 cached;
        if (sharc_query(sf.p, n, length(sf.p - eye), f.vp_cache, b, cached)) tail = mul(sf.albedo, cached);
        break;
      }
      const V3 off = sf.p + ng * offset_eps(s, sf.p);
      P[nv] = sf.p; N[nv] = n; A[nv] = sf.albedo;
      R[nv] = nv == 0 ? path : length(sf.p - eye);
      D[nv] = direct_light(s, L, off, n, rng);
      through[nv] = v3(1.f);
      ++nv;
      rd = sample_cosine_hemisphere(rng, n);
      ro = off;
      if (dot(rd, ng) <= 0.f) break;
    } else if (sf.mat == MAT_METAL) {
      V3 weight = v3(1.f);
      const V3 od = metal_ray(s, h, sf, rd, n, weight, rng);
      if (nv > 0 && sf.roughness >= 0.f) through[nv-1] = mul(through[nv-1], weight);
      if (dot(od, ng) <= 0.f) break;
      ro = sf.p + ng * offset_eps(s, sf.p);
      rd = od;
    } else if (sf.mat == MAT_DIELECTRIC) {
      if (nv > 0 && dot(rd, sf.ng) > 0.f)
        through[nv-1] = mul(through[nv-1], transmission(s.shapes[s.inst_shape[h.inst]], h.t));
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
    rec[3 * k] = make_float4(P[k].x, P[k].y, P[k].z, R[k]);
    rec[3 * k + 1] = make_float4(N[k].x, N[k].y, N[k].z, 1.f);
    rec[3 * k + 2] = make_float4(e.x, e.y, e.z, (float)f.vp_cache);  // (the cells: shared, or a tile's)
    incoming = mul(A[k], e);
  }
}
extern "C" __global__ void pt_sharc_update(PtScene s, PtLights L, PtFrame f, PtBuffers b) {
  const int tile = f.sharc_tile;
  const int tw = (f.width + tile - 1) / tile, th = (f.height + tile - 1) / tile;
  const int i = f.tile_y0 * tw + blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= min(f.tile_y1, th) * tw) return;
  float4* rec = reinterpret_cast<float4*>(b.sharc_samples) + 12 * i;
  for (int k = 0; k < 4; ++k) rec[3 * k + 1] = make_float4(0.f, 0.f, 0.f, 0.f);
  const int px = (i % tw) * tile + f.frame_idx % tile;
  const int py = (i / tw) * tile + (f.frame_idx / tile) % tile;
  if (px >= f.width || py >= f.height) return;
  const int pi = py * f.width + px;
  PT_TILED_LIT(pi, if (ft.vp_tile >= 0) sharc_path(st, Lt, ft, b, rec, px, py), sharc_path(s, L, f, b, rec, px, py))
}

// the cache paths' samples (count vertices, of all tiles) into the cache
extern "C" __global__ void pt_sharc_insert(PtBuffers b, int count) {
  const int j = blockIdx.x * blockDim.x + threadIdx.x;
  if (j >= count) return;
  const float4* rec = reinterpret_cast<const float4*>(b.sharc_samples) + 3 * j;
  const float4 q1 = rec[1];
  if (q1.w <= 0.f) return;
  const float4 q0 = rec[0], q2 = rec[2];
  sharc_insert(v3(q0.x, q0.y, q0.z), v3(q1.x, q1.y, q1.z), q0.w, (int)q2.w, v3(q2.x, q2.y, q2.z), b);
}

// A hash of n 32-bit words (a sum of mixed (word, index) pairs, so the order
// the threads add them in does not matter), added to *out: whether the
// vertices changed since the last frame.
extern "C" __global__ void pt_hash_words(const unsigned* words, long long n, unsigned long long* out) {
  unsigned long long h = 0ull;
  const long long stride = (long long)gridDim.x * blockDim.x;
  for (long long k = (long long)blockIdx.x * blockDim.x + threadIdx.x; k < n; k += stride) {
    unsigned long long x = ((unsigned long long)words[k] << 32) ^ ((unsigned long long)k * 0x9E3779B97F4A7C15ull);
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdull;
    x ^= x >> 33;
    x *= 0xc4ceb9fe1a85ec53ull;
    x ^= x >> 33;
    h += x;
  }
  for (int off = 16; off > 0; off >>= 1) h += __shfl_xor_sync(0xffffffffu, h, off);
  if ((threadIdx.x & 31) == 0) atomicAdd(out, h);
}

// blend each cell's samples from this frame in, over up to 20 frames; count
// the frames a cell went without (in its radiance's w) and evict it after
// SHARC_STALE_FRAMES
extern "C" __global__ void pt_sharc_resolve(PtBuffers b) {
  const int idx = blockIdx.x * blockDim.x + threadIdx.x;
  if (idx >= SHARC_TABLE_SIZE) return;
  const int cnt = b.sharc_cnt[idx];
  if (cnt <= 0) {
    if (b.sharc_keys[idx] == 0ull) return;
    float4 r = reinterpret_cast<float4*>(b.sharc_rad)[idx];
    r.w += 1.f;
    if (r.w > SHARC_STALE_FRAMES) {
      b.sharc_keys[idx] = 0ull;
      b.sharc_hist[idx] = 0.f;
      r = make_float4(0.f, 0.f, 0.f, 0.f);
    }
    reinterpret_cast<float4*>(b.sharc_rad)[idx] = r;
    return;
  }
  const V3 nr = ld4(b.sharc_accum, idx) / (float)cnt;
  const float h = fminf(b.sharc_hist[idx] + 1.f, 20.f);
  const float alpha = 1.f / h;
  st4(b.sharc_rad, idx, ld4(b.sharc_rad, idx) * (1.f - alpha) + nr * alpha);
  b.sharc_hist[idx] = h;
  st4(b.sharc_accum, idx, v3(0.f));
  b.sharc_cnt[idx] = 0;
}

// 8 lamp candidates by weighted reservoir sampling; the kept one is
// shadow-tested
__device__ __forceinline__ void restir_initial_body(const PtScene& s, const PtLights& L, const PtFrame& f,
                                                    const PtBuffers& b) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  PtReservoir r;
  r.light_u = 0.5f; r.light_v = 0.5f; r.w_sum = 0.f; r.W = 0.f; r.M = 0.f; r.target_pdf = 0.f; r.light = -1;
  if (b.g_mat[i] != MAT_LAMBERTIAN) { b.res_init[i] = r; return; }
  const V3 pos = ld4(b.g_pos, i), n = ld4(b.g_norm, i);
  const V3 pos_off = pos + geometric_normal(b, i, n) * offset_eps(s, pos);
  unsigned rng = rand_init(314159 + f.frame_idx * 10007, py * f.width + px);
  V3 l_dir;
  float l_dist;
  // 8 candidates: the lamp's points (uniform), or emissive triangles by power
  // and points on them; each weighed by its light here over its chance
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
extern "C" __global__ void pt_restir_initial(PtScene s, PtLights L, PtFrame f, PtBuffers b) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.width * f.height) return;
  PT_TILED_LIT(i, restir_initial_body(st, Lt, ft, b), restir_initial_body(s, L, f, b))
}

// merge last frame's reservoir at the reprojected pixel (M capped at 20) and
// 4 neighbours' (M capped at 8)
__device__ __forceinline__ void restir_reuse_body(const PtScene& s, const PtLights& L, const PtFrame& f,
                                                  const PtBuffers& b) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  if (b.g_mat[i] != MAT_LAMBERTIAN) { b.res_out[i] = b.res_init[i]; return; }
  const V3 pos = ld4(b.g_pos, i), n = ld4(b.g_norm, i);
  const V3 pos_off = pos + geometric_normal(b, i, n) * offset_eps(s, pos);
  const float depth = b.g_depth[i];
  const int inst = b.g_inst[i];
  unsigned rng = rand_init(271828 + f.frame_idx * 7907, py * f.width + px);
  const PtReservoir c = b.res_init[i];
  PtReservoir out;
  out.light_u = c.light_u; out.light_v = c.light_v; out.target_pdf = c.target_pdf; out.light = c.light;
  out.w_sum = c.target_pdf * c.W * c.M; out.M = c.M; out.W = 0.f;
  V3 l_dir;
  float l_dist;
  int rx, ry;
  if (f.frame_idx > 0 && reproject(s, f, b, inst, pos, n, rx, ry)) {
    const PtReservoir p = b.res_prev[ry * f.width + rx];
    const float m_prev = fminf(p.M, 20.f);
    if (m_prev > 0.f) {
      const float p_hat = luminance(light_sample_f(s, L, p.light, p.light_u, p.light_v, pos_off, n, l_dir, l_dist));
      const float w = p_hat * p.W * m_prev;
      out.w_sum += w;
      out.M += m_prev;
)TINYPT",
R"TINYPT(      if (out.w_sum > 0.f && randf(rng) * out.w_sum < w) {
        out.light_u = p.light_u; out.light_v = p.light_v; out.target_pdf = p_hat; out.light = p.light;
      }
    }
  }
  for (int k = 0; k < 4; ++k) {
    const float ang = 2.f * PT_PI * randf(rng), rad = 12.f * sqrtf(randf(rng));
    const int nx = min(max(px + (int)(cosf(ang) * rad), f.vp_cx0), f.vp_cx1 - 1);  // (in the tile)
    const int ny = min(max(py + (int)(sinf(ang) * rad), f.vp_cy0), f.vp_cy1 - 1);
    const int j = ny * f.width + nx;
    if (b.g_mat[j] != MAT_LAMBERTIAN || b.g_inst[j] != inst) continue;
    if (dot(n, ld4(b.g_norm, j)) < 0.92f || fabsf(depth - b.g_depth[j]) > 0.05f * depth) continue;
    const PtReservoir nb = b.res_init[j];
    const float m_nb = fminf(nb.M, 8.f);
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
extern "C" __global__ void pt_restir_reuse(PtScene s, PtLights L, PtFrame f, PtBuffers b) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.width * f.height) return;
  PT_TILED_LIT(i, restir_reuse_body(st, Lt, ft, b), restir_reuse_body(s, L, f, b))
}
)TINYPT",

// ---------------------------------------------------------------------------
// Passes 4-6: shading, temporal accumulation, a-trous, composite
// ---------------------------------------------------------------------------
R"TINYPT(
// A Lambertian hit seen along a secondary ray: the cache (times its albedo),
// or direct light where the cache has nothing yet.
__device__ V3 diffuse_hit(const PtScene& s, const PtLights& L, const PtFrame& f, const PtBuffers& b, const Surf& sf,
                          V3 ng, V3 n, unsigned& rng) {
  V3 cached;
  if (sharc_query_jittered(sf.p, n, length(sf.p - ld3(f.cam.eye)), f.vp_cache, rng, b, cached)) {
    return mul(sf.albedo, cached);
  }
  return mul(sf.albedo, direct_light(s, L, sf.p + ng * offset_eps(s, sf.p), n, rng));
}

// Glass at a hit: the reflected and the refracted direction, the Fresnel
// reflectance (Schlick's; 1 at total internal reflection) and the side of the
// surface each next ray leaves from. raw_n points out.
struct GlassSplit { V3 refl, refr, refl_nudge, refr_nudge; float F; };
__device__ GlassSplit glass_split(V3 rd, V3 raw_n, float ior) {
  GlassSplit g;
  const bool front = dot(rd, raw_n) < 0.f;
  const V3 hn = front ? raw_n : -raw_n;
  const float eta = front ? 1.f / ior : ior;
  const float cos_t = fminf(dot(-rd, hn), 1.f);
  const float sin_t = sqrtf(fmaxf(0.f, 1.f - cos_t * cos_t));
  float r0 = (1.f - eta) / (1.f + eta);
  r0 = r0 * r0;
  g.F = r0 + (1.f - r0) * powf(1.f - cos_t, 5.f);
  g.refl = rd - hn * (2.f * dot(rd, hn));
  g.refl_nudge = hn;
  g.refr = g.refl;
  g.refr_nudge = hn;
  if (eta * sin_t > 1.f) {
    g.F = 1.f;
  } else {
    const V3 rp = (rd + hn * cos_t) * eta;
    const V3 ra = hn * (-sqrtf(fmaxf(0.f, 1.f - dot(rp, rp))));
    g.refr = normalize(rp + ra);
    g.refr_nudge = -hn;
  }
  return g;
}

// A Lambertian hit seen in a mirror or through glass, `dist` along the path
// from the camera: the cache averaged over 4 jittered lookups (one would show
// in a sharp reflection as noise), or direct light where the cache has nothing
// yet.
__device__ V3 diffuse_hit_smooth(const PtScene& s, const PtLights& L, const PtFrame& f, const PtBuffers& b,
                                 const Surf& sf, V3 ng, V3 n, float dist, unsigned& rng) {
  V3 sum = v3(0.f);
  int found = 0;
  for (int k = 0; k < 4; ++k) {
    V3 cached;
    if (sharc_query_jittered(sf.p, n, dist, f.vp_cache, rng, b, cached)) {
      sum = sum + cached;
      ++found;
    }
  }
  if (found > 0) return mul(sf.albedo, sum / (float)found);
  return mul(sf.albedo, direct_light(s, L, sf.p + ng * offset_eps(s, sf.p), n, rng));
}

// The radiance along a path through metal and glass from ro along rd, times
// tp, which the camera sees dist0 from ro: up to 8 bounces, to the sky, a lamp
// or a diffuse surface. At its first
// `splits` glass interfaces a path splits in two, the reflection and the
// refraction, each weighted by its Fresnel share, instead of taking one of
// them at random (which is what made glass noisy); later interfaces choose.
#define PT_SPLITS 4
__device__ V3 specular_radiance(const PtScene& s, const PtLights& L, const PtFrame& f, const PtBuffers& b, V3 ro0,
                                V3 rd0, V3 tp0, float dist0, unsigned& rng, int splits) {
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
        if (dot(rd, sf.ng) > 0.f) tp = mul(tp, transmission(s.shapes[s.inst_shape[h.inst]], h.t));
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
        if (dot(od, ng) <= 0.f) break;
        ro = sf.p + ng * offset_eps(s, sf.p);
        rd = od;
      }
    }
  }
  return sum;
}

// samples a frame for glass pixels (metal takes one)
#define PT_GLASS_SPP 2

// Lambertian pixels: what a white surface there reflects (direct light, then
// one diffuse bounce into the cache or the sky), the albedo applied in the
// composite. Metal, glass and lamps: their radiance (specular_radiance()).
// a pixel's shading: its diffuse light and its specular light (at most one
// of them is not 0), or, on the second of two GPUs, their sum, packed
__device__ __forceinline__ void shade_out(const PtBuffers& b, int i, V3 diff, V3 spec) {
  if (b.shade_packed && b.shade_packed_spec) {  // (scenes with clear coats: both can be lit)
    st4(b.shade_packed, i, diff);
    st4(b.shade_packed_spec, i, spec);
  } else if (b.shade_packed) {
    st4(b.shade_packed, i, diff + spec);
  } else {
    st4(b.curr_diff, i, diff);
    st4(b.curr_spec, i, spec);
  }
}

// the second GPU's packed shading (rows f.shade_y0 .. f.shade_y1) back into
// curr_diff and curr_spec: Lambertian pixels' is diffuse, the others' specular
extern "C" __global__ void pt_unpack_shade(PtFrame f, PtBuffers b, const float* packed, const float* packed_spec) {
  const int i = f.shade_y0 * f.width + blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.shade_y1 * f.width) return;
  const V3 v = ld4(packed, i);
  if (packed_spec) {
    st4(b.curr_diff, i, v);
    st4(b.curr_spec, i, ld4(packed_spec, i));
    return;
  }
  const bool diffuse = b.g_mat[i] == MAT_LAMBERTIAN;
  st4(b.curr_diff, i, diffuse ? v : v3(0.f));
  st4(b.curr_spec, i, diffuse ? v3(0.f) : v);
}

__device__ __forceinline__ void shade_body(const PtScene& s, const PtLights& L, const PtFrame& f,
                                           const PtBuffers& b) {
  // the rows f.shade_y0 .. f.shade_y1
  const int i = f.shade_y0 * f.width + blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.shade_y1 * f.width) return;
  const int px = i % f.width, py = i / f.width;
  const int mtype = b.g_mat[i];
  if (mtype < 0) { shade_out(b, i, v3(0.f), v3(0.f)); return; }
  const int inst0 = b.g_inst[i];
  const PtShape& sh0 = s.shapes[s.inst_shape[inst0]];
  const V3 pos = ld4(b.g_pos, i), n0 = ld4(b.g_norm, i);
  unsigned rng = rand_init(555123 + f.frame_idx * 12997, py * f.width + px);
  if (mtype == MAT_EMISSIVE) {
    shade_out(b, i, v3(0.f), sh0.single_sided_emission ? ld4(b.g_albedo, i) : ld3(sh0.emission));
    return;
  }

  if (mtype == MAT_LAMBERTIAN) {
    const V3 ng0 = geometric_normal(b, i, n0);
    const V3 pos_off = pos + ng0 * offset_eps(s, pos);
    // A pixel without history (just uncovered, a leaf in the jitter) takes 4
    // samples of the bounce and of the emitters, the others 1: the samples go
    // where nothing averages them yet (as Voxagon's blog spends half-resolution
    // diffuse's savings on more samples).
    int rx, ry;
    const bool history = f.frame_idx > 0 && reproject(s, f, b, inst0, pos, n0, rx, ry);
    const int spp = history ? 1 : 4;
    V3 direct = v3(0.f);
    // the lamp or the emissive triangles: ReSTIR's sample (res_final), its
    // light here, unoccluded, times its weight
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
      const float cos_s = dot(n0, sd);
      const V3 cs = cos_s > 0.f ? ld3(L.sun_radiance) * cos_s : v3(0.f);
      const float ws = luminance(cs), we = luminance(res_c);
      if (emitters && we > 0.f) {
        // one shadow ray, toward the sun or the emitters' sample, chosen in
        // proportion to what each brings unoccluded (the chosen one's light
        // over its chance)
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
      if (dot(rd, ng0) <= 0.f) continue;
      V3 gi = v3(0.f), tp = v3(1.f);
      for (int bounce = 0; bounce < 5; ++bounce) {
        const Hit h = trace_closest(s, ro, rd);
        if (h.inst < 0) { gi = gi + mul(tp, sky_radiance(s, L, rd)); break; }
        const Surf sf = surface(s, ro, rd, h);
        if (sf.mat == MAT_EMISSIVE) {
          // seen through metal or glass it was no direct light; otherwise it is,
          // if the lamp or the emitters' sampling covered it
          if (bounce > 0 || (L.lamp_on == 0 && !(emitters && h.prim >= 0))) gi = gi + mul(tp, sf.emission);
          break;
        }
        V3 ng, n;
        face_forward(sf, rd, ng, n);
        if (sf.mat == MAT_LAMBERTIAN) {
          gi = gi + mul(tp, diffuse_hit(s, L, f, b, sf, ng, n, rng));
          break;
        } else if (sf.mat == MAT_DIELECTRIC) {
          if (dot(rd, sf.ng) > 0.f) tp = mul(tp, transmission(s.shapes[s.inst_shape[h.inst]], h.t));
          V3 nudge;
          rd = refract_or_reflect(rng, rd, sf.ns, sf.param, nudge);
          ro = sf.p + nudge * offset_eps(s, sf.p);
        } else {
          const V3 od = metal_ray(s, h, sf, rd, n, tp, rng);
          if (dot(od, ng) <= 0.f) break;
          ro = sf.p + ng * offset_eps(s, sf.p);
          rd = od;
        }
      }
      // fireflies: a bounce that found something far brighter than the scene's
      // lighting (a lamp through glass, the sun off a corner) is clamped
      const float lg = luminance(gi);
      if (f.clamp_indirect > 0.f && lg > f.clamp_indirect) gi = gi * (f.clamp_indirect / lg);
      gi_sum = gi_sum + gi;
    }
    // a thin pane in front (g_coat): its reflection, in the specular light,
    // and what it lets through of the surface's
    const float coat = b.g_coat[i];
    V3 coat_spec = v3(0.f);
    if (coat > 1e-4f && sh0.coat > 0.f) {
      // the surface's own coat: its reflection, fuzzed as metal's, by
      // f.coat_samples rays, whose fuzz directions (points on the unit sphere)
      // follow the R2 sequence over the frames: the average settles about as
      // 1 / n instead of 1 / sqrt(n)
      const V3 rd = normalize(pos - ld3(f.cam.eye));
      const V3 refl = rd - n0 * (2.f * dot(rd, n0));
      const int ns = max(f.coat_samples, 1);
      const unsigned o1 = rand_pcg(unsigned(i) * 2u + 0x9e3779b9u), o2 = rand_pcg(unsigned(i) * 2u + 1u);
      for (int k = 0; k < ns; ++k) {
        float u1, u2;
        r2(unsigned(f.frame_idx) * unsigned(ns) + unsigned(k), o1, o2, u1, u2);
        const float z = 1.f - 2.f * u1, r = sqrtf(fmaxf(0.f, 1.f - z * z)), phi = 2.f * PT_PI * u2;
        V3 od = normalize(refl + v3(r * cosf(phi), r * sinf(phi), z) * surface_fuzz(b, i, sh0.coat_fuzz));
        if (dot(od, n0) <= 0.f) od = refl;
        coat_spec = coat_spec + specular_radiance(s, L, f, b, pos_off, od, v3(coat), b.g_depth[i], rng, 1);
      }
      coat_spec = coat_spec / (float)ns;
    } else if (coat > 1e-4f) {
      const V3 eye = ld3(f.cam.eye);
      const V3 rd = camera_ray(f.cam, px - f.vp_x0 + f.jitter_x, py - f.vp_y0 + f.jitter_y);
      const Hit hp = trace_closest(s, eye, rd);
      if (hp.inst >= 0) {
        const Surf pane = surface(s, eye, rd, hp);
        if (thin_pane(pane)) {
          const V3 front = dot(rd, pane.ns) < 0.f ? pane.ns : -pane.ns;
          const V3 refl = rd - front * (2.f * dot(rd, front));
          coat_spec = specular_radiance(s, L, f, b, pane.p + front * offset_eps(s, pane.p), refl, v3(coat), hp.t,
                                        rng, 1);
        }
      }
    }
    shade_out(b, i, (direct + gi_sum / (float)spp) * (1.f - coat), coat_spec);
    return;
  }

  // metal and glass: glass in PT_GLASS_SPP samples, split into its reflection and refraction
  const V3 eye = ld3(f.cam.eye);
  const V3 rd0 = normalize(pos - eye);
  const float eps0 = offset_eps(s, pos);
  const float dist0 = length(pos - eye);
  V3 spec = v3(0.f);
  const int spp = mtype == MAT_DIELECTRIC ? PT_GLASS_SPP : 1;
  for (int k = 0; k < spp; ++k) {
)TINYPT",
R"TINYPT(    if (mtype == MAT_DIELECTRIC) {
      const GlassSplit g = glass_split(rd0, n0, sh0.param);
      spec = spec + specular_radiance(s, L, f, b, pos + g.refl_nudge * eps0, g.refl, v3(g.F), dist0, rng, 0);
      if (g.F < 1.f) {
        spec = spec + specular_radiance(s, L, f, b, pos + g.refr_nudge * eps0, g.refr, v3(1.f - g.F), dist0, rng,
                                        1);
      }
    } else {
      V3 weight = ld4(b.g_albedo, i), od;
      if (sh0.roughness >= 0.f) {
        const V3 axis = sh0.anisotropy > 0.f ? unpack_axis(b.g_albedo[4*i+3]) : v3(0.f);
        od = sample_ggx(s, sh0, rd0, n0, axis, b.g_pos[4*i+3], weight, rng);
      } else {
        const V3 refl = rd0 - n0 * (2.f * dot(rd0, n0));
        od = normalize(refl + random_unit_vec(rng) * sh0.param);
      }
      if (dot(od, n0) > 0.f) {
        spec = spec + specular_radiance(s, L, f, b, pos + geometric_normal(b, i, n0) * eps0, od, weight, dist0, rng, 1);
      }
    }
  }
  shade_out(b, i, v3(0.f), spec / (float)spp);
}
// (at most 168 registers, so that three 128-thread blocks fit an SM's 64k:
// left to itself NVRTC gives it 176 since the tiles' light sets, two blocks,
// and the Bistro shades 36 % slower)
extern "C" __global__ void __launch_bounds__(128, 3) pt_shade(PtScene s, PtLights L, PtFrame f, PtBuffers b) {
  const int i = f.shade_y0 * f.width + blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.shade_y1 * f.width) return;
  PT_TILED_LIT(i, shade_body(st, Lt, ft, b), shade_body(s, L, f, b))
}

__device__ __forceinline__ void temporal_body(const PtScene& s, const PtFrame& f, const PtBuffers& b) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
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
  // History rectification: last frame's light kept within this frame's 3x3
  // neighbourhood (mean +- f.history_clamp sigmas, per channel), so that light
  // that changed (a shadow that moved away with its object, a lamp turned on)
  // does not linger for the history's frames. Noise has a wide sigma and is
  // still averaged; where the clamp moves the history much, its light changed:
  // the history starts over there (2 frames), and follows it at once.
  V3 hd = ld4(b.prev_hist_diff, j), hs = ld4(b.prev_hist_spec, j);
  float prev_len = b.prev_hist_len[j];
  // near an instance that moved (pt_moving; not on its own surface, whose
  // history moves with it): at most f.moving_history frames of history around
  // where it is, none where it was and no longer is; and the clamp below is
  // tight there (1 sigma: noise there is not averaged long anyway)
  bool near_moving = false;
  if (f.moving_history > 0 && b.moving_count) {
    const int count = min(*b.moving_count, PT_MAX_MOVING);
    const V3 p = ld4(b.g_pos, i);
    const int own = b.g_inst[i];
    for (int k = 0; k < count; ++k) {
      const float* m = b.moving_boxes + 13 * k;
      if ((int)m[12] == own) continue;
      const bool now = p.x >= m[0] && p.y >= m[1] && p.z >= m[2] && p.x <= m[3] && p.y <= m[4] && p.z <= m[5];
      const bool was = p.x >= m[6] && p.y >= m[7] && p.z >= m[8] && p.x <= m[9] && p.y <= m[10] && p.z <= m[11];
      if (was && !now) {
        prev_len = 0.f;
        near_moving = true;
        break;
      }
      if (now || was) {
        prev_len = fminf(prev_len, (float)(f.moving_history - 1));
        near_moving = true;
      }
    }
  }
  if (f.history_clamp > 0.f || near_moving) {
    V3 dm1 = v3(0.f), dm2 = v3(0.f), sm1 = v3(0.f), sm2 = v3(0.f);
    float count = 0.f;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int qx = min(max(px + dx, f.vp_cx0), f.vp_cx1 - 1), qy = min(max(py + dy, f.vp_cy0), f.vp_cy1 - 1);
        const int q = qy * f.width + qx;
        const V3 dq = ld4(b.curr_diff, q), sq = ld4(b.curr_spec, q);
        dm1 = dm1 + dq; dm2 = dm2 + mul(dq, dq);
        sm1 = sm1 + sq; sm2 = sm2 + mul(sq, sq);
        count += 1.f;
      }
    }
    const float k = near_moving ? (f.history_clamp > 0.f ? fminf(f.history_clamp, 1.f) : 1.f) : f.history_clamp;
    const V3 dmean = dm1 / count, smean = sm1 / count;
    const V3 dvar = dm2 / count - mul(dmean, dmean), svar = sm2 / count - mul(smean, smean);
    V3 dsig = v3(sqrtf(fmaxf(dvar.x, 0.f)), sqrtf(fmaxf(dvar.y, 0.f)), sqrtf(fmaxf(dvar.z, 0.f))) * k;
    // Light that is noisy over time at this pixel (a caustic: the few bounces that find a lamp through glass)
    // differs from one frame's neighbourhood by its noise, not by a change: the clamp also allows the pixel's
    // own spread over its history (its moments), so that such light is averaged rather than started over
    // each frame (which made it flicker). A light that changes (a shadow that moved) still stands out against
    // a steady history; near moving instances the clamp stays tight.
    if (!near_moving) {
      const float m1 = b.prev_hist_mom[2 * j], m2 = b.prev_hist_mom[2 * j + 1];
      const float tsig = sqrtf(fmaxf(m2 - m1 * m1, 0.f)) * k;
      dsig = v3(fmaxf(dsig.x, tsig), fmaxf(dsig.y, tsig), fmaxf(dsig.z, tsig));
    }
    const V3 ssig = v3(sqrtf(fmaxf(svar.x, 0.f)), sqrtf(fmaxf(svar.y, 0.f)), sqrtf(fmaxf(svar.z, 0.f))) * k;
    const V3 hd_c = v3(fminf(fmaxf(hd.x, dmean.x - dsig.x), dmean.x + dsig.x),
                       fminf(fmaxf(hd.y, dmean.y - dsig.y), dmean.y + dsig.y),
                       fminf(fmaxf(hd.z, dmean.z - dsig.z), dmean.z + dsig.z));
    const V3 hs_c = v3(fminf(fmaxf(hs.x, smean.x - ssig.x), smean.x + ssig.x),
                       fminf(fmaxf(hs.y, smean.y - ssig.y), smean.y + ssig.y),
                       fminf(fmaxf(hs.z, smean.z - ssig.z), smean.z + ssig.z));
    const float moved = luminance(vabs(hd_c - hd)) + luminance(vabs(hs_c - hs));
    const float level = luminance(hd) + luminance(hs) + luminance(dmean) + luminance(smean);
    if (moved > 0.25f * level + 1e-4f) prev_len = fminf(prev_len, 1.f);   // (n below: 2)
    hd = hd_c;
    hs = hs_c;
  }
  // the frames of history, up to f.history_frames (diffuse) and
  // f.spec_history_frames (reflections, which stay responsive while the camera
  // moves: 6 frames)
  const float n = fminf(prev_len + 1.f, fmaxf(f.history_frames, f.spec_history_frames));
  const float alpha = 1.f / fminf(n, f.history_frames);
  float max_spec_n = f.cam_moved != 0 ? fminf(6.f, f.spec_history_frames) : f.spec_history_frames;
  if (f.cam_moved != 0 && b.g_mat[i] == MAT_LAMBERTIAN && b.g_inst[i] >= 0) {
    // a glossy coat's reflections are blurred, and the surface's motion carries
    // them well enough: 16 frames
    const PtShape& sh = s.shapes[s.inst_shape[b.g_inst[i]]];
    if (sh.coat > 0.f && sh.coat_fuzz >= 0.1f) max_spec_n = fminf(16.f, f.spec_history_frames);
  }
  const float alpha_s = 1.f / fminf(n, max_spec_n);
  st4(b.hist_diff, i, hd * (1.f - alpha) + d_in * alpha);
  st4(b.hist_spec, i, hs * (1.f - alpha_s) + s_in * alpha_s);
  // the albedo too, which the composite multiplies in: textures and edges, averaged over the jittered frames,
  // are anti-aliased (one sample a frame would leave a fine texture's weave flickering)
  st4(b.hist_albedo, i, ld4(b.prev_hist_albedo, j) * (1.f - alpha) + a_in * alpha);
  const float m1 = b.prev_hist_mom[2 * j] * (1.f - alpha) + l_d * alpha;
  const float m2 = b.prev_hist_mom[2 * j + 1] * (1.f - alpha) + l_d * l_d * alpha;
  b.hist_mom[2 * i] = m1;
  b.hist_mom[2 * i + 1] = m2;
  b.hist_len[i] = n;
  b.var[i] = fmaxf(0.f, m2 - m1 * m1);
}
extern "C" __global__ void pt_temporal(PtScene s, PtFrame f, PtBuffers b) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.width * f.height) return;
  PT_TILED(i, temporal_body(st, ft, b), temporal_body(s, f, b))
}

extern "C" __global__ void pt_atrous(PtFrame f, PtBuffers b, int step, const float* in_diff, const float* in_var,
                                     float* out_diff, float* out_var) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  if (pixel_frozen(f, b, i)) return;
  if (b.g_mat[i] != MAT_LAMBERTIAN) {
    st4(out_diff, i, ld4(in_diff, i));
    out_var[i] = in_var[i];
    return;
  }
  const V3 c_p = ld4(in_diff, i), n_p = ld4(b.g_norm, i);
  const float v_p = in_var[i], l_p = luminance(c_p), d_p = b.g_depth[i];
  const int s_p = b.g_inst[i];
  // little history (just uncovered, a leaf): blur across instances and normals too
  const bool young = b.hist_len[i] < 4.f;
  const float n_pow = young ? 8.f : 64.f;
  const float sigma_l = 4.f * sqrtf(fmaxf(v_p, 1e-5f)) + 0.05f;
  const float sigma_z = 0.04f * fmaxf(d_p, 1e-6f);
  V3 sum_c = v3(0.f);
  float sum_v = 0.f, sum_w = 0.f;
  for (int dy = -1; dy <= 1; ++dy) {
    const float wy = dy == 0 ? 0.5f : 0.25f;
    const int qy = py + dy * step;
    if (qy < 0 || qy >= f.height) continue;
    for (int dx = -1; dx <= 1; ++dx) {
      const float wx = dx == 0 ? 0.5f : 0.25f;
      const int qx = px + dx * step;
      if (qx < 0 || qx >= f.width) continue;
      const int q = qy * f.width + qx;
      if (b.g_mat[q] != MAT_LAMBERTIAN || (!young && b.g_inst[q] != s_p)) continue;
      if (f.vp_tiles > 0 && b.tile_of[q] != b.tile_of[i]) continue;  // (not across tiles)
      const V3 c_q = ld4(in_diff, q);
      const float w_n = powf(fmaxf(0.f, dot(n_p, ld4(b.g_norm, q))), n_pow);
      const float w_z = expf(-fabsf(d_p - b.g_depth[q]) / sigma_z);
      // (not on young pixels: their variance, of a few frames, is too low, and
      // stopping at the rare bright samples of skewed noise darkens them)
      const float w_l = young ? 1.f : expf(-fabsf(l_p - luminance(c_q)) / sigma_l);
      const float w = wx * wy * w_n * w_z * w_l;
      sum_c = sum_c + c_q * w;
      sum_v += in_var[q] * w * w;
      sum_w += w;
    }
  }
  if (sum_w > 1e-6f) {
    st4(out_diff, i, sum_c / sum_w);
    out_var[i] = sum_v / (sum_w * sum_w);
  } else {
    st4(out_diff, i, c_p);
    out_var[i] = v_p;
  }
}

// 8-bit sRGB RGBA and the window-space depth OpenGL's perspective matrix
// (entries 10 and 14, column-major) gives each pixel's surface, 1 where the
// ray missed; rows bottom-up, as OpenGL has them
// The glossy reflections (metal's, coats'), accumulated, blurred across the
// surface by an edge-stopping a-trous pass of the given step, the more the
// fuzzier they are (mirrors and glass stay sharp).
extern "C" __global__ void pt_atrous_spec(PtScene s, PtFrame f, PtBuffers b, int step, const float* in_spec,
                                          float* out_spec) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  if (pixel_frozen(f, b, i)) return;
  const V3 c_p = ld4(in_spec, i);
  const int inst = b.g_inst[i];
  // metal's fuzz, or a Lambertian surface's coat's
  const int mat = b.g_mat[i];
  float fuzz = 0.f;
  if (inst >= 0) {
    const PtShape& sh = s.shapes[s.inst_shape[inst]];
    if (mat == MAT_METAL) fuzz = surface_fuzz(b, i, sh.param);
    else if (mat == MAT_LAMBERTIAN && sh.coat > 0.f) fuzz = surface_fuzz(b, i, sh.coat_fuzz);
  }
  if (fuzz < 0.02f || (mat == MAT_METAL && step > 2)) { st4(out_spec, i, c_p); return; }  // (metal: 2 passes)
  const V3 n_p = ld4(b.g_norm, i);
  const float d_p = b.g_depth[i], l_p = luminance(c_p);
  const float sigma_z = 0.03f * fmaxf(d_p, 1e-6f);
  // (a glossy coat's reflections, blurred as they are, without stopping at
  // their noise: only the surface's edges, its normals and depth, stop them)
  const float sigma_l = mat == MAT_LAMBERTIAN ? 1e30f : 0.25f + 2.f * l_p;
  const float reach = fminf(fuzz * 10.f, 1.f);   // fuzz 0.1 and above: the full kernel
  V3 sum = c_p;
  float wsum = 1.f;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) continue;
      const int qx = px + dx * step, qy = py + dy * step;
      if (qx < 0 || qy < 0 || qx >= f.width || qy >= f.height) continue;
      const int q = qy * f.width + qx;
      if (b.g_inst[q] != inst || b.g_mat[q] != mat) continue;
      if (f.vp_tiles > 0 && b.tile_of[q] != b.tile_of[i]) continue;
      const V3 c_q = ld4(in_spec, q);
      const float w = reach * (dx == 0 || dy == 0 ? 0.5f : 0.25f) *
                      powf(fmaxf(0.f, dot(n_p, ld4(b.g_norm, q))), 32.f) *
                      expf(-fabsf(d_p - b.g_depth[q]) / sigma_z) * expf(-fabsf(l_p - luminance(c_q)) / sigma_l);
      sum = sum + c_q * w;
      wsum += w;
    }
  }
  st4(out_spec, i, sum / wsum);
}

// the frame's color, linear: the albedo times the denoised lighting, the
// reflections, or what a camera ray that missed sees
// the frame's color: albedo times light. The albedo is the one accumulated
// over frames (steady texture edges), or with upscaling this frame's jittered
// sample (current_albedo), which pt_taau accumulates at the output's resolution.
extern "C" __global__ void pt_color(PtFrame f, PtBuffers b, const float* final_diff, const float* final_spec,
                                    float* color, int current_albedo) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  if (pixel_frozen(f, b, i)) return;
  const int mt = b.g_mat[i];
  V3 lin = ld4(b.g_albedo, i);
  if (mt == MAT_LAMBERTIAN) {
    lin = mul(current_albedo ? lin : ld4(b.hist_albedo, i), ld4(final_diff, i)) + ld4(final_spec, i);
  }
  else if (mt >= 0) lin = ld4(final_spec, i);
  st4(color, i, lin);
}

__device__ __forceinline__ V3 to_ycocg(V3 c) {
  return v3(0.25f * c.x + 0.5f * c.y + 0.25f * c.z, 0.5f * c.x - 0.5f * c.z, -0.25f * c.x + 0.5f * c.y - 0.25f * c.z);
}
)TINYPT",
R"TINYPT(__device__ __forceinline__ V3 from_ycocg(V3 y) {
  const float t = y.x - y.z;
  return v3(t + y.y, y.x + y.z, t - y.y);
}

// last frame's result at (x, y) (pixel centres at integers): Catmull-Rom, which
// keeps a moving image sharp where repeated bilinear reads would blur it
__device__ V3 history_catmull_rom(const float* prev, int width, int x_lo, int y_lo, int x_hi, int y_hi, float x,
                                  float y) {
  const float x1f = floorf(x), y1f = floorf(y);
  const float tx = x - x1f, ty = y - y1f;
  float wx[4], wy[4];
  const float t[2] = {tx, ty};
  for (int a = 0; a < 2; ++a) {
    const float u = t[a], u2 = u * u, u3 = u2 * u;
    float* w = a == 0 ? wx : wy;
    w[0] = -0.5f * u3 + u2 - 0.5f * u;
    w[1] = 1.5f * u3 - 2.5f * u2 + 1.f;
    w[2] = -1.5f * u3 + 2.f * u2 + 0.5f * u;
    w[3] = 0.5f * u3 - 0.5f * u2;
  }
  V3 sum = v3(0.f);
  for (int j = 0; j < 4; ++j) {
    const int yy = min(max((int)y1f - 1 + j, y_lo), y_hi);
    V3 row = v3(0.f);
    for (int k = 0; k < 4; ++k) {
      const int xx = min(max((int)x1f - 1 + k, x_lo), x_hi);
      row = row + ld4(prev, yy * width + xx) * wx[k];
    }
    sum = sum + row * wy[j];
  }
  return sum;
}

// Temporal anti-aliasing of the final color. The camera's jitter moves edges
// by a fraction of a pixel each frame, and edge pixels, which hit one surface
// in one frame and another in the next, keep no lighting history: alone they
// would flicker. Each pixel's centre is followed back to last frame (its
// surface moved with its instance, or for the sky the camera's turn), last
// frame's result read there (Catmull-Rom), clamped to this frame's 3x3
// neighbourhood (mean +- f.taa_clamp sigmas, 1.25, YCoCg: no ghosts), and
// f.taa_blend (10 %) of the new frame blended in, 30 % more as the image moves
// faster (less smear).
// TAA's weights for a color: 1 / (1 + its exposed luminance) (Karis): a
// pixel that the jitter puts on a light smaller than a pixel on some frames
// and beside it on others does not then swing with it (a lantern is many times
// brighter than what is around it), and the blend is of what the eye sees.
// Only where the image stands still (k 1; 0 from 2 pixels a frame): weighing
// down the bright samples darkens a noisy mean, as the new pixels' are while
// the camera turns.
__device__ __forceinline__ float taa_weight(const PtFrame& f, V3 c, float k) {
  return 1.f / (1.f + k * f.exposure * luminance(c));
}
__device__ __forceinline__ float taa_still(float speed) { return fmaxf(0.f, 1.f - 0.5f * speed); }
// history and this frame's color, this frame's share alpha, weighed so
__device__ __forceinline__ V3 taa_blend(const PtFrame& f, V3 hist, V3 cur, float alpha, float k) {
  const float wh = (1.f - alpha) * taa_weight(f, hist, k), wc = alpha * taa_weight(f, cur, k);
  return (hist * wh + cur * wc) / fmaxf(wh + wc, 1e-12f);
}

__device__ __forceinline__ void taa_body(const PtScene& s, const PtFrame& f, const PtBuffers& b, const float* color,
                                         const float* prev, float* out) {
  int px, py;
  const int i = pixel_index(f, px, py);
  if (i < 0) return;
  const V3 c = ld4(color, i);
  if (!f.taa || f.frame_idx == 0) { st4(out, i, c); return; }
  V3 m1 = v3(0.f), m2 = v3(0.f);
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int qx = min(max(px + dx, f.vp_cx0), f.vp_cx1 - 1), qy = min(max(py + dy, f.vp_cy0), f.vp_cy1 - 1);
      const V3 y = to_ycocg(ld4(color, qy * f.width + qx));
      m1 = m1 + y;
      m2 = m2 + mul(y, y);
    }
  }
  m1 = m1 / 9.f;
  const V3 var = m2 / 9.f - mul(m1, m1);
  const V3 sigma = v3(sqrtf(fmaxf(var.x, 0.f)), sqrtf(fmaxf(var.y, 0.f)), sqrtf(fmaxf(var.z, 0.f)));
  const V3 lo = m1 - sigma * f.taa_clamp, hi = m1 + sigma * f.taa_clamp;

  const int inst = b.g_inst[i];
  V3 rel;
  if (inst >= 0) {
    const Xf cur = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, inst);
    const Xf pr = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, inst);
    rel = xf_from_local(pr, xf_to_local(cur, ld4(b.g_pos, i))) - ld3(f.prev.eye);
  } else {
    rel = camera_ray(f.cam, px - f.vp_x0 + 0.5f, py - f.vp_y0 + 0.5f);  // a direction
  }
  const float z = dot(rel, ld3(f.prev.w));
  bool have = false;
  V3 hist = v3(0.f);
  float speed = 0.f;
  if (z > 0.f && f.vp_hist != 0) {
    // (last frame's pixels: the tile may have moved or changed size on the image since)
    const float psx = (float)f.pv_w / (float)f.vp_w, psy = (float)f.pv_h / (float)f.vp_h;
    float uf = dot(rel, ld3(f.prev.u)) * (f.prev.d / z) + f.pv_x0 + f.pv_w * 0.5f;
    float vf = f.pv_y0 + f.pv_h * 0.5f - dot(rel, ld3(f.prev.v)) * (f.prev.d / z);
    if (inst >= 0) {  // the surface point is the jittered sample's: from it to the pixel's centre
      uf += (0.5f - f.jitter_x) * psx;
      vf += (0.5f - f.jitter_y) * psy;
    }
    const float x = uf - 0.5f, y = vf - 0.5f;  // pixel centres at +0.5
    if (x >= f.pv_cx0 - 0.5f && y >= f.pv_cy0 - 0.5f && x <= f.pv_cx1 - 0.5f && y <= f.pv_cy1 - 0.5f) {
      hist = history_catmull_rom(prev, f.width, f.pv_cx0, f.pv_cy0, f.pv_cx1 - 1, f.pv_cy1 - 1, x, y);
      // how far the view moved, in this frame's pixels: within the tile, so a tile that only moved or
      // changed size on the image is still
      const float hx = f.vp_x0 + (uf - f.pv_x0) / psx - 0.5f, hy = f.vp_y0 + (vf - f.pv_y0) / psy - 0.5f;
      speed = sqrtf((hx - px) * (hx - px) + (hy - py) * (hy - py));
      have = true;
    }
  }
  if (!have) { st4(out, i, c); return; }
  V3 hy = to_ycocg(hist);
  hy = v3(fminf(fmaxf(hy.x, lo.x), hi.x), fminf(fmaxf(hy.y, lo.y), hi.y), fminf(fmaxf(hy.z, lo.z), hi.z));
  st4(out, i, taa_blend(f, from_ycocg(hy), c, fminf(f.taa_blend + 0.3f * fminf(speed * 0.25f, 1.f), 1.f),
                        taa_still(speed)));
}
extern "C" __global__ void pt_taa(PtScene s, PtFrame f, PtBuffers b, const float* color, const float* prev,
                                  float* out) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= f.width * f.height) return;
  if (pixel_frozen(f, b, i)) { st4(out, i, ld4(prev, i)); return; }  // (frozen: its last image, kept)
  PT_TILED(i, taa_body(st, ft, b, color, prev, out), taa_body(s, f, b, color, prev, out))
}

// Temporal upscaling: the frame's color, traced at f.width x f.height with a
// jitter, into an anti-aliased history at the output's ow x oh (larger). An
// output pixel's color this frame is its nearby samples' (3x3), weighted by
// how close each lands to its centre (a Gaussian, in output pixels:
// exp(-f.taau_sharpness d^2)), and how
// much of it goes into the history, by how close the nearest one is: over the
// jitter's 16 frames, every output pixel gets samples near its centre. The
// history is reprojected (Catmull-Rom) and clamped to the samples' range, as
// pt_taa does.
extern "C" __global__ void pt_taau(PtScene s, PtFrame f, PtBuffers b, const float* color, const float* prev,
                                   float* out, int ow, int oh) {
  const int io = blockIdx.x * blockDim.x + threadIdx.x;
  if (io >= ow * oh) return;
  const int X = io % ow, Y = io / ow;
  const float sx = (float)f.width / ow, sy = (float)f.height / oh;  // output pixel -> traced pixel
  const float cx = (X + 0.5f) * sx, cy = (Y + 0.5f) * sy;           // its centre, in traced pixels
  // the traced pixel whose (jittered) sample is nearest
  const int ix0 = min(max((int)floorf(cx - f.jitter_x + 0.5f), 0), f.width - 1);
  const int iy0 = min(max((int)floorf(cy - f.jitter_y + 0.5f), 0), f.height - 1);
  V3 sum = v3(0.f), m1 = v3(0.f), m2 = v3(0.f);
  float wsum = 0.f, wnear = 0.f;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int qx = min(max(ix0 + dx, 0), f.width - 1), qy = min(max(iy0 + dy, 0), f.height - 1);
      const V3 c = ld4(color, qy * f.width + qx);
      const float ox = (qx + f.jitter_x - cx) / sx, oy = (qy + f.jitter_y - cy) / sy;  // in output pixels
      const float w = __expf(-f.taau_sharpness * (ox * ox + oy * oy)) * taa_weight(f, c, f.cam_moved ? 0.f : 1.f);
      sum = sum + c * w;
      wsum += w;
      if (dx == 0 && dy == 0) wnear = w;
      const V3 y = to_ycocg(c);
      m1 = m1 + y;
      m2 = m2 + mul(y, y);
    }
  }
  const V3 cur = wsum > 1e-4f ? sum / wsum : ld4(color, iy0 * f.width + ix0);
  if (!f.taa || f.frame_idx == 0) { st4(out, io, cur); return; }
  m1 = m1 / 9.f;
  const V3 var = m2 / 9.f - mul(m1, m1);
  const V3 sigma = v3(sqrtf(fmaxf(var.x, 0.f)), sqrtf(fmaxf(var.y, 0.f)), sqrtf(fmaxf(var.z, 0.f)));
  const V3 lo = m1 - sigma * f.taa_clamp, hi = m1 + sigma * f.taa_clamp;

  // where the output pixel was last frame: its nearest sample's surface point,
  // carried by its instance's motion, then from the sample to the pixel's centre
  const int i0 = iy0 * f.width + ix0;
  const int inst = b.g_inst[i0];
  V3 rel;
  if (inst >= 0) {
    const Xf cu = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, inst);
    const Xf pr = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, inst);
    rel = xf_from_local(pr, xf_to_local(cu, ld4(b.g_pos, i0))) - ld3(f.prev.eye);
  } else {
    rel = camera_ray(f.cam, cx, cy);  // a direction
  }
  const float z = dot(rel, ld3(f.prev.w));
  bool have = false;
  V3 hist = v3(0.f);
  float speed = 0.f;
  if (z > 0.f) {
    const float d = f.prev.d / sx;  // the focal length in output pixels
    float uf = dot(rel, ld3(f.prev.u)) * (d / z) + ow * 0.5f;
    float vf = oh * 0.5f - dot(rel, ld3(f.prev.v)) * (d / z);
    if (inst >= 0) {
      uf += (X + 0.5f) - (ix0 + f.jitter_x) / sx;
      vf += (Y + 0.5f) - (iy0 + f.jitter_y) / sy;
    }
    const float x = uf - 0.5f, y = vf - 0.5f;
    if (x >= -0.5f && y >= -0.5f && x <= ow - 0.5f && y <= oh - 0.5f) {
      hist = history_catmull_rom(prev, ow, 0, 0, ow - 1, oh - 1, x, y);
      speed = sqrtf((x - X) * (x - X) + (y - Y) * (y - Y));
      have = true;
    }
  }
  if (!have) { st4(out, io, cur); return; }
  V3 hy = to_ycocg(hist);
  hy = v3(fminf(fmaxf(hy.x, lo.x), hi.x), fminf(fmaxf(hy.y, lo.y), hi.y), fminf(fmaxf(hy.z, lo.z), hi.z));
  // more of this frame where its samples land near the centre, or when moving;
  // as much as pt_taa takes on metal and glass, whose reflections do not move
  // with the surface the history is reprojected by
  const int mt = b.g_mat[i0];
  const float near = (mt == MAT_METAL || mt == MAT_DIELECTRIC) ? 1.f : f.taau_floor + (1.f - f.taau_floor) * fminf(1.f, wsum);
  const float alpha = fminf(f.taa_blend + 0.3f * fminf(speed * 0.25f, 1.f), 1.f) * near;
  st4(out, io, taa_blend(f, from_ycocg(hy), cur, alpha, taa_still(speed)));
}

// Averaging while nothing moves. TAA keeps a share of every new frame (10 %),
// so its noise settles at about what 19 frames average to and never below:
// with the camera still, small bright lights and noisy corners keep
// shimmering. Once the camera, the instances, the vertices and the settings
// have stayed the same for f.converge_delay frames (latched in still[5] when
// they last changed), the image shown is the mean of TAA's results since,
// which stops changing as the frames add up.
//
// pt_still (one thread): still[0] and still[1] are this frame's hashes of the
// vertices and the instances (pt_hash_words), still[2] and still[3] last
// frame's; still[4] counts the frames since anything changed.
extern "C" __global__ void pt_still(PtFrame f, PtBuffers b) {
  if (blockIdx.x != 0 || threadIdx.x != 0) return;
  unsigned long long* st = b.still;
  const bool changed = f.still_reset != 0 || st[0] != st[2] || st[1] != st[3];
  if (changed) {
    st[4] = 0ull;
    st[5] = (unsigned long long)max(f.converge_delay, 0);
  } else {
    st[4] += 1ull;
  }
  st[2] = st[0];
  st[3] = st[1];
}

// the mean of TAA's results (taa, at the output's resolution) since the
// delay, in mean. With tiles, each tile's pixels count from when that tile
// was last still (its camera and its place on the image), so a tile that
// turns or moves does not restart the others' averages; the gaps between
// tiles are not averaged.
extern "C" __global__ void pt_converge(PtFrame f, PtBuffers b, const float* taa, float* mean, int count) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) return;
  long long still = (long long)b.still[4];
  if (f.vp_tiles > 0) {  // (tiles trace at the output's resolution: i is the traced pixel)
    if (pixel_frozen(f, b, i)) return;  // (frozen: its average, kept)
    const int t = b.tile_of[i];
    still = t < 0 ? 0ll : min(still, (long long)b.tile_info[24 * t + 20]);
  }
  const long long n = still - (long long)b.still[5];
  const V3 c = ld4(taa, i);
  if (n <= 0) { st4(mean, i, c); return; }
  const float k = (float)min(n + 1, 1ll << 22);
  const V3 m = ld4(mean, i);
  st4(mean, i, m + (c - m) * (1.f / k));
}

// a value in [0, 1] as a color: blue, cyan, green, yellow, red
__device__ V3 heat(float t) {
  t = fminf(fmaxf(t, 0.f), 1.f);
  const V3 k[5] = {v3(0.05f, 0.05f, 0.6f), v3(0.f, 0.7f, 0.9f), v3(0.1f, 0.8f, 0.1f), v3(1.f, 0.9f, 0.f),
                   v3(0.9f, 0.1f, 0.05f)};
  const float x = t * 4.f;
  const int a = min((int)x, 3);
  return k[a] + (k[a + 1] - k[a]) * (x - a);
}

// The views (TinyPathTracer::view): the image, or one of the buffers behind it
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

// The frame (color: at the output's ow x oh, which may be larger than the
// traced f.width x f.height) into the pixel buffers, tonemapped and in sRGB,
// and its depth (of the nearest traced pixel), for OpenGL: bottom row first.
// Another f.view shows a buffer (of the nearest traced pixel) instead: the
// denoised diffuse light (diff) and reflections (spec), say.
)TINYPT",
R"TINYPT(extern "C" __global__ void pt_composite(PtFrame f, PtBuffers b, const float* color, unsigned* out_rgba,
                                        float* out_depth, int ow, int oh, const float* diff, const float* spec) {
  const int io = blockIdx.x * blockDim.x + threadIdx.x;
  if (io >= ow * oh) return;
  const int px = io % ow, py = io / ow;
  const int tx = min((int)((px + 0.5f) * f.width / ow), f.width - 1);
  const int ty = min((int)((py + 0.5f) * f.height / oh), f.height - 1);
  const int i = ty * f.width + tx;
  const int mt = b.g_mat[i];
  const int o = (oh - 1 - py) * ow + px;
  // the pixel's camera: its tile's, with tiles; in no tile, nothing (alpha 0: what is under it shows)
  PtCamera cam = f.cam;
  float m10 = f.proj_m10, m14 = f.proj_m14;
  if (f.vp_tiles > 0) {
    const int t = b.tile_of[i];
    if (t < 0) {
      out_rgba[o] = 0u;
      if (out_depth) out_depth[o] = 1.f;
      return;
    }
    cam = b.tile_cam[t];
    m10 = b.tile_proj[2 * t];
    m14 = b.tile_proj[2 * t + 1];
    const int set = b.tile_info[24 * t + 21];
    if (set >= 0 && b.tile_looks) {  // (a scene of its own: its exposure and tonemapping)
      f.exposure = b.tile_looks[set].exposure;
      f.tonemap = b.tile_looks[set].tonemap;
      f.contrast = b.tile_looks[set].contrast;
      f.saturation = b.tile_looks[set].saturation;
    }
  }
  V3 lin = ld4(color, io);
  bool tonemapped = true;  // the views of light are exposed and tonemapped as the image is
  if (f.view == VIEW_ALBEDO) {
    lin = ld4(b.g_albedo, i);
    tonemapped = false;
  } else if (f.view == VIEW_NORMAL) {
    lin = mt >= 0 ? ld4(b.g_norm, i) * 0.5f + v3(0.5f) : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_DEPTH) {
    // 0.5 at 100 near planes (the demos' camera distance), white near, black far
    const float near = m14 / (m10 - 1.f);
    const float z = mt >= 0 ? fmaxf(dot(ld4(b.g_pos, i) - ld3(cam.eye), ld3(cam.w)), 0.f) : 1e30f;
    lin = v3(1.f - z / (z + 100.f * fabsf(near)));
    tonemapped = false;
  } else if (f.view == VIEW_DIFFUSE) {
    lin = mt == MAT_LAMBERTIAN ? ld4(diff, i) : v3(0.f);
  } else if (f.view == VIEW_SPECULAR) {
    lin = mt >= 0 ? ld4(spec, i) : v3(0.f);
  } else if (f.view == VIEW_NOISY) {  // this frame's, before the denoiser and TAA
    lin = ld4(b.g_albedo, i);
    if (mt == MAT_LAMBERTIAN) lin = mul(lin, ld4(b.curr_diff, i)) + ld4(b.curr_spec, i);
    else if (mt >= 0) lin = ld4(b.curr_spec, i);
  } else if (f.view == VIEW_HISTORY) {  // the denoiser's frames of history
    lin = mt >= 0 ? heat(b.hist_len[i] / fmaxf(f.history_frames, 1.f)) : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_VARIANCE) {  // the denoiser's estimate of the noise: sigma / mean
    const float l = luminance(ld4(diff, i));
    lin = mt == MAT_LAMBERTIAN ? heat(sqrtf(b.var[i]) / fmaxf(l, 1e-3f)) : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_MATERIAL) {  // Lambertian grey, metal gold, glass blue, emissive white
    const V3 m[4] = {v3(0.5f), v3(0.9f, 0.7f, 0.2f), v3(0.3f, 0.6f, 1.f), v3(1.f)};
    lin = mt >= 0 && mt < 4 ? m[mt] : v3(0.f);
    tonemapped = false;
  } else if (f.view == VIEW_COAT) {  // thin panes' reflectance in front of the surface
    lin = b.g_coat[i] > 0.f ? heat(b.g_coat[i] * 4.f) : v3(0.f);
    tonemapped = false;
  }
  if (tonemapped) {
    lin = lin * f.exposure;
    if (f.tonemap == TONEMAP_ACES) {
      lin = v3(aces(lin.x), aces(lin.y), aces(lin.z));
    } else if (f.tonemap == TONEMAP_REINHARD) {
      lin = v3(fmaxf(lin.x, 0.f), fmaxf(lin.y, 0.f), fmaxf(lin.z, 0.f));
      lin = lin / (1.f + maxc(lin));
    }
  }
  V3 sc = v3(linear_to_srgb(lin.x), linear_to_srgb(lin.y), linear_to_srgb(lin.z));
  if (tonemapped && (f.contrast != 1.f || f.saturation != 1.f)) {
    // contrast and saturation, in sRGB
    sc = v3(fminf(fmaxf(0.5f + (sc.x - 0.5f) * f.contrast, 0.f), 1.f),
            fminf(fmaxf(0.5f + (sc.y - 0.5f) * f.contrast, 0.f), 1.f),
            fminf(fmaxf(0.5f + (sc.z - 0.5f) * f.contrast, 0.f), 1.f));
    const float luma = 0.299f * sc.x + 0.587f * sc.y + 0.114f * sc.z;
    sc = v3(luma) + (sc - v3(luma)) * f.saturation;
  }
  out_rgba[o] = srgb_byte(sc.x) | (srgb_byte(sc.y) << 8) | (srgb_byte(sc.z) << 16) | (255u << 24);
  if (out_depth) {
    float depth = 1.f;
    if (f.write_depth != 0 && mt >= 0) {
      const float z = fmaxf(dot(ld4(b.g_pos, i) - ld3(cam.eye), ld3(cam.w)), 1e-12f);
      depth = fminf(fmaxf(0.5f * (m14 / z - m10) + 0.5f, 0.f), 1.f);
    }
    out_depth[o] = depth;
  }
}
)TINYPT",

// ---------------------------------------------------------------------------
// BVH construction: bounds, Morton codes, a radix sort, Karras' hierarchy,
// bottom-up boxes. Boxes are 6 floats (min, max); an empty box has min +inf
// and max -inf.
// ---------------------------------------------------------------------------
R"TINYPT(
__device__ __forceinline__ unsigned float_flip(float f) {
  const unsigned u = __float_as_uint(f);
  return (u & 0x80000000u) ? ~u : (u | 0x80000000u);
}
__device__ __forceinline__ float float_unflip(unsigned u) {
  return __uint_as_float((u & 0x80000000u) ? (u & 0x7fffffffu) : ~u);
}
__device__ __forceinline__ void empty_box(float* o) {
  o[0] = o[1] = o[2] = PT_INF;
  o[3] = o[4] = o[5] = -PT_INF;
}

// a triangle's box in its shape's frame, for triangles first .. first + n - 1
extern "C" __global__ void pt_triangle_boxes(const float* vertices, const int* tri_vertices, int first, int n,
                                             float* boxes) {
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= n) return;
  const int* tv = tri_vertices + 3 * (first + k);
  const V3 a = ld3(vertices + 9 * tv[0]), b = ld3(vertices + 9 * tv[1]), c = ld3(vertices + 9 * tv[2]);
  float* o = boxes + 6 * k;
  o[0] = fminf(fminf(a.x, b.x), c.x); o[1] = fminf(fminf(a.y, b.y), c.y); o[2] = fminf(fminf(a.z, b.z), c.z);
  o[3] = fmaxf(fmaxf(a.x, b.x), c.x); o[4] = fmaxf(fmaxf(a.y, b.y), c.y); o[5] = fmaxf(fmaxf(a.z, b.z), c.z);
}

// the leaves' boxes of all shapes' BVHs from the vertex buffer as it is now
// each leaf's box, and its packed record: the triangle as a, b - a, c - a
// and its index
extern "C" __global__ void pt_blas_leaf_boxes(const float* vertices, const int* tri_vertices, const int* leaves,
                                              int count, const int* prim, float* box, float* packed) {
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= count) return;
  const int node = leaves[k];
  const int tri = prim[node];
  const int* tv = tri_vertices + 3 * tri;
  const V3 a = ld3(vertices + 9 * tv[0]), b = ld3(vertices + 9 * tv[1]), c = ld3(vertices + 9 * tv[2]);
  float* o = box + 6 * node;
  o[0] = fminf(fminf(a.x, b.x), c.x); o[1] = fminf(fminf(a.y, b.y), c.y); o[2] = fminf(fminf(a.z, b.z), c.z);
  o[3] = fmaxf(fmaxf(a.x, b.x), c.x); o[4] = fmaxf(fmaxf(a.y, b.y), c.y); o[5] = fmaxf(fmaxf(a.z, b.z), c.z);
  const V3 e1 = b - a, e2 = c - a;
  float4* q = reinterpret_cast<float4*>(packed) + 4 * node;
  q[0] = make_float4(a.x, a.y, a.z, e1.x);
  q[1] = make_float4(e1.y, e1.z, e2.x, e2.y);
  q[2] = make_float4(e2.z, __int_as_float(tri), 0.f, 0.f);
}

// each instance's world box: its shape's box (its BVH's root, or the unit
// sphere's) under the instance's transform; empty for an instance that is not
// traced or that is invisible (alpha 0)
extern "C" __global__ void pt_instance_boxes(PtScene s, float* boxes) {
  const int slot = blockIdx.x * blockDim.x + threadIdx.x;
  if (slot >= s.num_instances) return;
  float* o = boxes + 6 * slot;
  const int shape = s.inst_shape[slot];
  const float4 col = reinterpret_cast<const float4*>(s.inst_color)[slot];
  if (shape < 0 || !(col.w > 0.f)) { empty_box(o); return; }
  const PtShape& sh = s.shapes[shape];
  V3 lo, hi;
  if (sh.kind == KIND_SPHERE) {
    lo = v3(-0.5f); hi = v3(0.5f);
  } else {
    if (sh.num_tris <= 0) { empty_box(o); return; }
    const float* rb = s.blas_box + 6 * sh.node_offset;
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

// Moving instances (TinyPathTracer::moving_history): an instance that moved
// since last frame (more than 0.2 % of its size, turned more than about 0.2
// degrees, or scaled; not a resting body's jitter) adds its regions to `out`
// (13 floats: its box now, last frame's, each widened by half its size, where
// its shadow and its occlusion of the sky and of the bounce light fall; its
// slot). The denoiser keeps little history around it, and none where it was
// and is no longer (temporal_body): the light there changed, and does not
// linger.
extern "C" __global__ void pt_moving(PtScene s, const float* boxes, float* out, int* count) {
  const int slot = blockIdx.x * blockDim.x + threadIdx.x;
  if (slot >= s.num_instances) return;
  const float* bx = boxes + 6 * slot;
  if (!(bx[0] <= bx[3])) return;
  const Xf cur = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, slot);
  const Xf pr = load_xf(s.prev_pos, s.prev_orn, s.prev_scale, slot);
  V3 lo = ld3(bx), hi = ld3(bx + 3);
  const float size = length(hi - lo);
  const float turn = fabsf(cur.q.x * pr.q.x + cur.q.y * pr.q.y + cur.q.z * pr.q.z + cur.q.w * pr.q.w);
  const bool moved = length(cur.p - pr.p) > 0.002f * size || turn < 0.9999985f ||
                     length(cur.s - pr.s) > 1e-4f * length(cur.s);
  if (!moved) return;
  // last frame's box: the instance's local box through last frame's transform
  const int shape = s.inst_shape[slot];
  const PtShape& sh = s.shapes[shape];
  V3 llo = v3(-0.5f), lhi = v3(0.5f);
  if (sh.kind != KIND_SPHERE) {
    const float* rb = s.blas_box + 6 * sh.node_offset;
    llo = ld3(rb);
    lhi = ld3(rb + 3);
  }
  const V3 c = mul((llo + lhi) * 0.5f, pr.s), e = vabs(mul((lhi - llo) * 0.5f, pr.s));
  const V3 r0 = qrot(pr.q, v3(1.f, 0.f, 0.f)), r1 = qrot(pr.q, v3(0.f, 1.f, 0.f)), r2 = qrot(pr.q, v3(0.f, 0.f, 1.f));
  const V3 we = vabs(r0) * e.x + vabs(r1) * e.y + vabs(r2) * e.z;
  const V3 wc = qrot(pr.q, c) + pr.p;
  const V3 plo = wc - we, phi = wc + we;
  const float pad = 0.5f * fmaxf(fmaxf(hi.x - lo.x, hi.y - lo.y), hi.z - lo.z);
  const int k = atomicAdd(count, 1);
  if (k >= PT_MAX_MOVING) return;
  float* o = out + 13 * k;
  o[0] = lo.x - pad; o[1] = lo.y - pad; o[2] = lo.z - pad;
  o[3] = hi.x + pad; o[4] = hi.y + pad; o[5] = hi.z + pad;
  o[6] = plo.x - pad; o[7] = plo.y - pad; o[8] = plo.z - pad;
  o[9] = phi.x + pad; o[10] = phi.y + pad; o[11] = phi.z + pad;
  o[12] = (float)slot;
}

// the emissive triangles (instance slot, triangle) in world space, see
// sample_tri_light()
extern "C" __global__ void pt_tri_lights(PtScene s, const int* ids, int count, float* out) {
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= count) return;
  const int slot = ids[2 * k], tri = ids[2 * k + 1];
  const Xf x = load_xf(s.inst_pos, s.inst_orn, s.inst_scale, slot);
  V3 a, b, c;
  tri_points(s, tri, a, b, c);
  a = xf_from_local(x, a);
  b = xf_from_local(x, b);
  c = xf_from_local(x, c);
  const V3 e1 = b - a, e2 = c - a;
  const float area = 0.5f * length(cross(e1, e2));
  const V3 emit = ld3(s.shapes[s.inst_shape[slot]].emission);
  const float4 col = reinterpret_cast<const float4*>(s.inst_color)[slot];
  float* o = out + 16 * k;
  o[0] = a.x; o[1] = a.y; o[2] = a.z; o[3] = e1.x; o[4] = e1.y; o[5] = e1.z; o[6] = e2.x; o[7] = e2.y; o[8] = e2.z;
  o[9] = emit.x; o[10] = emit.y; o[11] = emit.z;
  o[12] = area;
  o[13] = (col.w > 0.f && area > 0.f) ? luminance(emit) * area : 0.f;
  o[14] = (float)slot; o[15] = (float)s.shapes[s.inst_shape[slot]].single_sided_emission;
}

// the running sum of the emitters' powers, in one block of PT_CDF_THREADS:
// each thread sums its chunk, a scan of the chunks' sums gives each chunk's
// start, then each thread writes its chunk's running sums
#define PT_CDF_THREADS 1024
extern "C" __global__ void pt_tri_light_cdf(const float* lights, int count, float* cdf) {
  __shared__ float part[PT_CDF_THREADS];
  const int t = threadIdx.x;
  const int chunk = (count + PT_CDF_THREADS - 1) / PT_CDF_THREADS;
  const int lo = min(t * chunk, count), hi = min(lo + chunk, count);
  float sum = 0.f;
  for (int k = lo; k < hi; ++k) sum += lights[16 * k + 13];
  part[t] = sum;
  __syncthreads();
  for (int off = 1; off < PT_CDF_THREADS; off <<= 1) {
    const float add = t >= off ? part[t - off] : 0.f;
    __syncthreads();
    part[t] += add;
    __syncthreads();
  }
  float run = t > 0 ? part[t - 1] : 0.f;
  for (int k = lo; k < hi; ++k) {
    run += lights[16 * k + 13];
    cdf[k] = run;
  }
}

// Tiles that see only some instances (a scene of their own): for tile
// blockIdx.x, the running sum of the powers of the emitters it sees (vis: its
// words of bits), as pt_tri_light_cdf, so that it samples its own emitters
// and not the other scenes'
__device__ __forceinline__ float tile_light_power(const float* lights, const unsigned* vis, int k) {
  const int slot = (int)lights[16 * k + 14];
  return ((vis[slot >> 5] >> (slot & 31)) & 1u) ? lights[16 * k + 13] : 0.f;
}
extern "C" __global__ void pt_tile_light_cdf(const float* lights, int count, const unsigned* vis, int words,
                                             float* cdf) {
  __shared__ float part[PT_CDF_THREADS];
  const unsigned* v = vis + (size_t)blockIdx.x * words;
  float* out = cdf + (size_t)blockIdx.x * count;
  const int t = threadIdx.x;
  const int chunk = (count + PT_CDF_THREADS - 1) / PT_CDF_THREADS;
  const int lo = min(t * chunk, count), hi = min(lo + chunk, count);
  float sum = 0.f;
  for (int k = lo; k < hi; ++k) sum += tile_light_power(lights, v, k);
  part[t] = sum;
  __syncthreads();
  for (int off = 1; off < PT_CDF_THREADS; off <<= 1) {
    const float add = t >= off ? part[t - off] : 0.f;
    __syncthreads();
    part[t] += add;
    __syncthreads();
  }
  float run = t > 0 ? part[t - 1] : 0.f;
  for (int k = lo; k < hi; ++k) {
    run += tile_light_power(lights, v, k);
    out[k] = run;
  }
}

extern "C" __global__ void pt_bounds_init(unsigned* bounds) {
  if (threadIdx.x < 3) { bounds[threadIdx.x] = 0xffffffffu; bounds[3 + threadIdx.x] = 0u; }
}

// the box of the boxes' centres, as order-preserving unsigned ints
extern "C" __global__ void pt_centroid_bounds(const float* boxes, int n, unsigned* bounds) {
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  unsigned lo[3] = {0xffffffffu, 0xffffffffu, 0xffffffffu}, hi[3] = {0u, 0u, 0u};
  if (k < n) {
    const float* b = boxes + 6 * k;
    if (b[0] <= b[3]) {
      for (int a = 0; a < 3; ++a) {
        const unsigned c = float_flip(0.5f * (b[a] + b[3 + a]));
        lo[a] = c; hi[a] = c;
      }
    }
  }
  for (int off = 16; off > 0; off >>= 1) {
    for (int a = 0; a < 3; ++a) {
      lo[a] = min(lo[a], __shfl_xor_sync(0xffffffffu, lo[a], off));
      hi[a] = max(hi[a], __shfl_xor_sync(0xffffffffu, hi[a], off));
    }
  }
  if ((threadIdx.x & 31) == 0) {
    for (int a = 0; a < 3; ++a) {
      if (lo[a] != 0xffffffffu) atomicMin(bounds + a, lo[a]);
      if (hi[a] != 0u) atomicMax(bounds + 3 + a, hi[a]);
    }
  }
}

__device__ __forceinline__ unsigned expand_bits(unsigned v) {
  v = (v * 0x00010001u) & 0xFF0000FFu;
  v = (v * 0x00000101u) & 0x0F00F00Fu;
  v = (v * 0x00000011u) & 0xC30C30C3u;
  v = (v * 0x00000005u) & 0x49249249u;
  return v;
}

// 30-bit Morton codes of the boxes' centres; empty boxes sort last
extern "C" __global__ void pt_morton(const float* boxes, int n, const unsigned* bounds, unsigned* keys,
                                     unsigned* vals) {
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= n) return;
  vals[k] = (unsigned)k;
  const float* b = boxes + 6 * k;
  if (!(b[0] <= b[3])) { keys[k] = 0xffffffffu; return; }
  unsigned code = 0;
  for (int a = 0; a < 3; ++a) {
    const float lo = float_unflip(bounds[a]), hi = float_unflip(bounds[3 + a]);
    const float c = 0.5f * (b[a] + b[3 + a]);
    const float t = hi > lo ? (c - lo) / (hi - lo) : 0.5f;
    const unsigned q = (unsigned)fminf(fmaxf(t * 1024.f, 0.f), 1023.f);
    code |= expand_bits(q) << (2 - a);
  }
  keys[k] = code;
}

// LSD radix sort of (key, value) pairs, 8 bits a pass: per-tile digit
// histograms, one scan over them, a stable scatter.
#define RS_THREADS 256
#define RS_ITEMS 16
#define RS_TILE (RS_THREADS * RS_ITEMS)

extern "C" __global__ void pt_rs_histogram(const unsigned* keys, int n, int shift, unsigned* hist) {
  __shared__ unsigned h[256];
  h[threadIdx.x] = 0u;
  __syncthreads();
  const int base = blockIdx.x * RS_TILE;
  for (int k = 0; k < RS_ITEMS; ++k) {
    const int i = base + k * RS_THREADS + threadIdx.x;
    if (i < n) atomicAdd(h + ((keys[i] >> shift) & 255u), 1u);
  }
  __syncthreads();
  hist[threadIdx.x * gridDim.x + blockIdx.x] = h[threadIdx.x];
}

// exclusive scan in place, one block of 1024 threads
extern "C" __global__ void pt_rs_scan(unsigned* data, int count) {
  __shared__ unsigned sums[1024];
  const int t = threadIdx.x;
  const int per = (count + 1023) / 1024;
  const int begin = min(t * per, count), end = min(begin + per, count);
  unsigned sum = 0u;
  for (int k = begin; k < end; ++k) sum += data[k];
  sums[t] = sum;
  __syncthreads();
  for (int off = 1; off < 1024; off <<= 1) {
    const unsigned v = t >= off ? sums[t - off] : 0u;
    __syncthreads();
    sums[t] += v;
    __syncthreads();
  }
  unsigned run = t > 0 ? sums[t - 1] : 0u;
  for (int k = begin; k < end; ++k) {
    const unsigned x = data[k];
    data[k] = run;
    run += x;
  }
}

extern "C" __global__ void pt_rs_scatter(const unsigned* keys_in, const unsigned* vals_in, unsigned* keys_out,
                                         unsigned* vals_out, int n, int shift, const unsigned* hist) {
  __shared__ unsigned digit_base[256];
  __shared__ unsigned warp_count[8][256];
  const int t = threadIdx.x, lane = t & 31, warp = t >> 5;
  digit_base[t] = hist[t * gridDim.x + blockIdx.x];
  const int base = blockIdx.x * RS_TILE;
  for (int k = 0; k < RS_ITEMS; ++k) {
    for (int w = 0; w < 8; ++w) warp_count[w][t] = 0u;
    __syncthreads();
    const int i = base + k * RS_THREADS + t;
    const bool valid = i < n;
    const unsigned key = valid ? keys_in[i] : 0u;
    const unsigned digit = (key >> shift) & 255u;
    const unsigned valid_mask = __ballot_sync(0xffffffffu, valid);
)TINYPT",
R"TINYPT(    const unsigned peers = __match_any_sync(0xffffffffu, valid ? digit : 256u + (unsigned)lane) & valid_mask;
    const unsigned rank = __popc(peers & ((1u << lane) - 1u));
    if (valid && rank == 0u) warp_count[warp][digit] = __popc(peers);
    __syncthreads();
    unsigned run = 0u;
    for (int w = 0; w < 8; ++w) {
      const unsigned c = warp_count[w][t];
      warp_count[w][t] = run;
      run += c;
    }
    __syncthreads();
    if (valid) {
      const unsigned dst = digit_base[digit] + warp_count[warp][digit] + rank;
      keys_out[dst] = key;
      vals_out[dst] = vals_in[i];
    }
    __syncthreads();
    digit_base[t] += run;
    __syncthreads();
  }
}

// Karras (2012): internal node i of n - 1, from the sorted keys; ties broken by
// index. Internal nodes base .. base + n - 2, leaves base + n - 1 .. .
__device__ __forceinline__ int pt_delta(const unsigned* keys, int n, int i, int j) {
  if (j < 0 || j >= n) return -1;
  const unsigned a = keys[i], b = keys[j];
  if (a == b) return 32 + __clz((unsigned)(i ^ j));
  return __clz(a ^ b);
}

extern "C" __global__ void pt_karras(const unsigned* keys, int n, int base, int* child, int* parent) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n - 1) return;
  const int d = (pt_delta(keys, n, i, i + 1) - pt_delta(keys, n, i, i - 1)) >= 0 ? 1 : -1;
  const int dmin = pt_delta(keys, n, i, i - d);
  int lmax = 2;
  while (pt_delta(keys, n, i, i + lmax * d) > dmin) lmax <<= 1;
  int l = 0;
  for (int t = lmax >> 1; t >= 1; t >>= 1) {
    if (pt_delta(keys, n, i, i + (l + t) * d) > dmin) l += t;
  }
  const int j = i + l * d;
  const int dnode = pt_delta(keys, n, i, j);
  int s = 0, t = l;
  do {
    t = (t + 1) >> 1;
    if (pt_delta(keys, n, i, i + (s + t) * d) > dnode) s += t;
  } while (t > 1);
  const int gamma = i + s * d + min(d, 0);
  const int first_leaf = base + n - 1;
  const int left = min(i, j) == gamma ? first_leaf + gamma : base + gamma;
  const int right = max(i, j) == gamma + 1 ? first_leaf + gamma + 1 : base + gamma + 1;
  child[2 * (base + i)] = left;
  child[2 * (base + i) + 1] = right;
  parent[left] = base + i;
  parent[right] = base + i;
}

// leaf j: primitive prim_offset + vals[j], with its box
extern "C" __global__ void pt_leaves(const unsigned* vals, const float* prim_boxes, int n, int base,
                                     int prim_offset, int* prim, float* box) {
  const int j = blockIdx.x * blockDim.x + threadIdx.x;
  if (j >= n) return;
  const int node = base + n - 1 + j;
  const int p = (int)vals[j];
  prim[node] = prim_offset + p;
  for (int a = 0; a < 6; ++a) box[6 * node + a] = prim_boxes[6 * p + a];
}

// Internal nodes' boxes from their children's, bottom up: a thread climbs
// from each leaf, the second to reach a node goes on. flags start at 0. With
// packed (the BLAS), each internal node's packed record too: its children's
// boxes and ids.
extern "C" __global__ void pt_refit(const int* leaves, int first_leaf, int count, const int* parent,
                                    const int* child, float* box, int* flags, float* packed) {
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= count) return;
  int node = leaves ? leaves[k] : first_leaf + k;
  int p = parent[node];
  while (p >= 0) {
    __threadfence();
    if (atomicAdd(flags + p, 1) == 0) return;
    const volatile float* a = box + 6 * child[2 * p];
    const volatile float* b = box + 6 * child[2 * p + 1];
    float* o = box + 6 * p;
    for (int c = 0; c < 3; ++c) {
      o[c] = fminf(a[c], b[c]);
      o[3 + c] = fmaxf(a[3 + c], b[3 + c]);
    }
    if (packed) {
      float4* q = reinterpret_cast<float4*>(packed) + 4 * p;
      q[0] = make_float4(a[0], a[1], a[2], a[3]);
      q[1] = make_float4(a[4], a[5], b[0], b[1]);
      q[2] = make_float4(b[2], b[3], b[4], b[5]);
      q[3] = make_float4(__int_as_float(child[2 * p]), __int_as_float(child[2 * p + 1]), 0.f, 0.f);
    }
    p = parent[p];
  }
}
)TINYPT",
};

#endif  // TINY_PATH_TRACER_CUDA_H
