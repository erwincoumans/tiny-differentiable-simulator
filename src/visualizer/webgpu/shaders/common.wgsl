// Shared WGSL types, uniforms, math, BVH traversal, PBR materials, lights,
// reprojection, and SHARC helpers for TinyPathTracer WebGPU.
// Ported 1:1 from src/visualizer/cuda/tiny_path_tracer_cuda.h and metal/.

const PT_PI: f32 = 3.14159265358979323846;
const MAT_LAMBERTIAN: i32 = 0;
const MAT_METAL: i32 = 1;
const MAT_DIELECTRIC: i32 = 2;
const MAT_EMISSIVE: i32 = 3;
const KIND_MESH: i32 = 0;
const KIND_SPHERE: i32 = 1;
const SHARC_TABLE_SIZE: u32 = 524288u; // 1 << 19
const SHARC_MASK: u32 = 524287u;
const SHARC_CELL_PER_DISTANCE: f32 = 0.02;
const SHARC_STALE_FRAMES: f32 = 128.0;
const TONEMAP_ACES: i32 = 1;
const TONEMAP_REINHARD: i32 = 2;
const PT_STACK: i32 = 64;
const PT_MAX_MOVING: i32 = 1024;
const PT_SHAPE_WORDS: u32 = 32u;
const PT_RES_WORDS: u32 = 8u;

struct PtUniforms {
  // Offsets into scene_data (in u32 words)
  off0: vec4<u32>,         // vertices, inst_pos, inst_orn, inst_color
  off1: vec4<u32>,         // inst_scale, prev_pos, prev_orn, prev_scale
  off2: vec4<u32>,         // inst_shape, shapes, tri_vertices, blas_box
  off3: vec4<u32>,         // blas_node, tlas_child, tlas_box, tlas_prim
  off4: vec4<u32>,         // textures, srgb_lut, environments, surface_data
  off5: vec4<u32>,         // tri_lights, tri_light_cdf, moving_boxes, moving_count
  scene_meta: vec4<i32>,   // num_instances, tlas_leaves, tri_light_count, sharc_mask
  scene_eps: vec4<f32>,    // eps_abs, eps_rel, 0, 0

  // Lights
  up_envrot: vec4<f32>,         // up.xyz, env_rotation
  sky_zenith_scale: vec4<f32>,  // sky_zenith.rgb, env_scale
  sky_horizon_sunon: vec4<f32>, // sky_horizon.rgb, f32(sun_on)
  sky_ground_suncos: vec4<f32>, // sky_ground.rgb, sun_cos
  env_tex: vec4<i32>,           // offset, width, height, filter
  sun_dir_lampon: vec4<f32>,    // sun_dir.xyz, f32(lamp_on)
  sun_rad_lamparea: vec4<f32>,  // sun_radiance.rgb, lamp_area
  sun_disk_lampseen: vec4<f32>, // sun_disk.rgb, f32(lamp_seen)
  lamp_q_sphere: vec4<f32>,     // lamp_q.xyz, f32(lamp_sphere)
  lamp_u_radius: vec4<f32>,     // lamp_u.xyz, lamp_radius
  lamp_v_bgon: vec4<f32>,       // lamp_v.xyz, f32(bg_on)
  lamp_n_pad: vec4<f32>,        // lamp_n.xyz, 0
  lamp_emit_pad: vec4<f32>,     // lamp_emit.rgb, 0
  bg0: vec4<f32>,               // top-left rgb
  bg1: vec4<f32>,               // top-right rgb
  bg2: vec4<f32>,               // bottom-left rgb
  bg3: vec4<f32>,               // bottom-right rgb

  // Cameras
  cam_eye_d: vec4<f32>,
  cam_u: vec4<f32>,
  cam_v: vec4<f32>,
  cam_w: vec4<f32>,
  cam_corner: vec4<f32>,
  prev_eye_d: vec4<f32>,
  prev_u: vec4<f32>,
  prev_v: vec4<f32>,
  prev_w: vec4<f32>,
  prev_corner: vec4<f32>,

  // Frame & settings
  dims: vec4<i32>,          // w, h, out_w, out_h
  frame_flags: vec4<i32>,   // frame_idx, cam_moved, tonemap, view
  jitter_proj: vec4<f32>,   // jitter_x, jitter_y, proj_m10, proj_m14
  grade: vec4<f32>,         // exposure, contrast, saturation, clamp_indirect
  taa_params: vec4<f32>,    // taa_blend, taa_clamp, taau_sharpness, taau_floor
  hist_params: vec4<f32>,   // history_frames, spec_history_frames, history_clamp, f32(moving_history)
  trace_params: vec4<i32>,  // sharc_tile, taa_on, spec_bounces, coat_samples
  pingpong: vec4<i32>,      // gi, hi, ti, res_ping
  converge_info: vec4<i32>, // still_frames, converge_delay, current_albedo, num_sharc_samples
  final_slots: vec4<i32>,   // final_diff_slot (0=hist,1=den0,2=den1), final_spec_slot (0=hist,1=spec0,2=spec1), final_color_slot (0=taa,1=mean), 0
};

@group(0) @binding(0) var<uniform> U: PtUniforms;
@group(0) @binding(1) var<storage, read> scene_data: array<u32>;
@group(0) @binding(2) var<storage, read> texels: array<u32>;

// -- Low-level scene_data accessors ------------------------------------------

fn s_f32(idx: u32) -> f32 { return bitcast<f32>(scene_data[idx]); }
fn s_i32(idx: u32) -> i32 { return bitcast<i32>(scene_data[idx]); }
fn s_u32(idx: u32) -> u32 { return scene_data[idx]; }

fn s_vec3(base: u32) -> vec3<f32> {
  return vec3<f32>(s_f32(base), s_f32(base + 1u), s_f32(base + 2u));
}

fn s_vec4(base: u32, i: u32) -> vec4<f32> {
  let o = base + i * 4u;
  return vec4<f32>(s_f32(o), s_f32(o + 1u), s_f32(o + 2u), s_f32(o + 3u));
}

// -- Shape & Texture structs unpacked from scene_data ------------------------

struct PtShape {
  kind: i32,
  vertex_offset: i32,
  tri_offset: i32,
  num_tris: i32,
  node_offset: i32,
  texture: i32,
  material: i32,
  param: f32,
  emission: vec3<f32>,
  alpha_test: i32,
  coat: f32,
  coat_fuzz: f32,
  coat_grazing: f32,
  normal_texture: i32,
  roughness_texture: i32,
  normal_scale: f32,
  roughness: f32,
  tangent_offset: i32,
  film_offset: i32,
  film_size: i32,
  anisotropy: f32,
  tangent_cos: f32,
  tangent_sin: f32,
  absorption: vec3<f32>,
  single_sided_emission: i32,
};

fn load_shape(shape_idx: i32) -> PtShape {
  let b = U.off2.y + u32(shape_idx) * PT_SHAPE_WORDS;
  var sh: PtShape;
  sh.kind = s_i32(b + 0u);
  sh.vertex_offset = s_i32(b + 1u);
  sh.tri_offset = s_i32(b + 2u);
  sh.num_tris = s_i32(b + 3u);
  sh.node_offset = s_i32(b + 4u);
  sh.texture = s_i32(b + 5u);
  sh.material = s_i32(b + 6u);
  sh.param = s_f32(b + 7u);
  sh.emission = vec3<f32>(s_f32(b + 8u), s_f32(b + 9u), s_f32(b + 10u));
  sh.alpha_test = s_i32(b + 11u);
  sh.coat = s_f32(b + 12u);
  sh.coat_fuzz = s_f32(b + 13u);
  sh.coat_grazing = s_f32(b + 14u);
  sh.normal_texture = s_i32(b + 15u);
  sh.roughness_texture = s_i32(b + 16u);
  sh.normal_scale = s_f32(b + 17u);
  sh.roughness = s_f32(b + 18u);
  sh.tangent_offset = s_i32(b + 19u);
  sh.film_offset = s_i32(b + 20u);
  sh.film_size = s_i32(b + 21u);
  sh.anisotropy = s_f32(b + 22u);
  sh.tangent_cos = s_f32(b + 23u);
  sh.tangent_sin = s_f32(b + 24u);
  sh.absorption = vec3<f32>(s_f32(b + 25u), s_f32(b + 26u), s_f32(b + 27u));
  sh.single_sided_emission = s_i32(b + 28u);
  return sh;
}

struct PtTexture {
  offset: i32,
  width: i32,
  height: i32,
  filt: i32,
};

fn load_texture(tex_idx: i32) -> PtTexture {
  let b = U.off4.x + u32(tex_idx) * 4u;
  return PtTexture(s_i32(b), s_i32(b + 1u), s_i32(b + 2u), s_i32(b + 3u));
}

// -- Math, quaternions, transforms, RNG, color -------------------------------

fn safe_normalize(a: vec3<f32>) -> vec3<f32> {
  let l = length(a);
  return select(vec3<f32>(0.0), a / l, l > 0.0);
}

fn maxc(a: vec3<f32>) -> f32 { return max(max(a.x, a.y), a.z); }
fn luminance(c: vec3<f32>) -> f32 { return 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z; }

fn load_quat(base: u32, i: u32) -> vec4<f32> {
  let f = s_vec4(base, i);
  let l = length(f);
  return select(vec4<f32>(0.0, 0.0, 0.0, 1.0), f / l, l > 1e-12);
}

fn qrot(q: vec4<f32>, v: vec3<f32>) -> vec3<f32> {
  let u = q.xyz;
  return u * (2.0 * dot(u, v)) + v * (q.w * q.w - dot(u, u)) + cross(u, v) * (2.0 * q.w);
}

fn qrot_inv(q: vec4<f32>, v: vec3<f32>) -> vec3<f32> {
  return qrot(vec4<f32>(-q.xyz, q.w), v);
}

struct Xf { p: vec3<f32>, q: vec4<f32>, s: vec3<f32> };

fn safe_scale(s: f32) -> f32 {
  if (abs(s) < 1e-12) { return select(1e-12, -1e-12, s < 0.0); }
  return s;
}

fn load_xf(pos_off: u32, orn_off: u32, scale_off: u32, i: i32) -> Xf {
  let ui = u32(i);
  let p = s_vec4(pos_off, ui).xyz;
  let q = load_quat(orn_off, ui);
  let sv = s_vec4(scale_off, ui).xyz;
  return Xf(p, q, vec3<f32>(safe_scale(sv.x), safe_scale(sv.y), safe_scale(sv.z)));
}

fn xf_to_local(x: Xf, p: vec3<f32>) -> vec3<f32> { return qrot_inv(x.q, p - x.p) / x.s; }
fn xf_dir_to_local(x: Xf, d: vec3<f32>) -> vec3<f32> { return qrot_inv(x.q, d) / x.s; }
fn xf_from_local(x: Xf, l: vec3<f32>) -> vec3<f32> { return qrot(x.q, l * x.s) + x.p; }
fn xf_normal_from_local(x: Xf, n: vec3<f32>) -> vec3<f32> { return safe_normalize(qrot(x.q, n / x.s)); }
fn xf_normal_to_local(x: Xf, n: vec3<f32>) -> vec3<f32> { return qrot_inv(x.q, n) * x.s; }

fn rand_pcg(state: u32) -> u32 {
  let b = state * 747796405u + 2891336453u;
  let c = ((b >> ((b >> 28u) + 4u)) ^ b) * 277803737u;
  return (c >> 22u) ^ c;
}

fn rand_init(seed: i32, offset: i32) -> u32 {
  return rand_pcg(bitcast<u32>(seed) + rand_pcg(bitcast<u32>(offset)));
}

fn randf(state: ptr<function, u32>) -> f32 {
  *state = rand_pcg(*state);
  return f32(*state >> 8u) * (1.0 / 16777216.0);
}

fn r2_sample(n: u32, o1: u32, o2: u32) -> vec2<f32> {
  let u1 = f32((o1 + n * 3242174889u) >> 8u) * (1.0 / 16777216.0);
  let u2 = f32((o2 + n * 2447445414u) >> 8u) * (1.0 / 16777216.0);
  return vec2<f32>(u1, u2);
}

fn ign(x: f32, y: f32) -> f32 {
  let f = 0.06711056 * x + 0.00583715 * y;
  return fract(52.9829189 * fract(f));
}

fn noise_step(k: i32) -> f32 {
  var primes = array<f32, 16>(2.0, 3.0, 5.0, 7.0, 11.0, 13.0, 17.0, 19.0, 23.0, 29.0, 31.0, 37.0, 41.0, 43.0, 47.0, 53.0);
  let r = sqrt(primes[k & 15]) + 0.31830988618 * f32(k >> 4);
  return fract(r);
}

fn pixel_noise(px: i32, py: i32, frame: i32, dim: i32) -> vec2<f32> {
  let t = f32(frame & 255);
  let a = fract(ign(f32(px + 37 * dim), f32(py + 17 * dim)) + noise_step(2 * dim) * t);
  let b = fract(ign(f32(px + 59 * dim + 23), f32(py + 101 * dim + 7)) + noise_step(2 * dim + 1) * t);
  return vec2<f32>(a, b);
}

fn white_noise(px: i32, py: i32, frame: i32, dim: i32) -> vec2<f32> {
  var h = (bitcast<u32>(px) * 73856093u) ^ (bitcast<u32>(py) * 19349663u) ^
          (bitcast<u32>(frame) * 83492791u) ^ (bitcast<u32>(dim) * 2654435761u);
  h ^= h >> 16u; h *= 0x7feb352du; h ^= h >> 15u; h *= 0x846ca68bu; h ^= h >> 16u;
  let a = f32(h >> 8u) * (1.0 / 16777216.0);
  h ^= 0x9e3779b9u; h *= 0x85ebca6bu; h ^= h >> 13u; h *= 0xc2b2ae35u; h ^= h >> 16u;
  let b = f32(h >> 8u) * (1.0 / 16777216.0);
  return vec2<f32>(a, b);
}

fn srgb_to_linear(c: f32) -> f32 {
  let x = max(c, 0.0);
  if (x <= 0.04045) { return x / 12.92; }
  return pow((x + 0.055) / 1.055, 2.4);
}

fn linear_to_srgb(c: f32) -> f32 {
  let x = clamp(c, 0.0, 1.0);
  if (x <= 0.0031308) { return 12.92 * x; }
  return 1.055 * pow(x, 1.0 / 2.4) - 0.055;
}

fn srgb_byte(s: f32) -> u32 { return u32(clamp(s * 255.0 + 0.5, 0.0, 255.0)); }

fn aces_tonemap(x: f32) -> f32 {
  return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

struct Onb { t: vec3<f32>, b: vec3<f32> };
fn make_onb(n: vec3<f32>) -> Onb {
  let a = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(n.x) < 0.9);
  let t = safe_normalize(cross(n, a));
  let b = cross(n, t);
  return Onb(t, b);
}

fn cosine_hemisphere(r1: f32, r2: f32, n: vec3<f32>) -> vec3<f32> {
  let phi = 2.0 * PT_PI * r1;
  let sr2 = sqrt(max(r2, 0.0));
  let z = sqrt(max(0.0, 1.0 - r2));
  let onb = make_onb(n);
  return safe_normalize(onb.t * (cos(phi) * sr2) + onb.b * (sin(phi) * sr2) + n * z);
}

fn sample_cosine_hemisphere(rng: ptr<function, u32>, n: vec3<f32>) -> vec3<f32> {
  let r1 = randf(rng);
  let r2 = randf(rng);
  return cosine_hemisphere(r1, r2, n);
}

fn cone_dir(r1: f32, r2: f32, axis: vec3<f32>, cos_max: f32) -> vec3<f32> {
  let c = 1.0 - r1 * (1.0 - cos_max);
  let s = sqrt(max(0.0, 1.0 - c * c));
  let phi = 2.0 * PT_PI * r2;
  let onb = make_onb(axis);
  return safe_normalize(onb.t * (cos(phi) * s) + onb.b * (sin(phi) * s) + axis * c);
}

fn sample_cone(rng: ptr<function, u32>, axis: vec3<f32>, cos_max: f32) -> vec3<f32> {
  let r1 = randf(rng);
  let r2 = randf(rng);
  return cone_dir(r1, r2, axis, cos_max);
}

fn random_unit_vec(rng: ptr<function, u32>) -> vec3<f32> {
  let z = 1.0 - 2.0 * randf(rng);
  let r = sqrt(max(0.0, 1.0 - z * z));
  let phi = 2.0 * PT_PI * randf(rng);
  return vec3<f32>(r * cos(phi), r * sin(phi), z);
}

fn offset_eps(p: vec3<f32>) -> f32 {
  return U.scene_eps.x + U.scene_eps.y * maxc(abs(p));
}

fn camera_ray_cur(x: f32, y: f32) -> vec3<f32> {
  return safe_normalize(U.cam_corner.xyz + U.cam_u.xyz * x - U.cam_v.xyz * y);
}

// -- Rays, BVH traversal, textures, surfaces ---------------------------------

fn ray_box_s(base: u32, o: vec3<f32>, inv: vec3<f32>, tmax: f32, tnear: ptr<function, f32>) -> bool {
  let b0 = s_f32(base);      let b1 = s_f32(base + 1u); let b2 = s_f32(base + 2u);
  let b3 = s_f32(base + 3u); let b4 = s_f32(base + 4u); let b5 = s_f32(base + 5u);
  let t0x = (select(b3, b0, inv.x >= 0.0) - o.x) * inv.x;
  let t1x = (select(b0, b3, inv.x >= 0.0) - o.x) * inv.x;
  let t0y = (select(b4, b1, inv.y >= 0.0) - o.y) * inv.y;
  let t1y = (select(b1, b4, inv.y >= 0.0) - o.y) * inv.y;
  let t0z = (select(b5, b2, inv.z >= 0.0) - o.z) * inv.z;
  let t1z = (select(b2, b5, inv.z >= 0.0) - o.z) * inv.z;
  let tn = max(max(t0x, t0y), max(t0z, 0.0));
  let tf = min(min(t1x, t1y), min(t1z, tmax));
  *tnear = tn;
  return tn <= tf;
}

fn ray_box6(lx: f32, ly: f32, lz: f32, hx: f32, hy: f32, hz: f32,
            o: vec3<f32>, inv: vec3<f32>, tmax: f32, tnear: ptr<function, f32>) -> bool {
  let t0x = (select(hx, lx, inv.x >= 0.0) - o.x) * inv.x;
  let t1x = (select(lx, hx, inv.x >= 0.0) - o.x) * inv.x;
  let t0y = (select(hy, ly, inv.y >= 0.0) - o.y) * inv.y;
  let t1y = (select(ly, hy, inv.y >= 0.0) - o.y) * inv.y;
  let t0z = (select(hz, lz, inv.z >= 0.0) - o.z) * inv.z;
  let t1z = (select(lz, hz, inv.z >= 0.0) - o.z) * inv.z;
  let tn = max(max(t0x, t0y), max(t0z, 0.0));
  let tf = min(min(t1x, t1y), min(t1z, tmax));
  *tnear = tn;
  return tn <= tf;
}

fn ray_triangle_edges(o: vec3<f32>, d: vec3<f32>, a: vec3<f32>, e1: vec3<f32>, e2: vec3<f32>,
                      tmax: f32, out_tuv: ptr<function, vec3<f32>>) -> bool {
  let p = cross(d, e2);
  let det = dot(e1, p);
  if (det == 0.0) { return false; }
  let inv = 1.0 / det;
  let tv = o - a;
  let u = dot(tv, p) * inv;
  if (u < 0.0 || u > 1.0) { return false; }
  let q = cross(tv, e1);
  let v = dot(d, q) * inv;
  if (v < 0.0 || u + v > 1.0) { return false; }
  let t = dot(e2, q) * inv;
  *out_tuv = vec3<f32>(t, u, v);
  return t > 0.0 && t < tmax;
}

fn ray_unit_sphere(o: vec3<f32>, d: vec3<f32>, tmax: f32, out_t: ptr<function, f32>) -> bool {
  let a = dot(d, d);
  let b = dot(o, d);
  let c = dot(o, o) - 0.25;
  let disc = b * b - a * c;
  if (!(disc >= 0.0) || a <= 0.0) { return false; }
  let sq = sqrt(disc);
  var t = (-b - sq) / a;
  if (t <= 0.0) { t = (-b + sq) / a; }
  *out_t = t;
  return t > 0.0 && t < tmax;
}

struct Hit { t: f32, inst: i32, prim: i32, b1: f32, b2: f32 };

fn wrap_index(i: i32, n: i32) -> i32 {
  let r = i % n;
  return select(r, r + n, r < 0);
}

fn opaque_at(tex: i32, tri: i32, u: f32, v: f32) -> bool {
  let tv_off = U.off2.z + u32(tri) * 3u;
  let a = U.off0.x + u32(s_i32(tv_off)) * 9u;
  let b = U.off0.x + u32(s_i32(tv_off + 1u)) * 9u;
  let c = U.off0.x + u32(s_i32(tv_off + 2u)) * 9u;
  let w0 = 1.0 - u - v;
  var tu = s_f32(a + 7u) * w0 + s_f32(b + 7u) * u + s_f32(c + 7u) * v;
  var tv = s_f32(a + 8u) * w0 + s_f32(b + 8u) * u + s_f32(c + 8u) * v;
  let t = load_texture(tex);
  if (t.width <= 0 || t.height <= 0) { return true; }
  if (!(abs(tu) < 1e6)) { tu = 0.0; }
  if (!(abs(tv) < 1e6)) { tv = 0.0; }
  let x = wrap_index(i32(floor(tu * f32(t.width))), t.width);
  let y = wrap_index(i32(floor(tv * f32(t.height))), t.height);
  return (texels[u32(t.offset + y * t.width + x)] >> 24u) >= 128u;
}

fn safe_inv(d: vec3<f32>) -> vec3<f32> {
  let ix = select(1.0 / d.x, select(-1e20, 1e20, d.x >= 0.0), abs(d.x) < 1e-12);
  let iy = select(1.0 / d.y, select(-1e20, 1e20, d.y >= 0.0), abs(d.y) < 1e-12);
  let iz = select(1.0 / d.z, select(-1e20, 1e20, d.z >= 0.0), abs(d.z) < 1e-12);
  return vec3<f32>(ix, iy, iz);
}

fn blas_trace(sh: PtShape, o: vec3<f32>, d: vec3<f32>, hit: ptr<function, Hit>, inst: i32, any_hit: bool) -> bool {
  let n = sh.num_tris;
  if (n <= 0) { return false; }
  let inv = safe_inv(d);
  let first_leaf = sh.node_offset + n - 1;
  var stack: array<i32, 64>;
  var stack_t: array<f32, 64>;
  var sp: i32 = 0;
  var node: i32 = sh.node_offset;
  var tn: f32 = 0.0;
  if (!ray_box_s(U.off2.w + u32(node) * 6u, o, inv, (*hit).t, &tn)) { return false; }
  loop {
    let pb = U.off3.x + u32(node) * 16u;
    if (node >= first_leaf) {
      let q0 = vec4<f32>(s_f32(pb), s_f32(pb + 1u), s_f32(pb + 2u), s_f32(pb + 3u));
      let q1 = vec4<f32>(s_f32(pb + 4u), s_f32(pb + 5u), s_f32(pb + 6u), s_f32(pb + 7u));
      let q2x = s_f32(pb + 8u);
      let tri = s_i32(pb + 9u);
      var tuv: vec3<f32>;
      if (ray_triangle_edges(o, d, q0.xyz, vec3<f32>(q0.w, q1.x, q1.y), vec3<f32>(q1.z, q1.w, q2x), (*hit).t, &tuv)) {
        if (sh.alpha_test == 0 || opaque_at(sh.texture, tri, tuv.y, tuv.z)) {
          (*hit).t = tuv.x;
          (*hit).inst = inst;
          (*hit).prim = tri;
          (*hit).b1 = tuv.y;
          (*hit).b2 = tuv.z;
          if (any_hit) { return true; }
        }
      }
    } else {
      let q0 = vec4<f32>(s_f32(pb), s_f32(pb + 1u), s_f32(pb + 2u), s_f32(pb + 3u));
      let q1 = vec4<f32>(s_f32(pb + 4u), s_f32(pb + 5u), s_f32(pb + 6u), s_f32(pb + 7u));
      let q2 = vec4<f32>(s_f32(pb + 8u), s_f32(pb + 9u), s_f32(pb + 10u), s_f32(pb + 11u));
      var c0 = s_i32(pb + 12u);
      var c1 = s_i32(pb + 13u);
      var t0: f32 = 0.0;
      var t1: f32 = 0.0;
      let h0 = ray_box6(q0.x, q0.y, q0.z, q0.w, q1.x, q1.y, o, inv, (*hit).t, &t0);
      let h1 = ray_box6(q1.z, q1.w, q2.x, q2.y, q2.z, q2.w, o, inv, (*hit).t, &t1);
      if (h0 && h1) {
        if (t1 < t0) {
          let ci = c0; c0 = c1; c1 = ci;
          let tt = t0; t0 = t1; t1 = tt;
        }
        if (sp < PT_STACK) { stack[sp] = c1; stack_t[sp] = t1; sp += 1; }
        node = c0;
        continue;
      }
      if (h0) { node = c0; continue; }
      if (h1) { node = c1; continue; }
    }
    var found = false;
    while (sp > 0) {
      sp -= 1;
      if (stack_t[sp] <= (*hit).t) { node = stack[sp]; found = true; break; }
    }
    if (!found) { return false; }
  }
}

fn instance_trace(slot: i32, ro: vec3<f32>, rd: vec3<f32>, hit: ptr<function, Hit>, any_hit: bool) -> bool {
  let shape_id = s_i32(U.off2.x + u32(slot));
  if (shape_id < 0) { return false; }
  let sh = load_shape(shape_id);
  if (any_hit && (sh.material == MAT_EMISSIVE || (sh.material == MAT_DIELECTRIC && sh.param <= 1.0001))) {
    return false;
  }
  let x = load_xf(U.off0.y, U.off0.z, U.off1.x, slot);
  let o = xf_to_local(x, ro);
  let d = xf_dir_to_local(x, rd);
  if (sh.kind == KIND_SPHERE) {
    var t: f32 = 0.0;
    if (ray_unit_sphere(o, d, (*hit).t, &t)) {
      (*hit).t = t; (*hit).inst = slot; (*hit).prim = -1; (*hit).b1 = 0.0; (*hit).b2 = 0.0;
      return true;
    }
    return false;
  }
  return blas_trace(sh, o, d, hit, slot, any_hit);
}

fn tlas_trace(ro: vec3<f32>, rd: vec3<f32>, hit: ptr<function, Hit>, any_hit: bool) -> bool {
  let n = U.scene_meta.y;
  if (n <= 0) { return false; }
  let inv = safe_inv(rd);
  let first_leaf = n - 1;
  var stack: array<i32, 64>;
  var stack_t: array<f32, 64>;
  var sp: i32 = 0;
  var node: i32 = 0;
  var tn: f32 = 0.0;
  if (!ray_box_s(U.off3.z, ro, inv, (*hit).t, &tn)) { return false; }
  loop {
    if (node >= first_leaf) {
      let slot = s_i32(U.off3.w + u32(node));
      if (instance_trace(slot, ro, rd, hit, any_hit) && any_hit) { return true; }
    } else {
      var c0 = s_i32(U.off3.y + u32(node) * 2u);
      var c1 = s_i32(U.off3.y + u32(node) * 2u + 1u);
      var t0: f32 = 0.0;
      var t1: f32 = 0.0;
      let h0 = ray_box_s(U.off3.z + u32(c0) * 6u, ro, inv, (*hit).t, &t0);
      let h1 = ray_box_s(U.off3.z + u32(c1) * 6u, ro, inv, (*hit).t, &t1);
      if (h0 && h1) {
        if (t1 < t0) {
          let ci = c0; c0 = c1; c1 = ci;
          let tt = t0; t0 = t1; t1 = tt;
        }
        if (sp < PT_STACK) { stack[sp] = c1; stack_t[sp] = t1; sp += 1; }
        node = c0;
        continue;
      }
      if (h0) { node = c0; continue; }
      if (h1) { node = c1; continue; }
    }
    var found = false;
    while (sp > 0) {
      sp -= 1;
      if (stack_t[sp] <= (*hit).t) { node = stack[sp]; found = true; break; }
    }
    if (!found) { return false; }
  }
}

fn trace_closest(ro: vec3<f32>, rd: vec3<f32>) -> Hit {
  var hit = Hit(1e30, -1, -1, 0.0, 0.0);
  tlas_trace(ro, rd, &hit, false);
  return hit;
}

fn trace_shadow(ro: vec3<f32>, rd: vec3<f32>, max_dist: f32) -> bool {
  var hit = Hit(max_dist, -1, -1, 0.0, 0.0);
  return tlas_trace(ro, rd, &hit, true);
}

// -- Textures & Surfaces -----------------------------------------------------

fn fetch_texel(t: PtTexture, x: i32, y: i32, linear_space: bool) -> vec3<f32> {
  let c = texels[u32(t.offset + y * t.width + x)];
  let r = c & 255u;
  let g = (c >> 8u) & 255u;
  let b = (c >> 16u) & 255u;
  if (linear_space) { return vec3<f32>(f32(r), f32(g), f32(b)) * (1.0 / 255.0); }
  return vec3<f32>(s_f32(U.off4.y + r), s_f32(U.off4.y + g), s_f32(U.off4.y + b));
}

fn sample_texture(tex: i32, u_in: f32, v_in: f32, linear_space: bool) -> vec3<f32> {
  let t = load_texture(tex);
  if (t.width <= 0 || t.height <= 0) { return vec3<f32>(1.0); }
  let u = select(0.0, u_in, abs(u_in) < 1e6);
  let v = select(0.0, v_in, abs(v_in) < 1e6);
  var x = u * f32(t.width);
  var y = v * f32(t.height);
  if (t.filt == 0) {
    return fetch_texel(t, wrap_index(i32(floor(x)), t.width), wrap_index(i32(floor(y)), t.height), linear_space);
  }
  x -= 0.5;
  y -= 0.5;
  let fx0 = floor(x);
  let fy0 = floor(y);
  let fx = x - fx0;
  let fy = y - fy0;
  let x0 = wrap_index(i32(fx0), t.width);
  let x1 = wrap_index(i32(fx0) + 1, t.width);
  let y0 = wrap_index(i32(fy0), t.height);
  let y1 = wrap_index(i32(fy0) + 1, t.height);
  let c0 = mix(fetch_texel(t, x0, y0, linear_space), fetch_texel(t, x1, y0, linear_space), fx);
  let c1 = mix(fetch_texel(t, x0, y1, linear_space), fetch_texel(t, x1, y1, linear_space), fx);
  return mix(c0, c1, fy);
}

struct Surf {
  p: vec3<f32>,
  ng: vec3<f32>,
  ns: vec3<f32>,
  albedo: vec3<f32>,
  mat: i32,
  param: f32,
  emission: vec3<f32>,
  tangent: vec3<f32>,
  roughness: f32,
};

fn map_normal(sh: PtShape, h: Hit, x: Xf, u: f32, v: f32, n: ptr<function, vec3<f32>>) -> vec3<f32> {
  let tv_off = U.off2.z + u32(h.prim) * 3u;
  let tbase = U.off4.w + u32(sh.tangent_offset);
  let a = tbase + u32(s_i32(tv_off) - sh.vertex_offset) * 4u;
  let b = tbase + u32(s_i32(tv_off + 1u) - sh.vertex_offset) * 4u;
  let c = tbase + u32(s_i32(tv_off + 2u) - sh.vertex_offset) * 4u;
  let local_t = s_vec3(a) * (1.0 - h.b1 - h.b2) + s_vec3(b) * h.b1 + s_vec3(c) * h.b2;
  let world_t = qrot(x.q, local_t * x.s);
  let T = safe_normalize(world_t - (*n) * dot(*n, world_t));
  if (dot(T, T) < 0.5) { return vec3<f32>(0.0); }
  let sign_val = select(1.0, -1.0, (s_f32(a + 3u) * x.s.x * x.s.y * x.s.z) < 0.0);
  let B = cross(*n, T) * sign_val;
  if (sh.normal_texture >= 0) {
    let m = sample_texture(sh.normal_texture, u, v, true) * 2.0 - vec3<f32>(1.0);
    *n = safe_normalize((T * m.x + B * m.y) * sh.normal_scale + (*n) * max(m.z, 1e-5));
  }
  let axis = T * sh.tangent_cos + B * sh.tangent_sin;
  return safe_normalize(axis - (*n) * dot(*n, axis));
}

fn eval_surface(ro: vec3<f32>, rd: vec3<f32>, h: Hit) -> Surf {
  var r: Surf;
  r.p = ro + rd * h.t;
  let shape_id = s_i32(U.off2.x + u32(h.inst));
  let sh = load_shape(shape_id);
  let x = load_xf(U.off0.y, U.off0.z, U.off1.x, h.inst);
  var u = 0.5;
  var v = 0.5;
  if (h.prim < 0) {
    let l = xf_to_local(x, r.p);
    r.ng = xf_normal_from_local(x, l);
    r.ns = r.ng;
    if (sh.texture >= 0) {
      let dl = safe_normalize(l);
      v = 0.5 + asin(clamp(dl.y, -1.0, 1.0)) / PT_PI;
      u = atan2(dl.z, -dl.x) / (2.0 * PT_PI);
      if (u < 0.0) { u += 1.0; }
    }
  } else {
    let tv_off = U.off2.z + u32(h.prim) * 3u;
    let a = U.off0.x + u32(s_i32(tv_off)) * 9u;
    let b = U.off0.x + u32(s_i32(tv_off + 1u)) * 9u;
    let c = U.off0.x + u32(s_i32(tv_off + 2u)) * 9u;
    let pa = s_vec3(a); let pb = s_vec3(b); let pc = s_vec3(c);
    r.ng = xf_normal_from_local(x, cross(pb - pa, pc - pa));
    let w0 = 1.0 - h.b1 - h.b2;
    let nl = s_vec3(a + 4u) * w0 + s_vec3(b + 4u) * h.b1 + s_vec3(c + 4u) * h.b2;
    r.ns = select(r.ng, xf_normal_from_local(x, nl), dot(nl, nl) > 1e-20);
    u = s_f32(a + 7u) * w0 + s_f32(b + 7u) * h.b1 + s_f32(c + 7u) * h.b2;
    v = s_f32(a + 8u) * w0 + s_f32(b + 8u) * h.b1 + s_f32(c + 8u) * h.b2;
  }
  r.tangent = vec3<f32>(0.0);
  if (h.prim >= 0 && sh.tangent_offset >= 0) {
    var ns_tmp = r.ns;
    r.tangent = map_normal(sh, h, x, u, v, &ns_tmp);
    r.ns = ns_tmp;
  }
  r.roughness = sh.roughness;
  if (sh.roughness_texture >= 0) {
    r.roughness *= sample_texture(sh.roughness_texture, u, v, true).y;
  }
  let col = s_vec4(U.off0.w, u32(h.inst));
  r.albedo = vec3<f32>(srgb_to_linear(col.x), srgb_to_linear(col.y), srgb_to_linear(col.z));
  if (sh.texture >= 0) { r.albedo *= sample_texture(sh.texture, u, v, false); }
  r.mat = sh.material;
  r.param = sh.param;
  r.emission = select(sh.emission, vec3<f32>(0.0), sh.single_sided_emission != 0 && dot(rd, r.ng) >= 0.0);
  return r;
}

struct FaceNormals { ng: vec3<f32>, ns: vec3<f32> };
fn face_forward(sf: Surf, rd: vec3<f32>) -> FaceNormals {
  let ng = select(-sf.ng, sf.ng, dot(rd, sf.ng) < 0.0);
  let ns = select(-sf.ns, sf.ns, dot(sf.ns, ng) >= 0.0);
  return FaceNormals(ng, ns);
}

fn pack_axis(v: vec3<f32>) -> f32 {
  let x = clamp(i32(v.x * 511.0 + 512.0), 0, 1023);
  let y = clamp(i32(v.y * 511.0 + 512.0), 0, 1023);
  let z = clamp(i32(v.z * 511.0 + 512.0), 0, 1023);
  return bitcast<f32>(u32(x) | (u32(y) << 10u) | (u32(z) << 20u));
}

fn unpack_axis(p: f32) -> vec3<f32> {
  let bits = bitcast<u32>(p);
  return safe_normalize(vec3<f32>(f32(bits & 1023u), f32((bits >> 10u) & 1023u), f32((bits >> 20u) & 1023u)) - vec3<f32>(512.0));
}

fn transmission_factor(sh: PtShape, distance: f32) -> vec3<f32> {
  return exp(-distance * sh.absorption);
}

fn sample_ggx(sh: PtShape, rd: vec3<f32>, n: vec3<f32>, T_in: vec3<f32>, roughness: f32,
              weight: ptr<function, vec3<f32>>, rng: ptr<function, u32>) -> vec3<f32> {
  var T = T_in - n * dot(n, T_in);
  if (dot(T, T) < 1e-6) {
    T = cross(n, select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(n.x) < 0.9));
  }
  T = safe_normalize(T);
  let B = cross(n, T);
  let ay = max(0.0001, roughness * roughness);
  let ax = ay + (1.0 - ay) * sh.anisotropy * sh.anisotropy;
  let nv = max(1e-6, -dot(n, rd));
  let vs = vec3<f32>(-ax * dot(T, rd), -ay * dot(B, rd), nv);
  let v = safe_normalize(vs);
  let right = select(vec3<f32>(1.0, 0.0, 0.0), safe_normalize(vec3<f32>(-v.y, v.x, 0.0)), v.z < 0.99999);
  let phi = 2.0 * PT_PI * randf(rng);
  let r = sqrt(randf(rng));
  let x = r * cos(phi);
  let blend = 0.5 * (1.0 + v.z);
  let y = blend * r * sin(phi) + (1.0 - blend) * sqrt(max(0.0, 1.0 - x * x));
  let h = right * x + cross(v, right) * y + v * sqrt(max(0.0, 1.0 - x * x - y * y));
  let m = safe_normalize(T * (ax * h.x) + B * (ay * h.y) + n * max(h.z, 1e-6));
  let c = clamp(-dot(m, rd), 0.0, 1.0);
  let od = rd + m * (2.0 * c);
  let nl = dot(n, od);
  if (nl <= 0.0) { *weight = vec3<f32>(0.0); return od; }
  let gv = length(vs) / nv;
  let gl = length(vec3<f32>(ax * dot(T, od), ay * dot(B, od), nl)) / nl;
  if (sh.film_size > 0) {
    let u = c * f32(sh.film_size - 1);
    let j = i32(u);
    let lut = U.off4.w + u32(sh.film_offset);
    let j1 = min(j + 1, sh.film_size - 1);
    *weight = mix(s_vec3(lut + u32(j) * 3u), s_vec3(lut + u32(j1) * 3u), u - f32(j));
  } else {
    *weight = mix(*weight, vec3<f32>(1.0), pow(1.0 - c, 5.0));
  }
  *weight *= (1.0 + gv) / (gv + gl);
  return od;
}

fn metal_ray(h: Hit, sf: Surf, rd: vec3<f32>, n: vec3<f32>, throughput: ptr<function, vec3<f32>>,
             rng: ptr<function, u32>) -> vec3<f32> {
  var weight = sf.albedo;
  var od: vec3<f32>;
  if (sf.roughness >= 0.0) {
    let sh = load_shape(s_i32(U.off2.x + u32(h.inst)));
    od = sample_ggx(sh, rd, n, sf.tangent, sf.roughness, &weight, rng);
  } else {
    od = safe_normalize(rd - n * (2.0 * dot(rd, n)) + random_unit_vec(rng) * sf.param);
  }
  *throughput *= weight;
  return od;
}

// -- Lights ------------------------------------------------------------------

fn environment_radiance(d_in: vec3<f32>) -> vec3<f32> {
  var d = d_in;
  if (U.up_envrot.z > 0.0) { d = vec3<f32>(d.x, d.z, -d.y); }
  else if (U.up_envrot.x > 0.0) { d = vec3<f32>(-d.y, d.x, d.z); }
  let u = 0.5 + atan2(-d.z, d.x) / (2.0 * PT_PI) - U.up_envrot.w;
  let v = acos(clamp(d.y, -1.0, 1.0)) / PT_PI;
  let tw = U.env_tex.y;
  let th = U.env_tex.z;
  let x = fract(u) * f32(tw) - 0.5;
  let y = v * f32(th) - 0.5;
  let ix = i32(floor(x));
  let iy = i32(floor(y));
  let x0 = select(ix, tw - 1, ix < 0);
  let x1 = select(ix + 1, 0, ix + 1 == tw);
  let y0 = max(iy, 0);
  let y1 = min(iy + 1, th - 1);
  let base = U.off4.z + u32(U.env_tex.x) * 3u;
  let a = base + u32(y0 * tw) * 3u;
  let b = base + u32(y1 * tw) * 3u;
  let c0 = mix(s_vec3(a + u32(x0) * 3u), s_vec3(a + u32(x1) * 3u), x - f32(ix));
  let c1 = mix(s_vec3(b + u32(x0) * 3u), s_vec3(b + u32(x1) * 3u), x - f32(ix));
  return mix(c0, c1, y - f32(iy)) * U.sky_zenith_scale.w;
}

fn sky_radiance(d: vec3<f32>) -> vec3<f32> {
  if (U.env_tex.y > 0) { return environment_radiance(d); }
  let c = dot(d, U.up_envrot.xyz);
  if (c >= 0.0) {
    let t = sqrt(c);
    return mix(U.sky_horizon_sunon.xyz, U.sky_zenith_scale.xyz, t);
  }
  let t = min(-c * 4.0, 1.0);
  return mix(U.sky_horizon_sunon.xyz, U.sky_ground_suncos.xyz, t);
}

fn sky_with_sun(d: vec3<f32>) -> vec3<f32> {
  var s = sky_radiance(d);
  if (U.sky_horizon_sunon.w > 0.5 && dot(d, U.sun_dir_lampon.xyz) >= U.sky_ground_suncos.w) {
    s += U.sun_disk_lampseen.xyz;
  }
  return s;
}

fn camera_miss(rd: vec3<f32>, x: f32, y: f32) -> vec3<f32> {
  if (U.lamp_v_bgon.w < 0.5) { return sky_with_sun(rd); }
  let u = clamp(x / f32(U.dims.x), 0.0, 1.0);
  let v = clamp(y / f32(U.dims.y), 0.0, 1.0);
  return mix(mix(U.bg0.xyz, U.bg1.xyz, u), mix(U.bg2.xyz, U.bg3.xyz, u), v);
}

fn eval_lamp_unoccluded(pos: vec3<f32>, normal: vec3<f32>, lu: f32, lv: f32,
                        l_dir: ptr<function, vec3<f32>>, dist: ptr<function, f32>) -> vec3<f32> {
  if (U.sun_dir_lampon.w < 0.5) { return vec3<f32>(0.0); }
  if (U.lamp_q_sphere.w > 0.5) {
    let to_c = U.lamp_q_sphere.xyz - pos;
    let d2 = dot(to_c, to_c);
    let r2 = U.lamp_u_radius.w * U.lamp_u_radius.w;
    if (d2 <= r2) { return vec3<f32>(0.0); }
    let d = sqrt(d2);
    let sin2 = r2 / d2;
    let cos_max = sqrt(max(0.0, 1.0 - sin2));
    let one_minus = sin2 / (1.0 + cos_max);
    let ct = 1.0 - lu * one_minus;
    let st = sqrt(max(0.0, 1.0 - ct * ct));
    let phi = 2.0 * PT_PI * lv;
    let w = to_c / d;
    let onb = make_onb(w);
    *l_dir = safe_normalize(onb.t * (cos(phi) * st) + onb.b * (sin(phi) * st) + w * ct);
    let proj = dot(to_c, *l_dir);
    *dist = max(proj - sqrt(max(r2 - (d2 - proj * proj), 0.0)), 0.0);
    let cos_s = dot(normal, *l_dir);
    if (cos_s <= 0.0) { return vec3<f32>(0.0); }
    return U.lamp_emit_pad.xyz * (cos_s * 2.0 * one_minus);
  }
  let lp = U.lamp_q_sphere.xyz + U.lamp_u_radius.xyz * lu + U.lamp_v_bgon.xyz * lv;
  let to_l = lp - pos;
  let dist2 = dot(to_l, to_l);
  *dist = sqrt(dist2);
  *l_dir = to_l / max(*dist, 1e-12);
  let cos_s = dot(normal, *l_dir);
  let cos_l = -dot(*l_dir, U.lamp_n_pad.xyz);
  if (cos_s <= 0.0 || cos_l <= 0.0) { return vec3<f32>(0.0); }
  let geom = (cos_s * cos_l * U.sun_rad_lamparea.w) / (PT_PI * max(dist2, 1e-12));
  return U.lamp_emit_pad.xyz * geom;
}

fn lamp_seen_along(ro: vec3<f32>, rd: vec3<f32>, tmax: f32) -> bool {
  if (U.sun_dir_lampon.w < 0.5 || U.sun_disk_lampseen.w < 0.5) { return false; }
  if (U.lamp_q_sphere.w > 0.5) {
    let oc = ro - U.lamp_q_sphere.xyz;
    let b = dot(oc, rd);
    let c = dot(oc, oc) - U.lamp_u_radius.w * U.lamp_u_radius.w;
    let disc = b * b - c;
    if (disc < 0.0) { return false; }
    let t = -b - sqrt(disc);
    return t > 0.0 && t < tmax;
  }
  let n = U.lamp_n_pad.xyz;
  let dn = dot(rd, n);
  if (dn >= 0.0) { return false; }
  let q = U.lamp_q_sphere.xyz;
  let t = dot(q - ro, n) / dn;
  if (t <= 0.0 || t >= tmax) { return false; }
  let p = ro + rd * t - q;
  let u = U.lamp_u_radius.xyz;
  let v = U.lamp_v_bgon.xyz;
  let uu = dot(u, u); let vv = dot(v, v); let uv = dot(u, v);
  let pu = dot(p, u); let pv = dot(p, v);
  let det = uu * vv - uv * uv;
  if (det <= 0.0) { return false; }
  let a = (pu * vv - pv * uv) / det;
  let c = (pv * uu - pu * uv) / det;
  return a >= 0.0 && a <= 1.0 && c >= 0.0 && c <= 1.0;
}

fn tri_lights_sampled() -> bool {
  let count = U.scene_meta.z;
  return count > 0 && U.sun_dir_lampon.w < 0.5 && s_f32(U.off5.y + u32(count - 1)) > 0.0;
}

fn pick_tri_light(u0: f32) -> i32 {
  let count = U.scene_meta.z;
  let x = u0 * s_f32(U.off5.y + u32(count - 1));
  var lo: i32 = 0;
  var hi: i32 = count - 1;
  while (lo < hi) {
    let mid = (lo + hi) >> 1;
    if (s_f32(U.off5.y + u32(mid)) > x) { hi = mid; } else { lo = mid + 1; }
  }
  return lo;
}

fn tri_light_pick_pdf(light: i32) -> f32 {
  let count = U.scene_meta.z;
  let total = s_f32(U.off5.y + u32(count - 1));
  if (total <= 0.0) { return 0.0; }
  return s_f32(U.off5.x + u32(light) * 16u + 13u) / total;
}

fn sample_tri_light(u0: f32, u1: f32, u2: f32, pos: vec3<f32>, n: vec3<f32>,
                    l_dir: ptr<function, vec3<f32>>, dist: ptr<function, f32>,
                    contrib: ptr<function, vec3<f32>>) -> bool {
  let count = U.scene_meta.z;
  if (count <= 0 || U.sun_dir_lampon.w > 0.5) { return false; }
  let total = s_f32(U.off5.y + u32(count - 1));
  if (!(total > 0.0)) { return false; }
  let lo = pick_tri_light(u0);
  let t = U.off5.x + u32(lo) * 16u;
  if (!(s_f32(t + 13u) > 0.0)) { return false; }
  let su = sqrt(max(u1, 0.0));
  let e1 = s_vec3(t + 3u);
  let e2 = s_vec3(t + 6u);
  let p = s_vec3(t) + e1 * (su * (1.0 - u2)) + e2 * (su * u2);
  let to = p - pos;
  let d2 = dot(to, to);
  *dist = sqrt(d2);
  *l_dir = to / max(*dist, 1e-12);
  let facing = -dot(safe_normalize(cross(e1, e2)), *l_dir);
  let cos_s = dot(n, *l_dir);
  let cos_l = select(abs(facing), facing, s_f32(t + 15u) != 0.0);
  if (cos_s <= 0.0 || cos_l <= 0.0) { return false; }
  let emit = s_vec3(t + 9u);
  *contrib = emit * (cos_s * cos_l * total / (PT_PI * max(d2, 1e-12) * max(luminance(emit), 1e-12)));
  return true;
}

fn light_sample_f(light: i32, u: f32, v: f32, pos: vec3<f32>, n: vec3<f32>,
                  l_dir: ptr<function, vec3<f32>>, dist: ptr<function, f32>) -> vec3<f32> {
  if (U.sun_dir_lampon.w > 0.5) { return eval_lamp_unoccluded(pos, n, u, v, l_dir, dist); }
  if (light < 0 || light >= U.scene_meta.z) { return vec3<f32>(0.0); }
  let t = U.off5.x + u32(light) * 16u;
  let su = sqrt(max(u, 0.0));
  let e1 = s_vec3(t + 3u);
  let e2 = s_vec3(t + 6u);
  let p = s_vec3(t) + e1 * (su * (1.0 - v)) + e2 * (su * v);
  let to = p - pos;
  let d2 = dot(to, to);
  *dist = sqrt(d2);
  *l_dir = to / max(*dist, 1e-12);
  let facing = -dot(safe_normalize(cross(e1, e2)), *l_dir);
  let cos_s = dot(n, *l_dir);
  let cos_l = select(abs(facing), facing, s_f32(t + 15u) != 0.0);
  if (cos_s <= 0.0 || cos_l <= 0.0) { return vec3<f32>(0.0); }
  return s_vec3(t + 9u) * (cos_s * cos_l * s_f32(t + 12u) / (PT_PI * max(d2, 1e-12)));
}

// Shadow rays to test, at most two (a lamp's, and the sun's or an emitter's), each with what it adds unless
// it is blocked. They are tested in one loop (shadowed_sum): GPU compilers inline a function at each of its call
// sites, and the ray traversal is large, so pt_shade's compile time (in the browser's GPU driver, without a cache
// on the first visit) grows with its call sites: with one per light it took the NVIDIA driver minutes.
struct ShadowRays {
  dir: array<vec3<f32>, 2>,
  dist: array<f32, 2>,
  c: array<vec3<f32>, 2>,
  count: i32,
}

fn shadow_rays_none() -> ShadowRays {
  var r: ShadowRays;
  r.count = 0;
  return r;
}

fn shadow_rays_add(r: ptr<function, ShadowRays>, dir: vec3<f32>, dist: f32, c: vec3<f32>) {
  let k = (*r).count;
  if (k >= 2) { return; }
  (*r).dir[k] = dir;
  (*r).dist[k] = dist;
  (*r).c[k] = c;
  (*r).count = k + 1;
}

fn shadowed_sum(pos: vec3<f32>, r: ShadowRays) -> vec3<f32> {
  var out = vec3<f32>(0.0);
  for (var k: i32 = 0; k < r.count; k += 1) {
    if (!trace_shadow(pos, r.dir[k], r.dist[k])) { out += r.c[k]; }
  }
  return out;
}

fn direct_light(pos: vec3<f32>, n: vec3<f32>, rng: ptr<function, u32>) -> vec3<f32> {
  var rays = shadow_rays_none();
  if (U.sun_dir_lampon.w > 0.5) {
    let lu = randf(rng); let lv = randf(rng);
    var l_dir = vec3<f32>(0.0); var l_dist: f32 = 0.0;
    let irr = eval_lamp_unoccluded(pos, n, lu, lv, &l_dir, &l_dist);
    if (luminance(irr) > 0.0) { shadow_rays_add(&rays, l_dir, l_dist, irr); }
  }
  let has_tri = tri_lights_sampled();
  let has_sun = U.sky_horizon_sunon.w > 0.5;
  if (has_tri && has_sun) {
    // the sun or an emitter, one of them, picked by their unoccluded contributions
    let u0 = randf(rng); let u1 = randf(rng); let u2 = randf(rng);
    let sd = sample_cone(rng, U.sun_dir_lampon.xyz, U.sky_ground_suncos.w);
    let pick = randf(rng);
    var l_dir = vec3<f32>(0.0);
    var ce = vec3<f32>(0.0);
    var d: f32 = 0.0;
    let emitter = sample_tri_light(u0, u1, u2, pos, n, &l_dir, &d, &ce);
    let cos_s = dot(n, sd);
    let cs = select(vec3<f32>(0.0), U.sun_rad_lamparea.xyz * cos_s, cos_s > 0.0);
    let ws = luminance(cs);
    let we = select(0.0, luminance(ce), emitter);
    if (ws + we > 0.0) {
      if (pick * (ws + we) < ws) {
        shadow_rays_add(&rays, sd, 1e30, cs * ((ws + we) / ws));
      } else {
        shadow_rays_add(&rays, l_dir, d * 0.999, ce * ((ws + we) / we));
      }
    }
  } else if (has_tri) {
    let u0 = randf(rng); let u1 = randf(rng); let u2 = randf(rng);
    var l_dir = vec3<f32>(0.0); var c = vec3<f32>(0.0); var d: f32 = 0.0;
    if (sample_tri_light(u0, u1, u2, pos, n, &l_dir, &d, &c)) { shadow_rays_add(&rays, l_dir, d * 0.999, c); }
  } else if (has_sun) {
    let d = sample_cone(rng, U.sun_dir_lampon.xyz, U.sky_ground_suncos.w);
    let c = dot(n, d);
    if (c > 0.0) { shadow_rays_add(&rays, d, 1e30, U.sun_rad_lamparea.xyz * c); }
  }
  return shadowed_sum(pos, rays);
}

// -- Glass -------------------------------------------------------------------

fn refract_or_reflect(rng: ptr<function, u32>, ray_dir: vec3<f32>, raw_n: vec3<f32>, ior: f32,
                      nudge: ptr<function, vec3<f32>>) -> vec3<f32> {
  let front = dot(ray_dir, raw_n) < 0.0;
  let hn = select(-raw_n, raw_n, front);
  let eta = select(ior, 1.0 / ior, front);
  let cos_t = min(dot(-ray_dir, hn), 1.0);
  let sin_t = sqrt(max(0.0, 1.0 - cos_t * cos_t));
  var r0 = (1.0 - eta) / (1.0 + eta);
  r0 = r0 * r0;
  let schlick = r0 + (1.0 - r0) * pow(1.0 - cos_t, 5.0);
  var od: vec3<f32>;
  if (eta * sin_t > 1.0 || randf(rng) < schlick) {
    od = ray_dir - hn * (2.0 * dot(ray_dir, hn));
  } else {
    let rp = (ray_dir + hn * cos_t) * eta;
    let ra = hn * (-sqrt(max(0.0, 1.0 - dot(rp, rp))));
    od = safe_normalize(rp + ra);
  }
  *nudge = select(-hn, hn, dot(od, hn) >= 0.0);
  return od;
}

struct GlassSplit {
  refl: vec3<f32>,
  refr: vec3<f32>,
  refl_nudge: vec3<f32>,
  refr_nudge: vec3<f32>,
  F: f32,
};

fn glass_split(rd: vec3<f32>, raw_n: vec3<f32>, ior: f32) -> GlassSplit {
  var g: GlassSplit;
  let front = dot(rd, raw_n) < 0.0;
  let hn = select(-raw_n, raw_n, front);
  let eta = select(ior, 1.0 / ior, front);
  let cos_t = min(dot(-rd, hn), 1.0);
  let sin_t = sqrt(max(0.0, 1.0 - cos_t * cos_t));
  var r0 = (1.0 - eta) / (1.0 + eta);
  r0 = r0 * r0;
  g.F = r0 + (1.0 - r0) * pow(1.0 - cos_t, 5.0);
  g.refl = rd - hn * (2.0 * dot(rd, hn));
  g.refl_nudge = hn;
  g.refr = g.refl;
  g.refr_nudge = hn;
  if (eta * sin_t > 1.0) {
    g.F = 1.0;
  } else {
    let rp = (rd + hn * cos_t) * eta;
    let ra = hn * (-sqrt(max(0.0, 1.0 - dot(rp, rp))));
    g.refr = safe_normalize(rp + ra);
    g.refr_nudge = -hn;
  }
  return g;
}

// -- SHARC spatial hash helpers (pure 32-bit WGSL) ---------------------------

fn sharc_level(dist: f32) -> i32 {
  return clamp(i32(floor(log2(max(dist, 1e-12) * SHARC_CELL_PER_DISTANCE))), -60, 60);
}

fn sharc_slot_tag(pos: vec3<f32>, normal: vec3<f32>, dist: f32) -> vec2<u32> {
  let level = sharc_level(dist);
  let cell = exp2(f32(level));
  let ix = bitcast<u32>(i32(floor(pos.x / cell)));
  let iy = bitcast<u32>(i32(floor(pos.y / cell)));
  let iz = bitcast<u32>(i32(floor(pos.z / cell)));
  let a = abs(normal);
  var nbin: u32 = 0u;
  if (a.x >= a.y && a.x >= a.z) { nbin = select(1u, 0u, normal.x >= 0.0); }
  else if (a.y >= a.x && a.y >= a.z) { nbin = select(3u, 2u, normal.y >= 0.0); }
  else { nbin = select(5u, 4u, normal.z >= 0.0); }
  let lvl = u32(level + 64);

  // Two independent 32-bit hashes: 19-bit base slot + 32-bit non-zero tag = 51 bits entropy
  var h1 = (ix * 0x9e3779b1u) ^ (iy * 0x85ebca77u) ^ (iz * 0xc2b2ae3du) ^ ((nbin + 1u) * 0x27d4eb2fu) ^ (lvl * 0x165667b1u);
  h1 ^= h1 >> 16u; h1 *= 0x7feb352du; h1 ^= h1 >> 15u; h1 *= 0x846ca68bu; h1 ^= h1 >> 16u;

  var h2 = (ix * 0x27d4eb2fu) ^ (iy * 0x165667b1u) ^ (iz * 0x9e3779b1u) ^ ((nbin + 1u) * 0xc2b2ae3du) ^ (lvl * 0x85ebca77u) ^ 0x517cc1b7u;
  h2 ^= h2 >> 16u; h2 *= 0x85ebca6bu; h2 ^= h2 >> 13u; h2 *= 0xc2b2ae35u; h2 ^= h2 >> 16u;
  let tag = select(h2, 1u, h2 == 0u);
  return vec2<u32>(h1 & SHARC_MASK, tag);
}

fn thin_pane(sf: Surf) -> bool { return sf.mat == MAT_DIELECTRIC && sf.param <= 1.0001; }
