// Post-processing compute passes for TinyPathTracer WebGPU:
//   pt_temporal, pt_atrous, pt_atrous_spec, pt_color,
//   pt_taa, pt_taau, pt_converge, pt_composite.
// Concatenated after common.wgsl at runtime.

const VIEW_IMAGE: i32 = 0;
const VIEW_ALBEDO: i32 = 1;
const VIEW_NORMAL: i32 = 2;
const VIEW_DEPTH: i32 = 3;
const VIEW_DIFFUSE: i32 = 4;
const VIEW_SPECULAR: i32 = 5;
const VIEW_NOISY: i32 = 6;
const VIEW_HISTORY: i32 = 7;
const VIEW_VARIANCE: i32 = 8;
const VIEW_MATERIAL: i32 = 9;
const VIEW_COAT: i32 = 10;

@group(1) @binding(0) var<storage, read> gbuf: array<u32>;
@group(1) @binding(1) var<storage, read> reservoirs: array<u32>;
@group(1) @binding(2) var<storage, read_write> denoise_buf: array<f32>;
@group(1) @binding(3) var<storage, read_write> out_buf: array<u32>;
@group(1) @binding(4) var<uniform> P: vec4<i32>; // step, src_slot, dst_slot, var_src_slot

// -- G-buffer & shading read helpers -----------------------------------------

fn p_npix() -> u32 { return u32(U.dims.x * U.dims.y); }
fn p_out_npix() -> u32 { return u32(U.dims.z * U.dims.w); }

fn g_pos_off(slot: i32) -> u32 { return u32(slot) * 4u * p_npix(); }
fn g_norm_off(slot: i32) -> u32 { return (8u + u32(slot) * 4u) * p_npix(); }
fn g_albedo_off() -> u32 { return 16u * p_npix(); }
fn g_depth_off() -> u32 { return 20u * p_npix(); }
fn g_coat_off() -> u32 { return 21u * p_npix(); }
fn g_inst_off(slot: i32) -> u32 { return (22u + u32(slot)) * p_npix(); }
fn g_mat_off() -> u32 { return 24u * p_npix(); }

fn g_ld4(base: u32, i: i32) -> vec4<f32> {
  let o = base + u32(i) * 4u;
  return vec4<f32>(bitcast<f32>(gbuf[o]), bitcast<f32>(gbuf[o + 1u]),
                   bitcast<f32>(gbuf[o + 2u]), bitcast<f32>(gbuf[o + 3u]));
}
fn g_ld_f32(base: u32, i: i32) -> f32 { return bitcast<f32>(gbuf[base + u32(i)]); }
fn g_ld_i32(base: u32, i: i32) -> i32 { return bitcast<i32>(gbuf[base + u32(i)]); }

fn surface_fuzz(i: i32, fallback: f32) -> f32 {
  let r = g_ld4(g_pos_off(U.pingpong.x), i).w;
  return select(fallback, 2.0 * r * r, r >= 0.0);
}

fn r_ld4(base: u32, i: i32) -> vec3<f32> {
  let o = base + u32(i) * 4u;
  return vec3<f32>(bitcast<f32>(reservoirs[o]), bitcast<f32>(reservoirs[o + 1u]), bitcast<f32>(reservoirs[o + 2u]));
}
fn curr_diff_off() -> u32 { return 24u * p_npix(); }
fn curr_spec_off() -> u32 { return 28u * p_npix(); }

// -- Denoise buffer layout (48 * N floats) -----------------------------------

fn d_hist_diff_off(slot: i32) -> u32 { return u32(slot) * 4u * p_npix(); }
fn d_hist_spec_off(slot: i32) -> u32 { return (8u + u32(slot) * 4u) * p_npix(); }
fn d_hist_alb_off(slot: i32) -> u32 { return (16u + u32(slot) * 4u) * p_npix(); }
fn d_hist_mom_off(slot: i32) -> u32 { return (24u + u32(slot) * 2u) * p_npix(); }
fn d_hist_len_off(slot: i32) -> u32 { return (28u + u32(slot)) * p_npix(); }
fn d_var_off(slot: i32) -> u32 { return (30u + u32(slot)) * p_npix(); }
fn d_den_off(slot: i32) -> u32 { return (32u + u32(slot) * 4u) * p_npix(); }
fn d_spec_off(slot: i32) -> u32 { return (40u + u32(slot) * 4u) * p_npix(); }

fn d_diff_slot_off(slot: i32) -> u32 {
  if (slot == 0) { return d_hist_diff_off(U.pingpong.y); }
  return d_den_off(slot - 1);
}

fn d_spec_slot_off(slot: i32) -> u32 {
  if (slot == 0) { return d_hist_spec_off(U.pingpong.y); }
  return d_spec_off(slot - 1);
}

fn d_ld3(base: u32, i: i32) -> vec3<f32> {
  let o = base + u32(i) * 4u;
  return vec3<f32>(denoise_buf[o], denoise_buf[o + 1u], denoise_buf[o + 2u]);
}

fn d_st3(base: u32, i: i32, v: vec3<f32>) {
  let o = base + u32(i) * 4u;
  denoise_buf[o] = v.x;
  denoise_buf[o + 1u] = v.y;
  denoise_buf[o + 2u] = v.z;
  denoise_buf[o + 3u] = 0.0;
}

// -- Output buffer layout (4*N + 13*M u32 words) -----------------------------

fn o_color_off() -> u32 { return 0u; }
fn o_taa_off(slot: i32) -> u32 { return 4u * p_npix() + u32(slot) * 4u * p_out_npix(); }
fn o_mean_off() -> u32 { return 4u * p_npix() + 8u * p_out_npix(); }
fn o_rgba_off() -> u32 { return 4u * p_npix() + 12u * p_out_npix(); }

fn o_ld3(base: u32, i: i32) -> vec3<f32> {
  let o = base + u32(i) * 4u;
  return vec3<f32>(bitcast<f32>(out_buf[o]), bitcast<f32>(out_buf[o + 1u]), bitcast<f32>(out_buf[o + 2u]));
}

fn o_st3(base: u32, i: i32, v: vec3<f32>) {
  let o = base + u32(i) * 4u;
  out_buf[o] = bitcast<u32>(v.x);
  out_buf[o + 1u] = bitcast<u32>(v.y);
  out_buf[o + 2u] = bitcast<u32>(v.z);
  out_buf[o + 3u] = 0u;
}

// -- Reprojection ------------------------------------------------------------

fn reproject(inst: i32, pos: vec3<f32>, n: vec3<f32>, out_xy: ptr<function, vec2<i32>>) -> bool {
  if (inst < 0) { return false; }
  let cur = load_xf(U.off0.y, U.off0.z, U.off1.x, inst);
  let prev = load_xf(U.off1.y, U.off1.z, U.off1.w, inst);
  let p_prev = xf_from_local(prev, xf_to_local(cur, pos));
  let n_prev = xf_normal_from_local(prev, xf_normal_to_local(cur, n));
  let rel = p_prev - U.prev_eye_d.xyz;
  let z = dot(rel, U.prev_w.xyz);
  if (z <= 0.0) { return false; }
  let fw = f32(U.dims.x);
  let fh = f32(U.dims.y);
  let uf = dot(rel, U.prev_u.xyz) * (U.prev_eye_d.w / z) + fw * 0.5;
  let vf = fh * 0.5 - dot(rel, U.prev_v.xyz) * (U.prev_eye_d.w / z);
  if (!(uf >= 0.0 && vf >= 0.0 && uf < fw && vf < fh)) { return false; }
  let cx = i32(floor(uf));
  let cy = i32(floor(vf));
  let pgi = 1 - U.pingpong.x;
  var dx = array<i32, 5>(0, 1, -1, 0, 0);
  var dy = array<i32, 5>(0, 0, 0, 1, -1);
  for (var k: i32 = 0; k < 5; k += 1) {
    let x = cx + dx[k];
    let y = cy + dy[k];
    if (x < 0 || x >= U.dims.x || y < 0 || y >= U.dims.y) { continue; }
    let j = y * U.dims.x + x;
    if (g_ld_i32(g_inst_off(pgi), j) != inst) { continue; }
    if (dot(n_prev, g_ld4(g_norm_off(pgi), j).xyz) < 0.90) { continue; }
    if (length(p_prev - g_ld4(g_pos_off(pgi), j).xyz) > 0.025 * z) { continue; }
    *out_xy = vec2<i32>(x, y);
    return true;
  }
  return false;
}

// -- Pass 5: SVGF temporal accumulation --------------------------------------

@compute @workgroup_size(128)
fn pt_temporal(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let px = i % w;
  let py = i / w;
  let gi = U.pingpong.x;
  let hi = U.pingpong.y;
  let phi = 1 - hi;

  let d_in = r_ld4(curr_diff_off(), i);
  let s_in = r_ld4(curr_spec_off(), i);
  let l_d = luminance(d_in);
  let a_in = g_ld4(g_albedo_off(), i).xyz;

  var rxy = vec2<i32>(px, py);
  let inst = g_ld_i32(g_inst_off(gi), i);
  let pos = g_ld4(g_pos_off(gi), i).xyz;
  let norm = g_ld4(g_norm_off(gi), i).xyz;
  let valid = U.frame_flags.x > 0 && reproject(inst, pos, norm, &rxy);

  if (!valid) {
    d_st3(d_hist_diff_off(hi), i, d_in);
    d_st3(d_hist_spec_off(hi), i, s_in);
    d_st3(d_hist_alb_off(hi), i, a_in);
    let mo = d_hist_mom_off(hi) + u32(i) * 2u;
    denoise_buf[mo] = l_d;
    denoise_buf[mo + 1u] = l_d * l_d;
    denoise_buf[d_hist_len_off(hi) + u32(i)] = 1.0;
    denoise_buf[d_var_off(0) + u32(i)] = 1.0;
    return;
  }

  let j = rxy.y * w + rxy.x;
  var hd = d_ld3(d_hist_diff_off(phi), j);
  var hs = d_ld3(d_hist_spec_off(phi), j);
  var prev_len = denoise_buf[d_hist_len_off(phi) + u32(j)];

  var near_moving = false;
  let moving_hist = i32(U.hist_params.w);
  if (moving_hist > 0 && U.off5.w != 0u) {
    let count = min(s_i32(U.off5.w), PT_MAX_MOVING);
    for (var k: i32 = 0; k < count; k += 1) {
      let mb = U.off5.z + u32(k) * 13u;
      if (i32(s_f32(mb + 12u)) == inst) { continue; }
      let now_in = pos.x >= s_f32(mb) && pos.y >= s_f32(mb + 1u) && pos.z >= s_f32(mb + 2u) &&
                   pos.x <= s_f32(mb + 3u) && pos.y <= s_f32(mb + 4u) && pos.z <= s_f32(mb + 5u);
      let was_in = pos.x >= s_f32(mb + 6u) && pos.y >= s_f32(mb + 7u) && pos.z >= s_f32(mb + 8u) &&
                   pos.x <= s_f32(mb + 9u) && pos.y <= s_f32(mb + 10u) && pos.z <= s_f32(mb + 11u);
      if (was_in && !now_in) {
        prev_len = 0.0;
        near_moving = true;
        break;
      }
      if (now_in || was_in) {
        prev_len = min(prev_len, f32(moving_hist - 1));
        near_moving = true;
      }
    }
  }

  let h_clamp = U.hist_params.z;
  if (h_clamp > 0.0 || near_moving) {
    var dm1 = vec3<f32>(0.0);
    var dm2 = vec3<f32>(0.0);
    var sm1 = vec3<f32>(0.0);
    var sm2 = vec3<f32>(0.0);
    var cnt = 0.0;
    for (var dy: i32 = -1; dy <= 1; dy += 1) {
      for (var dx: i32 = -1; dx <= 1; dx += 1) {
        let qx = clamp(px + dx, 0, w - 1);
        let qy = clamp(py + dy, 0, h - 1);
        let q = qy * w + qx;
        let dq = r_ld4(curr_diff_off(), q);
        let sq = r_ld4(curr_spec_off(), q);
        dm1 += dq; dm2 += dq * dq;
        sm1 += sq; sm2 += sq * sq;
        cnt += 1.0;
      }
    }
    let k = select(h_clamp, select(1.0, min(h_clamp, 1.0), h_clamp > 0.0), near_moving);
    let dmean = dm1 / cnt;
    let smean = sm1 / cnt;
    let dvar = dm2 / cnt - dmean * dmean;
    let svar = sm2 / cnt - smean * smean;
    var dsig = sqrt(max(dvar, vec3<f32>(0.0))) * k;
    if (!near_moving) {
      let pmo = d_hist_mom_off(phi) + u32(j) * 2u;
      let pm1 = denoise_buf[pmo];
      let pm2 = denoise_buf[pmo + 1u];
      let tsig = sqrt(max(pm2 - pm1 * pm1, 0.0)) * k;
      dsig = max(dsig, vec3<f32>(tsig));
    }
    let ssig = sqrt(max(svar, vec3<f32>(0.0))) * k;
    let hd_c = clamp(hd, dmean - dsig, dmean + dsig);
    let hs_c = clamp(hs, smean - ssig, smean + ssig);
    let moved = luminance(abs(hd_c - hd)) + luminance(abs(hs_c - hs));
    let level = luminance(hd) + luminance(hs) + luminance(dmean) + luminance(smean);
    if (moved > 0.25 * level + 1e-4) { prev_len = min(prev_len, 1.0); }
    hd = hd_c;
    hs = hs_c;
  }

  let hist_f = U.hist_params.x;
  let spec_f = U.hist_params.y;
  let n = min(prev_len + 1.0, max(hist_f, spec_f));
  let alpha = 1.0 / min(n, hist_f);
  let cam_moved = U.frame_flags.y != 0;
  var max_spec_n = select(spec_f, min(6.0, spec_f), cam_moved);
  if (cam_moved && g_ld_i32(g_mat_off(), i) == MAT_LAMBERTIAN && inst >= 0) {
    let sh = load_shape(s_i32(U.off2.x + u32(inst)));
    if (sh.coat > 0.0 && sh.coat_fuzz >= 0.1) { max_spec_n = min(16.0, spec_f); }
  }
  let alpha_s = 1.0 / min(n, max_spec_n);

  d_st3(d_hist_diff_off(hi), i, hd * (1.0 - alpha) + d_in * alpha);
  d_st3(d_hist_spec_off(hi), i, hs * (1.0 - alpha_s) + s_in * alpha_s);
  d_st3(d_hist_alb_off(hi), i, d_ld3(d_hist_alb_off(phi), j) * (1.0 - alpha) + a_in * alpha);

  let pmo = d_hist_mom_off(phi) + u32(j) * 2u;
  let m1 = denoise_buf[pmo] * (1.0 - alpha) + l_d * alpha;
  let m2 = denoise_buf[pmo + 1u] * (1.0 - alpha) + l_d * l_d * alpha;
  let mo = d_hist_mom_off(hi) + u32(i) * 2u;
  denoise_buf[mo] = m1;
  denoise_buf[mo + 1u] = m2;
  denoise_buf[d_hist_len_off(hi) + u32(i)] = n;
  denoise_buf[d_var_off(0) + u32(i)] = max(0.0, m2 - m1 * m1);
}

// -- Pass 6a: SVGF a-trous diffuse wavelet filter ----------------------------

@compute @workgroup_size(128)
fn pt_atrous(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let px = i % w;
  let py = i / w;
  let gi = U.pingpong.x;
  let hi = U.pingpong.y;

  let step = P.x;
  let in_diff = d_diff_slot_off(P.y);
  let out_diff = d_diff_slot_off(P.z);
  let in_var = d_var_off(P.w);
  let out_var = d_var_off(1 - P.w);

  if (g_ld_i32(g_mat_off(), i) != MAT_LAMBERTIAN) {
    d_st3(out_diff, i, d_ld3(in_diff, i));
    denoise_buf[out_var + u32(i)] = denoise_buf[in_var + u32(i)];
    return;
  }

  let c_p = d_ld3(in_diff, i);
  let n_p = g_ld4(g_norm_off(gi), i).xyz;
  let v_p = denoise_buf[in_var + u32(i)];
  let l_p = luminance(c_p);
  let d_p = g_ld_f32(g_depth_off(), i);
  let s_p = g_ld_i32(g_inst_off(gi), i);
  let young = denoise_buf[d_hist_len_off(hi) + u32(i)] < 4.0;
  let n_pow = select(64.0, 8.0, young);
  let sigma_l = 4.0 * sqrt(max(v_p, 1e-5)) + 0.05;
  let sigma_z = 0.04 * max(d_p, 1e-6);

  var sum_c = vec3<f32>(0.0);
  var sum_v = 0.0;
  var sum_w = 0.0;
  for (var dy: i32 = -1; dy <= 1; dy += 1) {
    let wy = select(0.25, 0.5, dy == 0);
    let qy = py + dy * step;
    if (qy < 0 || qy >= h) { continue; }
    for (var dx: i32 = -1; dx <= 1; dx += 1) {
      let wx = select(0.25, 0.5, dx == 0);
      let qx = px + dx * step;
      if (qx < 0 || qx >= w) { continue; }
      let q = qy * w + qx;
      if (g_ld_i32(g_mat_off(), q) != MAT_LAMBERTIAN || (!young && g_ld_i32(g_inst_off(gi), q) != s_p)) {
        continue;
      }
      let c_q = d_ld3(in_diff, q);
      let w_n = pow(max(0.0, dot(n_p, g_ld4(g_norm_off(gi), q).xyz)), n_pow);
      let w_z = exp(-abs(d_p - g_ld_f32(g_depth_off(), q)) / sigma_z);
      let w_l = select(exp(-abs(l_p - luminance(c_q)) / sigma_l), 1.0, young);
      let wt = wx * wy * w_n * w_z * w_l;
      sum_c += c_q * wt;
      sum_v += denoise_buf[in_var + u32(q)] * wt * wt;
      sum_w += wt;
    }
  }
  if (sum_w > 1e-6) {
    d_st3(out_diff, i, sum_c / sum_w);
    denoise_buf[out_var + u32(i)] = sum_v / (sum_w * sum_w);
  } else {
    d_st3(out_diff, i, c_p);
    denoise_buf[out_var + u32(i)] = v_p;
  }
}

// -- Pass 6b: SVGF a-trous specular wavelet filter ---------------------------

@compute @workgroup_size(128)
fn pt_atrous_spec(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let px = i % w;
  let py = i / w;
  let gi = U.pingpong.x;

  let step = P.x;
  let in_spec = d_spec_slot_off(P.y);
  let out_spec = d_spec_slot_off(P.z);

  let c_p = d_ld3(in_spec, i);
  let inst = g_ld_i32(g_inst_off(gi), i);
  let mat = g_ld_i32(g_mat_off(), i);
  var fuzz = 0.0;
  if (inst >= 0) {
    let sh = load_shape(s_i32(U.off2.x + u32(inst)));
    if (mat == MAT_METAL) { fuzz = surface_fuzz(i, sh.param); }
    else if (mat == MAT_LAMBERTIAN && sh.coat > 0.0) { fuzz = surface_fuzz(i, sh.coat_fuzz); }
  }
  if (fuzz < 0.02 || (mat == MAT_METAL && step > 2)) {
    d_st3(out_spec, i, c_p);
    return;
  }

  let n_p = g_ld4(g_norm_off(gi), i).xyz;
  let d_p = g_ld_f32(g_depth_off(), i);
  let l_p = luminance(c_p);
  let sigma_z = 0.03 * max(d_p, 1e-6);
  let sigma_l = select(0.25 + 2.0 * l_p, 1e30, mat == MAT_LAMBERTIAN);
  let reach = min(fuzz * 10.0, 1.0);

  var sum = c_p;
  var wsum = 1.0;
  for (var dy: i32 = -1; dy <= 1; dy += 1) {
    for (var dx: i32 = -1; dx <= 1; dx += 1) {
      if (dx == 0 && dy == 0) { continue; }
      let qx = px + dx * step;
      let qy = py + dy * step;
      if (qx < 0 || qy < 0 || qx >= w || qy >= h) { continue; }
      let q = qy * w + qx;
      if (g_ld_i32(g_inst_off(gi), q) != inst || g_ld_i32(g_mat_off(), q) != mat) { continue; }
      let c_q = d_ld3(in_spec, q);
      let wt = reach * select(0.25, 0.5, dx == 0 || dy == 0) *
               pow(max(0.0, dot(n_p, g_ld4(g_norm_off(gi), q).xyz)), 32.0) *
               exp(-abs(d_p - g_ld_f32(g_depth_off(), q)) / sigma_z) *
               exp(-abs(l_p - luminance(c_q)) / sigma_l);
      sum += c_q * wt;
      wsum += wt;
    }
  }
  d_st3(out_spec, i, sum / wsum);
}

// -- Pass 7: Combine diffuse * albedo + specular -----------------------------

@compute @workgroup_size(128)
fn pt_color(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  if (i >= U.dims.x * U.dims.y) { return; }
  let mt = g_ld_i32(g_mat_off(), i);
  var lin = g_ld4(g_albedo_off(), i).xyz;
  if (mt == MAT_LAMBERTIAN) {
    let alb = select(d_ld3(d_hist_alb_off(U.pingpong.y), i), lin, U.converge_info.z != 0);
    lin = alb * d_ld3(d_diff_slot_off(U.final_slots.x), i) + d_ld3(d_spec_slot_off(U.final_slots.y), i);
  } else if (mt >= 0) {
    lin = d_ld3(d_spec_slot_off(U.final_slots.y), i);
  }
  o_st3(o_color_off(), i, lin);
}

// -- TAA / TAAU helpers ------------------------------------------------------

fn to_ycocg(c: vec3<f32>) -> vec3<f32> {
  return vec3<f32>(
    0.25 * c.x + 0.5 * c.y + 0.25 * c.z,
    0.5 * c.x - 0.5 * c.z,
    -0.25 * c.x + 0.5 * c.y - 0.25 * c.z
  );
}

fn from_ycocg(y: vec3<f32>) -> vec3<f32> {
  let t = y.x - y.z;
  return vec3<f32>(t + y.y, y.x + y.z, t - y.y);
}

fn history_catmull_rom(prev_off: u32, width: i32, height: i32, x: f32, y: f32) -> vec3<f32> {
  let x1f = floor(x);
  let y1f = floor(y);
  let tx = x - x1f;
  let ty = y - y1f;

  let tx2 = tx * tx;
  let tx3 = tx2 * tx;
  var wx = array<f32, 4>(
    -0.5 * tx3 + tx2 - 0.5 * tx,
     1.5 * tx3 - 2.5 * tx2 + 1.0,
    -1.5 * tx3 + 2.0 * tx2 + 0.5 * tx,
     0.5 * tx3 - 0.5 * tx2
  );

  let ty2 = ty * ty;
  let ty3 = ty2 * ty;
  var wy = array<f32, 4>(
    -0.5 * ty3 + ty2 - 0.5 * ty,
     1.5 * ty3 - 2.5 * ty2 + 1.0,
    -1.5 * ty3 + 2.0 * ty2 + 0.5 * ty,
     0.5 * ty3 - 0.5 * ty2
  );

  var sum = vec3<f32>(0.0);
  let x1i = i32(x1f);
  let y1i = i32(y1f);
  for (var j: i32 = 0; j < 4; j += 1) {
    let yy = clamp(y1i - 1 + j, 0, height - 1);
    var row = vec3<f32>(0.0);
    for (var k: i32 = 0; k < 4; k += 1) {
      let xx = clamp(x1i - 1 + k, 0, width - 1);
      row += o_ld3(prev_off, yy * width + xx) * wx[k];
    }
    sum += row * wy[j];
  }
  return sum;
}

fn taa_weight(c: vec3<f32>, k: f32) -> f32 {
  return 1.0 / (1.0 + k * U.grade.x * luminance(c));
}

fn taa_still(speed: f32) -> f32 { return max(0.0, 1.0 - 0.5 * speed); }

fn taa_blend(hist: vec3<f32>, cur: vec3<f32>, alpha: f32, k: f32) -> vec3<f32> {
  let wh = (1.0 - alpha) * taa_weight(hist, k);
  let wc = alpha * taa_weight(cur, k);
  return (hist * wh + cur * wc) / max(wh + wc, 1e-12);
}

// -- Pass 8a: Native-res TAA -------------------------------------------------

@compute @workgroup_size(128)
fn pt_taa(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let px = i % w;
  let py = i / w;
  let ti = U.pingpong.z;
  let out_off = o_taa_off(ti);
  let prev_off = o_taa_off(1 - ti);

  let c = o_ld3(o_color_off(), i);
  if (U.trace_params.y == 0 || U.frame_flags.x == 0) {
    o_st3(out_off, i, c);
    return;
  }

  var m1 = vec3<f32>(0.0);
  var m2 = vec3<f32>(0.0);
  for (var dy: i32 = -1; dy <= 1; dy += 1) {
    for (var dx: i32 = -1; dx <= 1; dx += 1) {
      let qx = clamp(px + dx, 0, w - 1);
      let qy = clamp(py + dy, 0, h - 1);
      let y = to_ycocg(o_ld3(o_color_off(), qy * w + qx));
      m1 += y;
      m2 += y * y;
    }
  }
  m1 /= 9.0;
  let vari = m2 / 9.0 - m1 * m1;
  let sigma = sqrt(max(vari, vec3<f32>(0.0)));
  let lo = m1 - sigma * U.taa_params.y;
  let hi = m1 + sigma * U.taa_params.y;

  let gi = U.pingpong.x;
  let inst = g_ld_i32(g_inst_off(gi), i);
  var rel: vec3<f32>;
  if (inst >= 0) {
    let cur = load_xf(U.off0.y, U.off0.z, U.off1.x, inst);
    let pr = load_xf(U.off1.y, U.off1.z, U.off1.w, inst);
    rel = xf_from_local(pr, xf_to_local(cur, g_ld4(g_pos_off(gi), i).xyz)) - U.prev_eye_d.xyz;
  } else {
    rel = camera_ray_cur(f32(px) + 0.5, f32(py) + 0.5);
  }

  let z = dot(rel, U.prev_w.xyz);
  var have = false;
  var hist = vec3<f32>(0.0);
  var speed = 0.0;
  if (z > 0.0) {
    var uf = dot(rel, U.prev_u.xyz) * (U.prev_eye_d.w / z) + f32(w) * 0.5;
    var vf = f32(h) * 0.5 - dot(rel, U.prev_v.xyz) * (U.prev_eye_d.w / z);
    if (inst >= 0) {
      uf += 0.5 - U.jitter_proj.x;
      vf += 0.5 - U.jitter_proj.y;
    }
    let x = uf - 0.5;
    let y = vf - 0.5;
    if (x >= -0.5 && y >= -0.5 && x <= f32(w) - 0.5 && y <= f32(h) - 0.5) {
      hist = history_catmull_rom(prev_off, w, h, x, y);
      speed = length(vec2<f32>(x - f32(px), y - f32(py)));
      have = true;
    }
  }
  if (!have) {
    o_st3(out_off, i, c);
    return;
  }
  let hy = clamp(to_ycocg(hist), lo, hi);
  let alpha = min(U.taa_params.x + 0.3 * min(speed * 0.25, 1.0), 1.0);
  o_st3(out_off, i, taa_blend(from_ycocg(hy), c, alpha, taa_still(speed)));
}

// -- Pass 8b: TAAU temporal upscaling ----------------------------------------

@compute @workgroup_size(128)
fn pt_taau(@builtin(global_invocation_id) gid: vec3<u32>) {
  let io = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  let ow = U.dims.z;
  let oh = U.dims.w;
  if (io >= ow * oh) { return; }

  let X = io % ow;
  let Y = io / ow;
  let sx = f32(w) / f32(ow);
  let sy = f32(h) / f32(oh);
  let cx = (f32(X) + 0.5) * sx;
  let cy = (f32(Y) + 0.5) * sy;
  let ix0 = clamp(i32(floor(cx - U.jitter_proj.x + 0.5)), 0, w - 1);
  let iy0 = clamp(i32(floor(cy - U.jitter_proj.y + 0.5)), 0, h - 1);

  var sum = vec3<f32>(0.0);
  var m1 = vec3<f32>(0.0);
  var m2 = vec3<f32>(0.0);
  var wsum = 0.0;
  let kw = select(1.0, 0.0, U.frame_flags.y != 0);
  for (var dy: i32 = -1; dy <= 1; dy += 1) {
    for (var dx: i32 = -1; dx <= 1; dx += 1) {
      let qx = clamp(ix0 + dx, 0, w - 1);
      let qy = clamp(iy0 + dy, 0, h - 1);
      let c = o_ld3(o_color_off(), qy * w + qx);
      let ox = (f32(qx) + U.jitter_proj.x - cx) / sx;
      let oy = (f32(qy) + U.jitter_proj.y - cy) / sy;
      let wt = exp(-U.taa_params.z * (ox * ox + oy * oy)) * taa_weight(c, kw);
      sum += c * wt;
      wsum += wt;
      let y = to_ycocg(c);
      m1 += y;
      m2 += y * y;
    }
  }
  let cur = select(o_ld3(o_color_off(), iy0 * w + ix0), sum / wsum, wsum > 1e-4);

  let ti = U.pingpong.z;
  let out_off = o_taa_off(ti);
  let prev_off = o_taa_off(1 - ti);

  if (U.trace_params.y == 0 || U.frame_flags.x == 0) {
    o_st3(out_off, io, cur);
    return;
  }

  m1 /= 9.0;
  let vari = m2 / 9.0 - m1 * m1;
  let sigma = sqrt(max(vari, vec3<f32>(0.0)));
  let lo = m1 - sigma * U.taa_params.y;
  let hi = m1 + sigma * U.taa_params.y;

  let gi = U.pingpong.x;
  let i0 = iy0 * w + ix0;
  let inst = g_ld_i32(g_inst_off(gi), i0);
  var rel: vec3<f32>;
  if (inst >= 0) {
    let cu = load_xf(U.off0.y, U.off0.z, U.off1.x, inst);
    let pr = load_xf(U.off1.y, U.off1.z, U.off1.w, inst);
    rel = xf_from_local(pr, xf_to_local(cu, g_ld4(g_pos_off(gi), i0).xyz)) - U.prev_eye_d.xyz;
  } else {
    rel = camera_ray_cur(cx, cy);
  }

  let z = dot(rel, U.prev_w.xyz);
  var have = false;
  var hist = vec3<f32>(0.0);
  var speed = 0.0;
  if (z > 0.0) {
    let d = U.prev_eye_d.w / sx;
    var uf = dot(rel, U.prev_u.xyz) * (d / z) + f32(ow) * 0.5;
    var vf = f32(oh) * 0.5 - dot(rel, U.prev_v.xyz) * (d / z);
    if (inst >= 0) {
      uf += (f32(X) + 0.5) - (f32(ix0) + U.jitter_proj.x) / sx;
      vf += (f32(Y) + 0.5) - (f32(iy0) + U.jitter_proj.y) / sy;
    }
    let x = uf - 0.5;
    let y = vf - 0.5;
    if (x >= -0.5 && y >= -0.5 && x <= f32(ow) - 0.5 && y <= f32(oh) - 0.5) {
      hist = history_catmull_rom(prev_off, ow, oh, x, y);
      speed = length(vec2<f32>(x - f32(X), y - f32(Y)));
      have = true;
    }
  }
  if (!have) {
    o_st3(out_off, io, cur);
    return;
  }
  let hy = clamp(to_ycocg(hist), lo, hi);
  let mt = g_ld_i32(g_mat_off(), i0);
  let near = select(U.taa_params.w + (1.0 - U.taa_params.w) * min(1.0, wsum), 1.0,
                    mt == MAT_METAL || mt == MAT_DIELECTRIC);
  let alpha = min(U.taa_params.x + 0.3 * min(speed * 0.25, 1.0), 1.0) * near;
  o_st3(out_off, io, taa_blend(from_ycocg(hy), cur, alpha, taa_still(speed)));
}

// -- Pass 9: Progressive convergence mean ------------------------------------

@compute @workgroup_size(128)
fn pt_converge(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  if (i >= U.dims.z * U.dims.w) { return; }
  let c = o_ld3(o_taa_off(U.pingpong.z), i);
  let n = U.converge_info.x - U.converge_info.y;
  if (n <= 0) {
    o_st3(o_mean_off(), i, c);
    return;
  }
  let k = f32(min(n + 1, 4194304));
  let m = o_ld3(o_mean_off(), i);
  o_st3(o_mean_off(), i, m + (c - m) * (1.0 / k));
}

// -- Pass 10: Tonemap, debug views, sRGB composite ---------------------------

fn heat_color(t_in: f32) -> vec3<f32> {
  let t = clamp(t_in, 0.0, 1.0);
  var k = array<vec3<f32>, 5>(
    vec3<f32>(0.05, 0.05, 0.6),
    vec3<f32>(0.0, 0.7, 0.9),
    vec3<f32>(0.1, 0.8, 0.1),
    vec3<f32>(1.0, 0.9, 0.0),
    vec3<f32>(0.9, 0.1, 0.05)
  );
  let x = t * 4.0;
  let a = min(i32(x), 3);
  return mix(k[a], k[a + 1], x - f32(a));
}

@compute @workgroup_size(128)
fn pt_composite(@builtin(global_invocation_id) gid: vec3<u32>) {
  let io = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  let ow = U.dims.z;
  let oh = U.dims.w;
  if (io >= ow * oh) { return; }

  let px = io % ow;
  let py = io / ow;
  let tx = min(i32((f32(px) + 0.5) * f32(w) / f32(ow)), w - 1);
  let ty = min(i32((f32(py) + 0.5) * f32(h) / f32(oh)), h - 1);
  let i = ty * w + tx;
  let gi = U.pingpong.x;
  let hi = U.pingpong.y;
  let mt = g_ld_i32(g_mat_off(), i);

  let color_off = select(o_taa_off(U.pingpong.z), o_mean_off(), U.final_slots.z != 0);
  var lin = o_ld3(color_off, io);
  var tonemapped = true;
  let view = U.frame_flags.w;

  if (view == VIEW_ALBEDO) {
    lin = g_ld4(g_albedo_off(), i).xyz;
    tonemapped = false;
  } else if (view == VIEW_NORMAL) {
    lin = select(vec3<f32>(0.0), g_ld4(g_norm_off(gi), i).xyz * 0.5 + vec3<f32>(0.5), mt >= 0);
    tonemapped = false;
  } else if (view == VIEW_DEPTH) {
    let near = U.jitter_proj.w / (U.jitter_proj.z - 1.0);
    let z = select(1e30, max(dot(g_ld4(g_pos_off(gi), i).xyz - U.cam_eye_d.xyz, U.cam_w.xyz), 0.0), mt >= 0);
    lin = vec3<f32>(1.0 - z / (z + 100.0 * abs(near)));
    tonemapped = false;
  } else if (view == VIEW_DIFFUSE) {
    lin = select(vec3<f32>(0.0), d_ld3(d_diff_slot_off(U.final_slots.x), i), mt == MAT_LAMBERTIAN);
  } else if (view == VIEW_SPECULAR) {
    lin = select(vec3<f32>(0.0), d_ld3(d_spec_slot_off(U.final_slots.y), i), mt >= 0);
  } else if (view == VIEW_NOISY) {
    lin = g_ld4(g_albedo_off(), i).xyz;
    if (mt == MAT_LAMBERTIAN) {
      lin = lin * r_ld4(curr_diff_off(), i) + r_ld4(curr_spec_off(), i);
    } else if (mt >= 0) {
      lin = r_ld4(curr_spec_off(), i);
    }
  } else if (view == VIEW_HISTORY) {
    lin = select(vec3<f32>(0.0), heat_color(denoise_buf[d_hist_len_off(hi) + u32(i)] / max(U.hist_params.x, 1.0)), mt >= 0);
    tonemapped = false;
  } else if (view == VIEW_VARIANCE) {
    let l = luminance(d_ld3(d_diff_slot_off(U.final_slots.x), i));
    let v = denoise_buf[d_var_off(0) + u32(i)];
    lin = select(vec3<f32>(0.0), heat_color(sqrt(max(v, 0.0)) / max(l, 1e-3)), mt == MAT_LAMBERTIAN);
    tonemapped = false;
  } else if (view == VIEW_MATERIAL) {
    var cols = array<vec3<f32>, 4>(
      vec3<f32>(0.5),
      vec3<f32>(0.9, 0.7, 0.2),
      vec3<f32>(0.3, 0.6, 1.0),
      vec3<f32>(1.0)
    );
    lin = select(vec3<f32>(0.0), cols[clamp(mt, 0, 3)], mt >= 0 && mt < 4);
    tonemapped = false;
  } else if (view == VIEW_COAT) {
    let cval = g_ld_f32(g_coat_off(), i);
    lin = select(vec3<f32>(0.0), heat_color(cval * 4.0), cval > 0.0);
    tonemapped = false;
  }

  if (tonemapped) {
    lin *= U.grade.x;
    let tm = U.frame_flags.z;
    if (tm == TONEMAP_ACES) {
      lin = vec3<f32>(aces_tonemap(lin.x), aces_tonemap(lin.y), aces_tonemap(lin.z));
    } else if (tm == TONEMAP_REINHARD) {
      lin = max(lin, vec3<f32>(0.0));
      lin = lin / (1.0 + maxc(lin));
    }
  }

  var sc = vec3<f32>(linear_to_srgb(lin.x), linear_to_srgb(lin.y), linear_to_srgb(lin.z));
  let contrast = U.grade.y;
  let saturation = U.grade.z;
  if (tonemapped && (contrast != 1.0 || saturation != 1.0)) {
    sc = clamp(vec3<f32>(0.5) + (sc - vec3<f32>(0.5)) * contrast, vec3<f32>(0.0), vec3<f32>(1.0));
    let luma = 0.299 * sc.x + 0.587 * sc.y + 0.114 * sc.z;
    sc = vec3<f32>(luma) + (sc - vec3<f32>(luma)) * saturation;
  }

  let packed = srgb_byte(sc.x) | (srgb_byte(sc.y) << 8u) | (srgb_byte(sc.z) << 16u) | (255u << 24u);
  // Store top-row-first (py = 0 is top of image) for direct WebGPU canvas & PNG presentation.
  out_buf[o_rgba_off() + u32(io)] = packed;
}
