// Path-tracing compute passes for TinyPathTracer WebGPU:
//   pt_gbuffer, pt_sharc_update, pt_sharc_insert, pt_sharc_resolve,
//   pt_restir_initial, pt_restir_reuse, pt_shade.
// Concatenated after common.wgsl at runtime.

@group(1) @binding(0) var<storage, read_write> gbuf: array<u32>;
@group(1) @binding(1) var<storage, read_write> reservoirs: array<u32>;
@group(1) @binding(2) var<storage, read_write> sharc_atomics: array<atomic<u32>>;
@group(1) @binding(3) var<storage, read_write> sharc_data: array<f32>;

// -- G-buffer helpers (packed inside gbuf) -----------------------------------

fn g_npix() -> u32 { return u32(U.dims.x * U.dims.y); }

fn g_pos_off(slot: i32) -> u32 { return u32(slot) * 4u * g_npix(); }
fn g_norm_off(slot: i32) -> u32 { return (8u + u32(slot) * 4u) * g_npix(); }
fn g_albedo_off() -> u32 { return 16u * g_npix(); }
fn g_depth_off() -> u32 { return 20u * g_npix(); }
fn g_coat_off() -> u32 { return 21u * g_npix(); }
fn g_inst_off(slot: i32) -> u32 { return (22u + u32(slot)) * g_npix(); }
fn g_mat_off() -> u32 { return 24u * g_npix(); }

fn g_ld4(base: u32, i: i32) -> vec4<f32> {
  let o = base + u32(i) * 4u;
  return vec4<f32>(bitcast<f32>(gbuf[o]), bitcast<f32>(gbuf[o + 1u]),
                   bitcast<f32>(gbuf[o + 2u]), bitcast<f32>(gbuf[o + 3u]));
}

fn g_st4(base: u32, i: i32, v: vec4<f32>) {
  let o = base + u32(i) * 4u;
  gbuf[o] = bitcast<u32>(v.x);
  gbuf[o + 1u] = bitcast<u32>(v.y);
  gbuf[o + 2u] = bitcast<u32>(v.z);
  gbuf[o + 3u] = bitcast<u32>(v.w);
}

fn g_ld_f32(base: u32, i: i32) -> f32 { return bitcast<f32>(gbuf[base + u32(i)]); }
fn g_st_f32(base: u32, i: i32, v: f32) { gbuf[base + u32(i)] = bitcast<u32>(v); }
fn g_ld_i32(base: u32, i: i32) -> i32 { return bitcast<i32>(gbuf[base + u32(i)]); }
fn g_st_i32(base: u32, i: i32, v: i32) { gbuf[base + u32(i)] = bitcast<u32>(v); }

fn geometric_normal(i: i32, n: vec3<f32>) -> vec3<f32> {
  let p = g_ld4(g_norm_off(U.pingpong.x), i).w;
  return select(n, unpack_axis(p), bitcast<u32>(p) != 0u);
}

fn surface_fuzz(i: i32, fallback: f32) -> f32 {
  let r = g_ld4(g_pos_off(U.pingpong.x), i).w;
  return select(fallback, 2.0 * r * r, r >= 0.0);
}

// -- Reservoir & shading output helpers (packed inside reservoirs) -----------

struct PtReservoir {
  light_u: f32,
  light_v: f32,
  w_sum: f32,
  W: f32,
  M: f32,
  target_pdf: f32,
  light: i32,
};

fn res_base(which: i32) -> u32 { return u32(which) * 8u * g_npix(); }
fn curr_diff_off() -> u32 { return 24u * g_npix(); }
fn curr_spec_off() -> u32 { return 28u * g_npix(); }

fn load_res(which: i32, i: i32) -> PtReservoir {
  let o = res_base(which) + u32(i) * PT_RES_WORDS;
  return PtReservoir(
    bitcast<f32>(reservoirs[o + 0u]),
    bitcast<f32>(reservoirs[o + 1u]),
    bitcast<f32>(reservoirs[o + 2u]),
    bitcast<f32>(reservoirs[o + 3u]),
    bitcast<f32>(reservoirs[o + 4u]),
    bitcast<f32>(reservoirs[o + 5u]),
    bitcast<i32>(reservoirs[o + 6u])
  );
}

fn store_res(which: i32, i: i32, r: PtReservoir) {
  let o = res_base(which) + u32(i) * PT_RES_WORDS;
  reservoirs[o + 0u] = bitcast<u32>(r.light_u);
  reservoirs[o + 1u] = bitcast<u32>(r.light_v);
  reservoirs[o + 2u] = bitcast<u32>(r.w_sum);
  reservoirs[o + 3u] = bitcast<u32>(r.W);
  reservoirs[o + 4u] = bitcast<u32>(r.M);
  reservoirs[o + 5u] = bitcast<u32>(r.target_pdf);
  reservoirs[o + 6u] = bitcast<u32>(r.light);
  reservoirs[o + 7u] = 0u;
}

fn st_shade(i: i32, diff: vec3<f32>, spec: vec3<f32>) {
  let od = curr_diff_off() + u32(i) * 4u;
  reservoirs[od + 0u] = bitcast<u32>(diff.x);
  reservoirs[od + 1u] = bitcast<u32>(diff.y);
  reservoirs[od + 2u] = bitcast<u32>(diff.z);
  reservoirs[od + 3u] = 0u;
  let os = curr_spec_off() + u32(i) * 4u;
  reservoirs[os + 0u] = bitcast<u32>(spec.x);
  reservoirs[os + 1u] = bitcast<u32>(spec.y);
  reservoirs[os + 2u] = bitcast<u32>(spec.z);
  reservoirs[os + 3u] = 0u;
}

// -- SHARC buffer accessors --------------------------------------------------

fn atomic_add_f32(idx: u32, val: f32) {
  var old = atomicLoad(&sharc_atomics[idx]);
  loop {
    let next = bitcast<u32>(bitcast<f32>(old) + val);
    let res = atomicCompareExchangeWeak(&sharc_atomics[idx], old, next);
    if (res.exchanged) { break; }
    old = res.old_value;
  }
}

fn sharc_query(pos: vec3<f32>, normal: vec3<f32>, dist: f32, out: ptr<function, vec3<f32>>) -> bool {
  let st = sharc_slot_tag(pos, normal, dist);
  for (var probe: u32 = 0u; probe < 4u; probe += 1u) {
    let idx = (st.x + probe) & SHARC_MASK;
    if (atomicLoad(&sharc_atomics[idx]) == st.y) {
      let o = idx * 4u;
      *out = vec3<f32>(sharc_data[o], sharc_data[o + 1u], sharc_data[o + 2u]);
      return true;
    }
  }
  return false;
}

fn sharc_query_jittered(pos: vec3<f32>, normal: vec3<f32>, dist: f32,
                        rng: ptr<function, u32>, out: ptr<function, vec3<f32>>) -> bool {
  let cell = exp2(f32(sharc_level(dist)));
  let onb = make_onb(normal);
  let j1 = (randf(rng) - 0.5) * cell;
  let j2 = (randf(rng) - 0.5) * cell;
  if (sharc_query(pos + onb.t * j1 + onb.b * j2, normal, dist, out)) { return true; }
  return sharc_query(pos, normal, dist, out);
}

fn sharc_insert_sample(pos: vec3<f32>, normal: vec3<f32>, dist: f32, rad: vec3<f32>) {
  let st = sharc_slot_tag(pos, normal, dist);
  var slot: i32 = -1;
  for (var probe: u32 = 0u; probe < 4u && slot < 0; probe += 1u) {
    let idx = (st.x + probe) & SHARC_MASK;
    if (atomicLoad(&sharc_atomics[idx]) == st.y) { slot = i32(idx); }
  }
  for (var probe: u32 = 0u; probe < 4u && slot < 0; probe += 1u) {
    let idx = (st.x + probe) & SHARC_MASK;
    var expected: u32 = 0u;
    loop {
      let res = atomicCompareExchangeWeak(&sharc_atomics[idx], expected, st.y);
      if (res.exchanged || res.old_value == st.y) {
        slot = i32(idx);
        break;
      }
      if (res.old_value != 0u) { break; }
      expected = res.old_value;
    }
  }
  if (slot < 0) { return; }
  let uslot = u32(slot);
  let accum_base = SHARC_TABLE_SIZE + uslot * 3u;
  atomic_add_f32(accum_base + 0u, rad.x);
  atomic_add_f32(accum_base + 1u, rad.y);
  atomic_add_f32(accum_base + 2u, rad.z);
  atomicAdd(&sharc_atomics[4u * SHARC_TABLE_SIZE + uslot], 1u);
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

// -- Pass 1: G-buffer --------------------------------------------------------

@compute @workgroup_size(128)
fn pt_gbuffer(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let px = i % w;
  let py = i / w;
  let gi = U.pingpong.x;
  let eye = U.cam_eye_d.xyz;
  let jx = f32(px) + U.jitter_proj.x;
  let jy = f32(py) + U.jitter_proj.y;
  let rd = camera_ray_cur(jx, jy);
  var ro = eye;
  var hit = trace_closest(ro, rd);
  var coat = 0.0;
  var travelled = 0.0;
  for (var pane: i32 = 0; pane < 2 && hit.inst >= 0; pane += 1) {
    let p = eval_surface(ro, rd, hit);
    if (!thin_pane(p)) { break; }
    let c = 1.0 - min(abs(dot(rd, p.ns)), 1.0);
    let c2 = c * c;
    coat = max(coat, c2 * c2 * c);
    let back = select(p.ns, -p.ns, dot(rd, p.ns) < 0.0);
    travelled += hit.t;
    ro = p.p + back * offset_eps(p.p);
    hit = trace_closest(ro, rd);
  }
  g_st_f32(g_coat_off(), i, select(0.0, coat, hit.inst >= 0));
  if (hit.inst < 0) {
    g_st4(g_pos_off(gi), i, vec4<f32>(0.0));
    g_st4(g_norm_off(gi), i, vec4<f32>(0.0));
    g_st4(g_albedo_off(), i, vec4<f32>(camera_miss(rd, jx, jy), 0.0));
    g_st_f32(g_depth_off(), i, -1.0);
    g_st_i32(g_inst_off(gi), i, -1);
    g_st_i32(g_mat_off(), i, -1);
    return;
  }
  let sf = eval_surface(ro, rd, hit);
  let fn_out = face_forward(sf, rd);
  let hs = load_shape(s_i32(U.off2.x + u32(hit.inst)));
  if (sf.mat == MAT_LAMBERTIAN && hs.coat > 0.0) {
    let c = 1.0 - min(abs(dot(rd, fn_out.ns)), 1.0);
    let c2 = c * c;
    g_st_f32(g_coat_off(), i, hs.coat + max(hs.coat_grazing - hs.coat, 0.0) * c2 * c2 * c);
  }
  let norm_w = select(0.0, pack_axis(fn_out.ng), hs.normal_texture >= 0);
  let alb_w = select(0.0, pack_axis(sf.tangent), hs.anisotropy > 0.0);
  let alb_rgb = select(sf.albedo, sf.emission, hs.single_sided_emission != 0);
  let stored_n = select(fn_out.ns, sf.ns, sf.mat == MAT_DIELECTRIC);
  g_st4(g_pos_off(gi), i, vec4<f32>(sf.p, sf.roughness));
  g_st4(g_norm_off(gi), i, vec4<f32>(stored_n, norm_w));
  g_st4(g_albedo_off(), i, vec4<f32>(alb_rgb, alb_w));
  g_st_f32(g_depth_off(), i, travelled + hit.t);
  g_st_i32(g_inst_off(gi), i, hit.inst);
  g_st_i32(g_mat_off(), i, sf.mat);
}

// -- Pass 2: SHARC radiance cache --------------------------------------------

@compute @workgroup_size(128)
fn pt_sharc_update(@builtin(global_invocation_id) gid: vec3<u32>) {
  let tile = U.trace_params.x;
  let w = U.dims.x;
  let h = U.dims.y;
  let tw = (w + tile - 1) / tile;
  let th = (h + tile - 1) / tile;
  let i = i32(gid.x);
  if (i >= tw * th) { return; }
  let rec_base = 5u * SHARC_TABLE_SIZE + u32(i) * 48u;
  for (var k: u32 = 0u; k < 4u; k += 1u) {
    sharc_data[rec_base + k * 12u + 7u] = 0.0;
  }
  let frame_idx = U.frame_flags.x;
  let px = (i % tw) * tile + (frame_idx % tile);
  let py = (i / tw) * tile + ((frame_idx / tile) % tile);
  if (px >= w || py >= h) { return; }

  var rng = rand_init(918273 + frame_idx * 4099, py * w + px);
  let eye = U.cam_eye_d.xyz;
  let jx = f32(px) + randf(&rng);
  let jy = f32(py) + randf(&rng);
  var rd = camera_ray_cur(jx, jy);
  var ro = eye;
  var P: array<vec3<f32>, 4>;
  var N: array<vec3<f32>, 4>;
  var A: array<vec3<f32>, 4>;
  var D: array<vec3<f32>, 4>;
  var through: array<vec3<f32>, 4>;
  var R: array<f32, 4>;
  var nv: i32 = 0;
  var path_len: f32 = 0.0;
  var tail = vec3<f32>(0.0);

  for (var bounce: i32 = 0; bounce < 8; bounce += 1) {
    let hit = trace_closest(ro, rd);
    path_len += hit.t;
    if (hit.inst < 0) {
      if (nv > 0) { tail = sky_radiance(rd); }
      break;
    }
    let sf = eval_surface(ro, rd, hit);
    if (sf.mat == MAT_EMISSIVE) {
      if (nv > 0 && U.sun_dir_lampon.w < 0.5 && !(tri_lights_sampled() && hit.prim >= 0)) {
        tail = sf.emission;
      }
      break;
    }
    let fn_out = face_forward(sf, rd);
    if (sf.mat == MAT_LAMBERTIAN) {
      if (nv == 4) {
        var cached = vec3<f32>(0.0);
        if (sharc_query(sf.p, fn_out.ns, length(sf.p - eye), &cached)) {
          tail = sf.albedo * cached;
        }
        break;
      }
      let off = sf.p + fn_out.ng * offset_eps(sf.p);
      P[nv] = sf.p;
      N[nv] = fn_out.ns;
      A[nv] = sf.albedo;
      R[nv] = select(length(sf.p - eye), path_len, nv == 0);
      D[nv] = direct_light(off, fn_out.ns, &rng);
      through[nv] = vec3<f32>(1.0);
      nv += 1;
      rd = sample_cosine_hemisphere(&rng, fn_out.ns);
      ro = off;
      if (dot(rd, fn_out.ng) <= 0.0) { break; }
    } else if (sf.mat == MAT_METAL) {
      var weight = vec3<f32>(1.0);
      let od = metal_ray(hit, sf, rd, fn_out.ns, &weight, &rng);
      if (nv > 0 && sf.roughness >= 0.0) { through[nv - 1] *= weight; }
      if (dot(od, fn_out.ng) <= 0.0) { break; }
      ro = sf.p + fn_out.ng * offset_eps(sf.p);
      rd = od;
    } else if (sf.mat == MAT_DIELECTRIC) {
      if (nv > 0 && dot(rd, sf.ng) > 0.0) {
        let sh = load_shape(s_i32(U.off2.x + u32(hit.inst)));
        through[nv - 1] *= transmission_factor(sh, hit.t);
      }
      var nudge = vec3<f32>(0.0);
      rd = refract_or_reflect(&rng, rd, sf.ns, sf.param, &nudge);
      ro = sf.p + nudge * offset_eps(sf.p);
    } else {
      break;
    }
  }

  var incoming = tail;
  let clamp_ind = U.grade.w;
  for (var k: i32 = nv - 1; k >= 0; k -= 1) {
    var e = D[k] + through[k] * incoming;
    let le = luminance(e);
    if (clamp_ind > 0.0 && le > 4.0 * clamp_ind) { e *= (4.0 * clamp_ind / le); }
    let o = rec_base + u32(k) * 12u;
    sharc_data[o + 0u] = P[k].x; sharc_data[o + 1u] = P[k].y; sharc_data[o + 2u] = P[k].z; sharc_data[o + 3u] = R[k];
    sharc_data[o + 4u] = N[k].x; sharc_data[o + 5u] = N[k].y; sharc_data[o + 6u] = N[k].z; sharc_data[o + 7u] = 1.0;
    sharc_data[o + 8u] = e.x;    sharc_data[o + 9u] = e.y;    sharc_data[o + 10u] = e.z;   sharc_data[o + 11u] = 0.0;
    incoming = A[k] * e;
  }
}

@compute @workgroup_size(128)
fn pt_sharc_insert(@builtin(global_invocation_id) gid: vec3<u32>) {
  let j = i32(gid.x);
  if (j >= U.converge_info.w) { return; }
  let o = 5u * SHARC_TABLE_SIZE + u32(j) * 12u;
  if (sharc_data[o + 7u] <= 0.0) { return; }
  let pos = vec3<f32>(sharc_data[o], sharc_data[o + 1u], sharc_data[o + 2u]);
  let dist = sharc_data[o + 3u];
  let norm = vec3<f32>(sharc_data[o + 4u], sharc_data[o + 5u], sharc_data[o + 6u]);
  let rad = vec3<f32>(sharc_data[o + 8u], sharc_data[o + 9u], sharc_data[o + 10u]);
  sharc_insert_sample(pos, norm, dist, rad);
}

@compute @workgroup_size(256)
fn pt_sharc_resolve(@builtin(global_invocation_id) gid: vec3<u32>) {
  let idx = gid.x;
  if (idx >= SHARC_TABLE_SIZE) { return; }
  let cnt = atomicLoad(&sharc_atomics[4u * SHARC_TABLE_SIZE + idx]);
  let rad_off = idx * 4u;
  let hist_off = 4u * SHARC_TABLE_SIZE + idx;
  if (cnt == 0u) {
    if (atomicLoad(&sharc_atomics[idx]) == 0u) { return; }
    var age = sharc_data[rad_off + 3u] + 1.0;
    if (age > SHARC_STALE_FRAMES) {
      atomicStore(&sharc_atomics[idx], 0u);
      sharc_data[hist_off] = 0.0;
      sharc_data[rad_off + 0u] = 0.0;
      sharc_data[rad_off + 1u] = 0.0;
      sharc_data[rad_off + 2u] = 0.0;
      age = 0.0;
    }
    sharc_data[rad_off + 3u] = age;
    return;
  }
  let ab = SHARC_TABLE_SIZE + idx * 3u;
  let nr = vec3<f32>(
    bitcast<f32>(atomicLoad(&sharc_atomics[ab + 0u])),
    bitcast<f32>(atomicLoad(&sharc_atomics[ab + 1u])),
    bitcast<f32>(atomicLoad(&sharc_atomics[ab + 2u]))
  ) / f32(cnt);
  let h = min(sharc_data[hist_off] + 1.0, 20.0);
  let alpha = 1.0 / h;
  let prev = vec3<f32>(sharc_data[rad_off], sharc_data[rad_off + 1u], sharc_data[rad_off + 2u]);
  let blended = mix(prev, nr, alpha);
  sharc_data[rad_off + 0u] = blended.x;
  sharc_data[rad_off + 1u] = blended.y;
  sharc_data[rad_off + 2u] = blended.z;
  sharc_data[rad_off + 3u] = 0.0;
  sharc_data[hist_off] = h;
  atomicStore(&sharc_atomics[ab + 0u], 0u);
  atomicStore(&sharc_atomics[ab + 1u], 0u);
  atomicStore(&sharc_atomics[ab + 2u], 0u);
  atomicStore(&sharc_atomics[4u * SHARC_TABLE_SIZE + idx], 0u);
}

// -- Pass 3: ReSTIR DI -------------------------------------------------------

@compute @workgroup_size(128)
fn pt_restir_initial(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  var r = PtReservoir(0.5, 0.5, 0.0, 0.0, 0.0, 0.0, -1);
  if (g_ld_i32(g_mat_off(), i) != MAT_LAMBERTIAN) { store_res(0, i, r); return; }
  let gi = U.pingpong.x;
  let pos = g_ld4(g_pos_off(gi), i).xyz;
  let n = g_ld4(g_norm_off(gi), i).xyz;
  let pos_off = pos + geometric_normal(i, n) * offset_eps(pos);
  let px = i % w;
  let py = i / w;
  var rng = rand_init(314159 + U.frame_flags.x * 10007, py * w + px);
  let lamp = U.sun_dir_lampon.w > 0.5;
  var l_dir = vec3<f32>(0.0);
  var l_dist: f32 = 0.0;
  for (var k: i32 = 0; k < 8; k += 1) {
    // select evaluates both operands. An explicit branch avoids eight CDF
    // searches per diffuse pixel when the analytic lamp is the sampled light.
    let pick = randf(&rng); // preserve the random sequence in both branches
    var light: i32 = -1;
    var pdf: f32 = 1.0;
    if (!lamp) {
      light = pick_tri_light(pick);
      pdf = tri_light_pick_pdf(light);
    }
    let lu = randf(&rng);
    let lv = randf(&rng);
    let p_hat = luminance(light_sample_f(light, lu, lv, pos_off, n, &l_dir, &l_dist));
    let wt = select(0.0, p_hat / pdf, pdf > 0.0);
    r.w_sum += wt;
    r.M += 1.0;
    if (r.w_sum > 0.0 && randf(&rng) * r.w_sum < wt) {
      r.light_u = lu; r.light_v = lv; r.target_pdf = p_hat; r.light = light;
    }
  }
  if (r.target_pdf > 0.0 && r.M > 0.0) {
    r.W = r.w_sum / (r.M * r.target_pdf);
    let _f = light_sample_f(r.light, r.light_u, r.light_v, pos_off, n, &l_dir, &l_dist);
    if (trace_shadow(pos_off, l_dir, select(l_dist * 0.999, l_dist, lamp))) {
      r.W = 0.0; r.w_sum = 0.0;
    }
  }
  store_res(0, i, r);
}

@compute @workgroup_size(128)
fn pt_restir_reuse(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let prev_slot = 1 + U.pingpong.w;
  let out_slot = 1 + (1 - U.pingpong.w);
  let c = load_res(0, i);
  if (g_ld_i32(g_mat_off(), i) != MAT_LAMBERTIAN) { store_res(out_slot, i, c); return; }
  let gi = U.pingpong.x;
  let pos = g_ld4(g_pos_off(gi), i).xyz;
  let n = g_ld4(g_norm_off(gi), i).xyz;
  let pos_off = pos + geometric_normal(i, n) * offset_eps(pos);
  let depth = g_ld_f32(g_depth_off(), i);
  let inst = g_ld_i32(g_inst_off(gi), i);
  let px = i % w;
  let py = i / w;
  var rng = rand_init(271828 + U.frame_flags.x * 7907, py * w + px);
  var out = PtReservoir(c.light_u, c.light_v, c.target_pdf * c.W * c.M, 0.0, c.M, c.target_pdf, c.light);
  var l_dir = vec3<f32>(0.0);
  var l_dist: f32 = 0.0;
  var rxy = vec2<i32>(0, 0);
  if (U.frame_flags.x > 0 && reproject(inst, pos, n, &rxy)) {
    let p = load_res(prev_slot, rxy.y * w + rxy.x);
    let m_prev = min(p.M, 20.0);
    if (m_prev > 0.0) {
      let p_hat = luminance(light_sample_f(p.light, p.light_u, p.light_v, pos_off, n, &l_dir, &l_dist));
      let wt = p_hat * p.W * m_prev;
      out.w_sum += wt;
      out.M += m_prev;
      if (out.w_sum > 0.0 && randf(&rng) * out.w_sum < wt) {
        out.light_u = p.light_u; out.light_v = p.light_v; out.target_pdf = p_hat; out.light = p.light;
      }
    }
  }
  for (var k: i32 = 0; k < 4; k += 1) {
    let ang = 2.0 * PT_PI * randf(&rng);
    let rad = 12.0 * sqrt(randf(&rng));
    let nx = clamp(px + i32(cos(ang) * rad), 0, w - 1);
    let ny = clamp(py + i32(sin(ang) * rad), 0, h - 1);
    let j = ny * w + nx;
    if (g_ld_i32(g_mat_off(), j) != MAT_LAMBERTIAN || g_ld_i32(g_inst_off(gi), j) != inst) { continue; }
    if (dot(n, g_ld4(g_norm_off(gi), j).xyz) < 0.92 || abs(depth - g_ld_f32(g_depth_off(), j)) > 0.05 * depth) { continue; }
    let nb = load_res(0, j);
    let m_nb = min(nb.M, 8.0);
    if (m_nb <= 0.0) { continue; }
    let p_hat = luminance(light_sample_f(nb.light, nb.light_u, nb.light_v, pos_off, n, &l_dir, &l_dist));
    let wt = p_hat * nb.W * m_nb;
    out.w_sum += wt;
    out.M += m_nb;
    if (out.w_sum > 0.0 && randf(&rng) * out.w_sum < wt) {
      out.light_u = nb.light_u; out.light_v = nb.light_v; out.target_pdf = p_hat; out.light = nb.light;
    }
  }
  if (out.target_pdf > 0.0 && out.M > 0.0) { out.W = out.w_sum / (out.M * out.target_pdf); }
  store_res(out_slot, i, out);
}

// -- Pass 4: Shading ---------------------------------------------------------

fn diffuse_hit(sf: Surf, ng: vec3<f32>, n: vec3<f32>, rng: ptr<function, u32>) -> vec3<f32> {
  var cached = vec3<f32>(0.0);
  if (sharc_query_jittered(sf.p, n, length(sf.p - U.cam_eye_d.xyz), rng, &cached)) {
    return sf.albedo * cached;
  }
  return sf.albedo * direct_light(sf.p + ng * offset_eps(sf.p), n, rng);
}

fn diffuse_hit_smooth(sf: Surf, ng: vec3<f32>, n: vec3<f32>, dist: f32, rng: ptr<function, u32>) -> vec3<f32> {
  var sum = vec3<f32>(0.0);
  var found: i32 = 0;
  for (var k: i32 = 0; k < 4; k += 1) {
    var cached = vec3<f32>(0.0);
    if (sharc_query_jittered(sf.p, n, dist, rng, &cached)) {
      sum += cached;
      found += 1;
    }
  }
  if (found > 0) { return sf.albedo * (sum / f32(found)); }
  return sf.albedo * direct_light(sf.p + ng * offset_eps(sf.p), n, rng);
}

fn specular_radiance(ro0: vec3<f32>, rd0: vec3<f32>, tp0: vec3<f32>, dist0: f32,
                     rng: ptr<function, u32>, splits_in: i32) -> vec3<f32> {
  var st_o: array<vec3<f32>, 4>;
  var st_d: array<vec3<f32>, 4>;
  var st_t: array<vec3<f32>, 4>;
  var st_b: array<i32, 4>;
  var st_r: array<f32, 4>;
  st_o[0] = ro0; st_d[0] = rd0; st_t[0] = tp0; st_b[0] = 0; st_r[0] = dist0;
  var sp: i32 = 1;
  var splits = splits_in;
  var sum = vec3<f32>(0.0);
  let max_bounces = U.trace_params.z;

  while (sp > 0) {
    sp -= 1;
    var ro = st_o[sp];
    var rd = st_d[sp];
    var tp = st_t[sp];
    var dist = st_r[sp];
    for (var bounce: i32 = st_b[sp]; bounce < max_bounces; bounce += 1) {
      if (maxc(tp) < 1e-4) { break; }
      let hit = trace_closest(ro, rd);
      if (lamp_seen_along(ro, rd, select(1e30, hit.t, hit.inst >= 0))) {
        sum += tp * U.lamp_emit_pad.xyz;
        break;
      }
      if (hit.inst < 0) { sum += tp * sky_with_sun(rd); break; }
      dist += hit.t;
      let sf = eval_surface(ro, rd, hit);
      if (sf.mat == MAT_EMISSIVE) { sum += tp * sf.emission; break; }
      let fn_out = face_forward(sf, rd);
      if (sf.mat == MAT_LAMBERTIAN) {
        sum += tp * diffuse_hit_smooth(sf, fn_out.ng, fn_out.ns, dist, rng);
        break;
      }
      if (sf.mat == MAT_DIELECTRIC) {
        if (dot(rd, sf.ng) > 0.0) {
          let sh = load_shape(s_i32(U.off2.x + u32(hit.inst)));
          tp *= transmission_factor(sh, hit.t);
        }
        let g = glass_split(rd, sf.ns, sf.param);
        let eps = offset_eps(sf.p);
        if (splits > 0 && g.F < 1.0 && sp < 4) {
          splits -= 1;
          st_o[sp] = sf.p + g.refr_nudge * eps;
          st_d[sp] = g.refr;
          st_t[sp] = tp * (1.0 - g.F);
          st_b[sp] = bounce + 1;
          st_r[sp] = dist;
          sp += 1;
          tp *= g.F;
          rd = g.refl;
          ro = sf.p + g.refl_nudge * eps;
        } else if (g.F >= 1.0 || randf(rng) < g.F) {
          rd = g.refl;
          ro = sf.p + g.refl_nudge * eps;
        } else {
          rd = g.refr;
          ro = sf.p + g.refr_nudge * eps;
        }
      } else {
        let od = metal_ray(hit, sf, rd, fn_out.ns, &tp, rng);
        if (dot(od, fn_out.ng) <= 0.0) { break; }
        ro = sf.p + fn_out.ng * offset_eps(sf.p);
        rd = od;
      }
    }
  }
  return sum;
}

// The specular paths (a coat's reflections, metal, glass) are all traced at one call site of specular_radiance,
// at the end, and the direct light's shadow rays at one call site too (see ShadowRays): GPU compilers inline each
// call, with its ray traversals, and with a call site per case this shader took the browser's GPU driver minutes to
// compile (on the first visit, uncached), long enough for the browser to give up on it.
@compute @workgroup_size(128)
fn pt_shade(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = i32(gid.x);
  let w = U.dims.x;
  let h = U.dims.y;
  if (i >= w * h) { return; }
  let px = i % w;
  let py = i / w;
  let mtype = g_ld_i32(g_mat_off(), i);
  if (mtype < 0) { st_shade(i, vec3<f32>(0.0), vec3<f32>(0.0)); return; }
  let gi = U.pingpong.x;
  let inst0 = g_ld_i32(g_inst_off(gi), i);
  let sh0 = load_shape(s_i32(U.off2.x + u32(inst0)));
  let pos = g_ld4(g_pos_off(gi), i).xyz;
  let n0 = g_ld4(g_norm_off(gi), i).xyz;
  let frame_idx = U.frame_flags.x;
  var rng = rand_init(555123 + frame_idx * 12997, py * w + px);

  if (mtype == MAT_EMISSIVE) {
    let emit = select(sh0.emission, g_ld4(g_albedo_off(), i).xyz, sh0.single_sided_emission != 0);
    st_shade(i, vec3<f32>(0.0), emit);
    return;
  }

  // the specular paths traced at the end: jobs of job_kind
  const JOB_COAT: i32 = 1;    // a coat's fuzzy reflections (jobs: its samples)
  const JOB_PANE: i32 = 2;    // the reflection in a thin pane in front of a diffuse surface
  const JOB_GLASS: i32 = 3;   // glass: its reflection and refraction, for each sample
  const JOB_METAL: i32 = 4;   // metal: a sample each
  var jobs: i32 = 0;
  var job_kind: i32 = 0;
  var spec_div: f32 = 1.0;
  var diffuse = vec3<f32>(0.0);
  var coat: f32 = 0.0;
  var pos_off = pos;
  var coat_refl = vec3<f32>(0.0);
  var coat_o1: u32 = 0u;
  var coat_o2: u32 = 0u;
  var coat_fuzz: f32 = 0.0;
  var coat_depth: f32 = 0.0;
  var coat_ns: i32 = 1;
  var pane_o = vec3<f32>(0.0);
  var pane_d = vec3<f32>(0.0);
  var pane_t: f32 = 0.0;
  let eye = U.cam_eye_d.xyz;
  let rd0 = safe_normalize(pos - eye);
  let eps0 = offset_eps(pos);
  let dist0 = length(pos - eye);

  if (mtype == MAT_LAMBERTIAN) {
    let ng0 = geometric_normal(i, n0);
    pos_off = pos + ng0 * offset_eps(pos);
    var rxy = vec2<i32>(0, 0);
    let has_hist = frame_idx > 0 && reproject(inst0, pos, n0, &rxy);
    let spp = select(4, 1, has_hist);

    let res_slot = 1 + (1 - U.pingpong.w);
    let r = load_res(res_slot, i);
    let emitters = tri_lights_sampled();
    let has_lamp = U.sun_dir_lampon.w > 0.5;
    var res_c = vec3<f32>(0.0);
    var res_dir = vec3<f32>(0.0);
    var res_dist: f32 = 0.0;
    if (r.W > 0.0 && (has_lamp || (emitters && r.light >= 0))) {
      res_c = light_sample_f(r.light, r.light_u, r.light_v, pos_off, n0, &res_dir, &res_dist) * r.W;
    }
    let res_shadow = select(res_dist * 0.999, res_dist, has_lamp);
    var rays = shadow_rays_none();
    if (U.sky_horizon_sunon.w > 0.5) {
      let pn = pixel_noise(px, py, frame_idx, 0);
      let sd = cone_dir(pn.x, pn.y, U.sun_dir_lampon.xyz, U.sky_ground_suncos.w);
      let cos_s = dot(n0, sd);
      let cs = select(vec3<f32>(0.0), U.sun_rad_lamparea.xyz * cos_s, cos_s > 0.0);
      let ws = luminance(cs);
      let we = luminance(res_c);
      if (emitters && we > 0.0) {
        let wn = white_noise(px, py, frame_idx, 21);
        if (wn.x * (ws + we) < ws) {
          shadow_rays_add(&rays, sd, 1e30, cs * ((ws + we) / ws));
        } else {
          shadow_rays_add(&rays, res_dir, res_shadow, res_c * ((ws + we) / we));
        }
      } else {
        if (ws > 0.0) { shadow_rays_add(&rays, sd, 1e30, cs); }
        if (we > 0.0) { shadow_rays_add(&rays, res_dir, res_shadow, res_c); }
      }
    } else if (luminance(res_c) > 0.0) {
      shadow_rays_add(&rays, res_dir, res_shadow, res_c);
    }
    let direct = shadowed_sum(pos_off, rays);

    var gi_sum = vec3<f32>(0.0);
    let clamp_ind = U.grade.w;
    for (var k: i32 = 0; k < spp; k += 1) {
      let pn = pixel_noise(px, py, frame_idx, 1 + 2 * k);
      var ro = pos_off;
      var rd = cosine_hemisphere(pn.x, pn.y, n0);
      if (dot(rd, ng0) <= 0.0) { continue; }
      var gi_c = vec3<f32>(0.0);
      var tp = vec3<f32>(1.0);
      for (var bounce: i32 = 0; bounce < 5; bounce += 1) {
        let hit = trace_closest(ro, rd);
        if (hit.inst < 0) { gi_c += tp * sky_radiance(rd); break; }
        let sf = eval_surface(ro, rd, hit);
        if (sf.mat == MAT_EMISSIVE) {
          if (bounce > 0 || (!has_lamp && !(emitters && hit.prim >= 0))) { gi_c += tp * sf.emission; }
          break;
        }
        let fn_out = face_forward(sf, rd);
        if (sf.mat == MAT_LAMBERTIAN) {
          gi_c += tp * diffuse_hit(sf, fn_out.ng, fn_out.ns, &rng);
          break;
        } else if (sf.mat == MAT_DIELECTRIC) {
          if (dot(rd, sf.ng) > 0.0) {
            let sh = load_shape(s_i32(U.off2.x + u32(hit.inst)));
            tp *= transmission_factor(sh, hit.t);
          }
          var nudge = vec3<f32>(0.0);
          rd = refract_or_reflect(&rng, rd, sf.ns, sf.param, &nudge);
          ro = sf.p + nudge * offset_eps(sf.p);
        } else {
          let od = metal_ray(hit, sf, rd, fn_out.ns, &tp, &rng);
          if (dot(od, fn_out.ng) <= 0.0) { break; }
          ro = sf.p + fn_out.ng * offset_eps(sf.p);
          rd = od;
        }
      }
      let lg = luminance(gi_c);
      if (clamp_ind > 0.0 && lg > clamp_ind) { gi_c *= (clamp_ind / lg); }
      gi_sum += gi_c;
    }

    coat = g_ld_f32(g_coat_off(), i);
    diffuse = (direct + gi_sum / f32(spp)) * (1.0 - coat);
    if (coat > 1e-4 && sh0.coat > 0.0) {
      coat_refl = rd0 - n0 * (2.0 * dot(rd0, n0));
      coat_ns = max(U.trace_params.w, 1);
      coat_o1 = rand_pcg(u32(i) * 2u + 0x9e3779b9u);
      coat_o2 = rand_pcg(u32(i) * 2u + 1u);
      coat_fuzz = surface_fuzz(i, sh0.coat_fuzz);
      coat_depth = g_ld_f32(g_depth_off(), i);
      job_kind = JOB_COAT;
      jobs = coat_ns;
      spec_div = f32(coat_ns);
    } else if (coat > 1e-4) {
      let rd = camera_ray_cur(f32(px) + U.jitter_proj.x, f32(py) + U.jitter_proj.y);
      let hp = trace_closest(eye, rd);
      if (hp.inst >= 0) {
        let pane = eval_surface(eye, rd, hp);
        if (thin_pane(pane)) {
          let front = select(-pane.ns, pane.ns, dot(rd, pane.ns) < 0.0);
          pane_d = rd - front * (2.0 * dot(rd, front));
          pane_o = pane.p + front * offset_eps(pane.p);
          pane_t = hp.t;
          job_kind = JOB_PANE;
          jobs = 1;
        }
      }
    }
  } else {
    // metal and glass
    let spp = select(1, 2, mtype == MAT_DIELECTRIC);
    job_kind = select(JOB_METAL, JOB_GLASS, mtype == MAT_DIELECTRIC);
    jobs = select(spp, 2 * spp, mtype == MAT_DIELECTRIC);
    spec_div = f32(spp);
  }

  var spec = vec3<f32>(0.0);
  for (var k: i32 = 0; k < jobs; k += 1) {
    var ro = vec3<f32>(0.0);
    var rd = vec3<f32>(0.0);
    var tp = vec3<f32>(0.0);
    var dist = dist0;
    var splits: i32 = 1;
    var go = true;
    if (job_kind == JOB_COAT) {
      let u12 = r2_sample(u32(frame_idx) * u32(coat_ns) + u32(k), coat_o1, coat_o2);
      let z = 1.0 - 2.0 * u12.x;
      let rr = sqrt(max(0.0, 1.0 - z * z));
      let phi = 2.0 * PT_PI * u12.y;
      var od = safe_normalize(coat_refl + vec3<f32>(rr * cos(phi), rr * sin(phi), z) * coat_fuzz);
      if (dot(od, n0) <= 0.0) { od = coat_refl; }
      ro = pos_off; rd = od; tp = vec3<f32>(coat); dist = coat_depth;
    } else if (job_kind == JOB_PANE) {
      ro = pane_o; rd = pane_d; tp = vec3<f32>(coat); dist = pane_t;
    } else if (job_kind == JOB_GLASS) {
      let g = glass_split(rd0, n0, sh0.param);
      if (k % 2 == 0) {
        ro = pos + g.refl_nudge * eps0; rd = g.refl; tp = vec3<f32>(g.F); splits = 0;
      } else {
        go = g.F < 1.0;
        ro = pos + g.refr_nudge * eps0; rd = g.refr; tp = vec3<f32>(1.0 - g.F);
      }
    } else {
      let alb4 = g_ld4(g_albedo_off(), i);
      var weight = alb4.xyz;
      var od: vec3<f32>;
      if (sh0.roughness >= 0.0) {
        let axis = select(vec3<f32>(0.0), unpack_axis(alb4.w), sh0.anisotropy > 0.0);
        od = sample_ggx(sh0, rd0, n0, axis, g_ld4(g_pos_off(gi), i).w, &weight, &rng);
      } else {
        let refl = rd0 - n0 * (2.0 * dot(rd0, n0));
        od = safe_normalize(refl + random_unit_vec(&rng) * sh0.param);
      }
      go = dot(od, n0) > 0.0;
      ro = pos + geometric_normal(i, n0) * eps0; rd = od; tp = weight;
    }
    if (go) { spec += specular_radiance(ro, rd, tp, dist, &rng, splits); }
  }
  st_shade(i, diffuse, spec / spec_div);
}
