// Fullscreen triangle presenter for TinyPathTracer WebGPU.
// Reads packed RGBA8 pixels from out_buf (top-row-first) and presents to canvas.

struct PresentUniforms {
  ow: u32,
  oh: u32,
  rgba_offset: u32,
  _pad: u32,
};

@group(0) @binding(0) var<uniform> PU: PresentUniforms;
@group(0) @binding(1) var<storage, read> out_buf: array<u32>;

struct VsOut {
  @builtin(position) pos: vec4<f32>,
  @location(0) uv: vec2<f32>,
};

@vertex
fn vs_present(@builtin(vertex_index) vid: u32) -> VsOut {
  var p = array<vec2<f32>, 3>(
    vec2<f32>(-1.0, -1.0),
    vec2<f32>( 3.0, -1.0),
    vec2<f32>(-1.0,  3.0)
  );
  let xy = p[vid];
  var out: VsOut;
  out.pos = vec4<f32>(xy, 0.0, 1.0);
  // Map NDC (-1,-1) bottom-left .. (1,1) top-right to UV (0,0) top-left .. (1,1) bottom-right
  out.uv = vec2<f32>(xy.x * 0.5 + 0.5, 0.5 - xy.y * 0.5);
  return out;
}

@fragment
fn fs_present(in: VsOut) -> @location(0) vec4<f32> {
  let px = min(u32(max(in.uv.x, 0.0) * f32(PU.ow)), PU.ow - 1u);
  let py = min(u32(max(in.uv.y, 0.0) * f32(PU.oh)), PU.oh - 1u);
  let packed = out_buf[PU.rgba_offset + py * PU.ow + px];
  let r = f32(packed & 255u) * (1.0 / 255.0);
  let g = f32((packed >> 8u) & 255u) * (1.0 / 255.0);
  let b = f32((packed >> 16u) & 255u) * (1.0 / 255.0);
  return vec4<f32>(r, g, b, 1.0);
}
