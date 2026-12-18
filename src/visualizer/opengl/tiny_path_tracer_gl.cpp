// Interactive TinyPathTracer adapter. All graphics access stays here.
#ifdef __APPLE__
#include "../metal/tiny_path_tracer_gl.cpp"
#else
#include "tiny_gl_instancing_renderer.h"
#include "tiny_opengl_include.h"
#include "../cuda/tiny_path_tracer_interop.h"

#include <cstdio>
#include <stdexcept>

namespace {
using tds::CudaDriver;
// CU_GRAPHICS_REGISTER_FLAGS_READ_ONLY, _WRITE_DISCARD
const unsigned kRegisterReadOnly = 1;
const unsigned kRegisterWriteDiscard = 2;

GLuint compile_shader(GLenum type, const char* source) {
  GLuint shader = glCreateShader(type);
  glShaderSource(shader, 1, &source, nullptr);
  glCompileShader(shader);
  GLint ok = 0;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[2048] = {0};
    glGetShaderInfoLog(shader, sizeof(log) - 1, nullptr, log);
    glDeleteShader(shader);
    throw std::runtime_error(std::string("OpenGL shader: ") + log);
  }
  return shader;
}

const char* kVertexShader = R"(#version 330 core
out vec2 uv;
void main() {
  vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
  uv = p * 0.5 + 0.5;
  gl_Position = vec4(p, 0.0, 1.0);
}
)";

const char* kFragmentShader = R"(#version 330 core
in vec2 uv;
uniform sampler2D u_color;
uniform sampler2D u_depth;
out vec4 frag_color;
void main() {
  frag_color = texture(u_color, uv);
  if (frag_color.a < 0.5) discard;  // (tiled rendering: in no tile, what is there shows)
  gl_FragDepth = texture(u_depth, uv).r;
}
)";

struct TinyGLPathTracerInterop final : TinyPathTracerInterop {
  unsigned vbo{0};
  CudaDriver::CUgraphicsResource vbo_resource{nullptr};
  GLuint pbo[2]{0, 0};
  CudaDriver::CUgraphicsResource pbo_resource[2]{nullptr, nullptr};
  GLuint tex[2]{0, 0};
  GLuint program{0}, vao{0};
  int present_w{0}, present_h{0};

  ~TinyGLPathTracerInterop() override { release_gl(); }

  void read_indices(unsigned buffer, std::vector<int>& indices) override {
    GLint previous = 0;
    glGetIntegerv(GL_COPY_READ_BUFFER_BINDING, &previous);
    glBindBuffer(GL_COPY_READ_BUFFER, buffer);
    glGetBufferSubData(GL_COPY_READ_BUFFER, 0, GLsizeiptr(indices.size()) * 4, indices.data());
    glBindBuffer(GL_COPY_READ_BUFFER, GLuint(previous));
  }

  void texture_size(unsigned texture, int& width, int& height) override {
    width = height = 0;
    if (!glIsTexture(texture)) return;
    GLint previous = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous);
    glBindTexture(GL_TEXTURE_2D, texture);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &width);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &height);
    glBindTexture(GL_TEXTURE_2D, GLuint(previous));
  }

  void copy_textures(const TinyPathTracerScene& sc, const std::vector<PtTexture>& tex_table,
                     const std::vector<size_t>& read, CUdeviceptr destination) override {
    GLint previous_texture = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
    std::vector<size_t> through_host;
    if (driver->cuGraphicsGLRegisterImage && driver->cuGraphicsSubResourceGetMappedArray && driver->cuMemcpy2DAsync) {
      driver->make_current();
      std::vector<CudaDriver::CUgraphicsResource> resources;
      std::vector<size_t> mapped;  // their textures
      for (size_t i : read) {
        CudaDriver::CUgraphicsResource r = nullptr;
        if (driver->cuGraphicsGLRegisterImage(&r, sc.textures[i].texture_id, GL_TEXTURE_2D, kRegisterReadOnly) == 0 &&
            r) {
          resources.push_back(r);
          mapped.push_back(i);
        } else {
          through_host.push_back(i);
        }
      }
      if (!resources.empty()) {
        const bool ok = driver->cuGraphicsMapResources(unsigned(resources.size()), resources.data(), stream) == 0;
        for (size_t k = 0; k < mapped.size(); ++k) {
          const PtTexture& t = tex_table[mapped[k]];
          CudaDriver::CUarray array = nullptr;
          bool copied = ok && driver->cuGraphicsSubResourceGetMappedArray(&array, resources[k], 0, 0) == 0;
          if (copied) {
            CudaDriver::CUDA_MEMCPY2D c{};
            c.srcMemoryType = 3;  // array
            c.srcArray = array;
            c.dstMemoryType = 2;  // device
            c.dstDevice = destination + CUdeviceptr(size_t(t.offset) * 4);
            c.dstPitch = size_t(t.width) * 4;
            c.WidthInBytes = size_t(t.width) * 4;
            c.Height = size_t(t.height);
            copied = driver->cuMemcpy2DAsync(&c, stream) == 0;
          }
          if (!copied) through_host.push_back(mapped[k]);
        }
        if (ok) driver->cuGraphicsUnmapResources(unsigned(resources.size()), resources.data(), stream);
        for (CudaDriver::CUgraphicsResource r : resources) driver->cuGraphicsUnregisterResource(r);
      }
    } else {
      through_host = read;
    }
    if (!through_host.empty()) {
      GLint previous_pack_buffer = 0, previous_pack_alignment = 4;
      glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &previous_pack_buffer);
      glGetIntegerv(GL_PACK_ALIGNMENT, &previous_pack_alignment);
      glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
      glPixelStorei(GL_PACK_ALIGNMENT, 4);
      std::vector<unsigned> pixels;
      for (size_t i : through_host) {
        const PtTexture& t = tex_table[i];
        pixels.resize(size_t(t.width) * t.height);
        glBindTexture(GL_TEXTURE_2D, sc.textures[i].texture_id);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        driver->make_current();
        driver->check(driver->cuMemcpyHtoDAsync(destination + CUdeviceptr(size_t(t.offset) * 4), pixels.data(),
                                                pixels.size() * 4, stream),
                      "cuMemcpyHtoD(texture)");
      }
      glBindBuffer(GL_PIXEL_PACK_BUFFER, GLuint(previous_pack_buffer));
      glPixelStorei(GL_PACK_ALIGNMENT, previous_pack_alignment);
    }
    glBindTexture(GL_TEXTURE_2D, GLuint(previous_texture));

  }

  void release_gl() {
    if (driver) {
      driver->make_current();
      if (vbo_resource) driver->cuGraphicsUnregisterResource(vbo_resource);
      for (auto& r : pbo_resource)
        if (r) driver->cuGraphicsUnregisterResource(r);
    }
    vbo_resource = nullptr;
    pbo_resource[0] = pbo_resource[1] = nullptr;
    vbo = 0;
    if (pbo[0]) glDeleteBuffers(2, pbo);
    if (tex[0]) glDeleteTextures(2, tex);
    if (program) glDeleteProgram(program);
    if (vao) glDeleteVertexArrays(1, &vao);
    pbo[0] = pbo[1] = tex[0] = tex[1] = program = vao = 0;
    present_w = present_h = 0;
  }

  void map_vertices(unsigned buffer, CUdeviceptr& base, size_t& size) override {
    if (!driver->cuGraphicsGLRegisterBuffer) throw std::runtime_error("the CUDA driver has no OpenGL interop");
    driver->make_current();
    if (buffer != vbo || !vbo_resource) {
      if (vbo_resource) driver->cuGraphicsUnregisterResource(vbo_resource);
      vbo_resource = nullptr;
      driver->check(driver->cuGraphicsGLRegisterBuffer(&vbo_resource, buffer, kRegisterReadOnly),
                    "cuGraphicsGLRegisterBuffer(vertex buffer)");
      vbo = buffer;
    }
    driver->check(driver->cuGraphicsMapResources(1, &vbo_resource, stream), "cuGraphicsMapResources");
    const auto r = driver->cuGraphicsResourceGetMappedPointer(&base, &size, vbo_resource);
    if (r != 0) {
      driver->cuGraphicsUnmapResources(1, &vbo_resource, stream);
      driver->check(r, "cuGraphicsResourceGetMappedPointer");
    }
  }
  void unmap_vertices() override {
    driver->make_current();
    if (vbo_resource) driver->cuGraphicsUnmapResources(1, &vbo_resource, stream);
  }

  void ensure_present(int width, int height) {
    if (!program) {
      GLuint vs = compile_shader(GL_VERTEX_SHADER, kVertexShader);
      GLuint fs = compile_shader(GL_FRAGMENT_SHADER, kFragmentShader);
      program = glCreateProgram();
      glAttachShader(program, vs);
      glAttachShader(program, fs);
      glLinkProgram(program);
      glDeleteShader(vs);
      glDeleteShader(fs);
      GLint ok = 0;
      glGetProgramiv(program, GL_LINK_STATUS, &ok);
      if (!ok) throw std::runtime_error("OpenGL: the path tracer's program does not link");
      GLint previous = 0;
      glGetIntegerv(GL_CURRENT_PROGRAM, &previous);
      glUseProgram(program);
      glUniform1i(glGetUniformLocation(program, "u_color"), 0);
      glUniform1i(glGetUniformLocation(program, "u_depth"), 1);
      glUseProgram(GLuint(previous));
      glGenVertexArrays(1, &vao);
    }
    if (width == present_w && height == present_h) return;
    for (auto& r : pbo_resource) {
      if (r) driver->cuGraphicsUnregisterResource(r);
      r = nullptr;
    }
    if (pbo[0]) glDeleteBuffers(2, pbo);
    if (tex[0]) glDeleteTextures(2, tex);
    GLint previous_unpack = 0, previous_texture = 0;
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &previous_unpack);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
    glGenBuffers(2, pbo);
    glGenTextures(2, tex);
    for (int k = 0; k < 2; ++k) {
      glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pbo[k]);
      glBufferData(GL_PIXEL_UNPACK_BUFFER, GLsizeiptr(width) * height * 4, nullptr, GL_STREAM_DRAW);
      glBindTexture(GL_TEXTURE_2D, tex[k]);
      if (k == 0) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
      } else {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, width, height, 0, GL_RED, GL_FLOAT, nullptr);
      }
      const GLint filter = k == 0 ? GL_LINEAR : GL_NEAREST;
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, GLuint(previous_unpack));
    glBindTexture(GL_TEXTURE_2D, GLuint(previous_texture));
    for (int k = 0; k < 2; ++k) {
      driver->check(driver->cuGraphicsGLRegisterBuffer(&pbo_resource[k], pbo[k], kRegisterWriteDiscard),
                    "cuGraphicsGLRegisterBuffer(pixel buffer)");
    }
    present_w = width;
    present_h = height;
  }

  // the frame into the pixel buffers, then over the viewport, depth-tested
  // (LEQUAL) so that lines drawn before render_scene() stay in front of what
  // they are in front of
  void present(int out_w, int out_h, const Composite& composite) override {
    driver->make_current();
    ensure_present(out_w, out_h);
    driver->check(driver->cuGraphicsMapResources(2, pbo_resource, stream), "cuGraphicsMapResources(pixels)");
    CUdeviceptr ptr[2] = {0, 0};
    size_t size[2] = {0, 0};
    CudaDriver::CUresult r = 0;
    for (int k = 0; k < 2 && r == 0; ++k) r = driver->cuGraphicsResourceGetMappedPointer(&ptr[k], &size[k], pbo_resource[k]);
    if (r == 0) {
      try {
        composite(reinterpret_cast<unsigned*>(static_cast<uintptr_t>(ptr[0])),
                  reinterpret_cast<float*>(static_cast<uintptr_t>(ptr[1])));
      } catch (...) {
        driver->cuGraphicsUnmapResources(2, pbo_resource, stream);
        throw;
      }
    }
    driver->cuGraphicsUnmapResources(2, pbo_resource, stream);
    driver->check(r, "cuGraphicsResourceGetMappedPointer(pixels)");

    GLint prev_program = 0, prev_vao = 0, prev_active = 0, prev_tex0 = 0, prev_tex1 = 0, prev_unpack = 0;
    GLint prev_depth_func = 0, prev_unpack_alignment = 4;
    GLboolean prev_depth_mask = GL_TRUE;
    glGetIntegerv(GL_CURRENT_PROGRAM, &prev_program);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &prev_vao);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &prev_active);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &prev_unpack);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &prev_unpack_alignment);
    glGetIntegerv(GL_DEPTH_FUNC, &prev_depth_func);
    glGetBooleanv(GL_DEPTH_WRITEMASK, &prev_depth_mask);
    const GLboolean depth_test = glIsEnabled(GL_DEPTH_TEST);
    const GLboolean blend = glIsEnabled(GL_BLEND);
    const GLboolean cull = glIsEnabled(GL_CULL_FACE);
    glActiveTexture(GL_TEXTURE1);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &prev_tex1);
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &prev_tex0);

    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    for (int k = 0; k < 2; ++k) {
      glActiveTexture(GL_TEXTURE0 + k);
      glBindTexture(GL_TEXTURE_2D, tex[k]);
      glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pbo[k]);
      if (k == 0) {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, out_w, out_h, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
      } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, out_w, out_h, GL_RED, GL_FLOAT, nullptr);
      }
    }
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glUseProgram(program);
    glBindVertexArray(vao);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindVertexArray(GLuint(prev_vao));
    glUseProgram(GLuint(prev_program));
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, GLuint(prev_tex1));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, GLuint(prev_tex0));
    glActiveTexture(GLenum(prev_active));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, GLuint(prev_unpack));
    glPixelStorei(GL_UNPACK_ALIGNMENT, prev_unpack_alignment);
    glDepthFunc(GLenum(prev_depth_func));
    glDepthMask(prev_depth_mask);
    if (!depth_test) glDisable(GL_DEPTH_TEST);
    if (blend) glEnable(GL_BLEND);
    if (cull) glEnable(GL_CULL_FACE);
  }

  void read_pixels(std::vector<unsigned char>& bottom_up) override {
    GLint previous = 0;
    glGetIntegerv(GL_COPY_READ_BUFFER_BINDING, &previous);
    glBindBuffer(GL_COPY_READ_BUFFER, pbo[0]);
    glGetBufferSubData(GL_COPY_READ_BUFFER, 0, GLsizeiptr(bottom_up.size()), bottom_up.data());
    glBindBuffer(GL_COPY_READ_BUFFER, GLuint(previous));
  }
};
}  // namespace

bool TinyPathTracer::render(TinyGLInstancingRenderer& renderer) {
  return render_tiled(renderer, {});
}

bool TinyPathTracer::render_tiled(TinyGLInstancingRenderer& renderer, const std::vector<TinyViewportTile>& tiles) {
  if (!interop_) interop_.reset(new TinyGLPathTracerInterop);
  TinyPathTracerScene scene;
  renderer.get_path_tracer_scene(scene);
  GLint viewport[4];
  glGetIntegerv(GL_VIEWPORT, viewport);
  if (render_frame(scene, viewport, &tiles)) return true;
  fprintf(stderr, "TinyPathTracer: %s\nTinyPathTracer: rasterizing instead.\n", last_error().c_str());
  return false;
}
#endif  // !__APPLE__
