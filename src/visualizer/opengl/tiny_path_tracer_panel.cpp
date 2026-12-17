#include "tiny_path_tracer_panel.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <set>

#include "imgui.h"
#include "opengl3/imgui_impl_opengl3.h"
#include "tiny_common_callbacks.h"
#include "tiny_gl_instancing_renderer.h"
#include "tiny_opengl3_app.h"
#include "tiny_path_tracer.h"
#include "tiny_window_interface.h"

// Open Sans (tiny_open_sans.cpp), the panel's font
extern unsigned char OpenSansData[];
extern const int OpenSansDataSize;

struct TinyPathTracerPanel::State {
  TinyOpenGL3App* app{nullptr};
  ImGuiContext* context{nullptr};
  bool alive{true};  // false once the panel is gone: its callbacks only forward
  bool visible{false};
  int toggle_key{'h'};
  float font_scale{2.f};    // the text: 13 pixels times this
  float built_scale{0.f};   // the font atlas's and the style's, now
  float edit_scale{2.f};    // the text size slider's, until it is let go
  bool reposition{false};   // to the window's top right (its size changed)
  bool device_ready{false};  // ImGui's OpenGL objects (made at its first frame)
  bool gl_ready{false};
  std::string status, help, choices_title;
  std::vector<std::string> choices;
  int choice_current{-1}, chosen{-1};
  // the mouse buttons pressed since the last frame (ImGui sees a click
  // pressed and released between two frames), and the ones whose press went
  // to the wrapped callbacks (their moves and release go there too)
  bool down[5]{}, pressed[5]{};
  std::set<int> forwarded;
  std::function<void(int, int)> key;
  std::function<void(float, float)> move;
  std::function<void(int, int, float, float)> button;
  std::function<void(float, float)> wheel;
  std::chrono::steady_clock::time_point last{};
  bool have_last{false};
  float frame_ms[240]{};
  int frame_k{0};
  int other_gpu{-1};  // the second GPU, while it is off

  // ImGui's context made current for a scope, the one before restored
  struct Use {
    ImGuiContext* before;
    explicit Use(ImGuiContext* c) : before(ImGui::GetCurrentContext()) { ImGui::SetCurrentContext(c); }
    ~Use() { ImGui::SetCurrentContext(before); }
  };
  bool captures_mouse() const { return visible && context && ImGui::GetCurrentContext() == context && ImGui::GetIO().WantCaptureMouse; }
};

namespace {

// a window callback as a std::function: the Python bridges' (set_*_callback2) or a function pointer
std::function<void(int, int)> current_key(TinyWindowInterface* w) {
  TinyKeyboardCallback f = w->get_keyboard_callback();
  if (f == TinyWindowInterface::bridge_keyboard_callback) return TinyWindowInterface::s_keyboard_callback;
  if (f) return f;
  return {};
}
std::function<void(float, float)> current_move(TinyWindowInterface* w) {
  TinyMouseMoveCallback f = w->get_mouse_move_callback();
  if (f == TinyWindowInterface::bridge_mouse_move_callback) return TinyWindowInterface::s_mouse_move_callback;
  if (f) return f;
  return {};
}
std::function<void(int, int, float, float)> current_button(TinyWindowInterface* w) {
  TinyMouseButtonCallback f = w->get_mouse_button_callback();
  if (f == TinyWindowInterface::bridge_mouse_button_callback) return TinyWindowInterface::s_mouse_button_callback;
  if (f) return f;
  return {};
}
std::function<void(float, float)> current_wheel(TinyWindowInterface* w) {
  TinyWheelCallback f = w->get_wheel_callback();
  if (f == TinyWindowInterface::bridge_wheel_callback) return TinyWindowInterface::s_wheel_callback;
  if (f) return f;
  return {};
}

const char* const kViews[TINY_PT_VIEW_COUNT] = {
    "image", "albedo", "normals", "depth", "diffuse light (denoised)", "reflections (denoised)",
    "noisy (before denoiser, TAA)", "denoiser history", "denoiser noise estimate", "materials", "clear coats"};

void tip(const char* text) {
  ImGui::SameLine();
  ImGui::TextDisabled("(?)");
  if (ImGui::IsItemHovered()) {
    ImGui::BeginTooltip();
    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.f);
    ImGui::TextUnformatted(text);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
  }
}

// the help page: "## title" lines head sections, "key\twhat" lines go in two columns
void help_page(const std::string& text) {
  // the keys' column: as wide as the widest key, up to 45 % of the page
  float key_width = 0.f;
  for (size_t at = 0; at < text.size();) {
    size_t end = text.find('\n', at);
    if (end == std::string::npos) end = text.size();
    const size_t tab = text.find('\t', at);
    if (tab < end) key_width = std::max(key_width, ImGui::CalcTextSize(text.c_str() + at, text.c_str() + tab).x);
    at = end + 1;
  }
  key_width = std::min(key_width + ImGui::GetFontSize() * 1.5f, 0.45f * ImGui::GetContentRegionAvail().x);
  bool columns = false;
  size_t at = 0;
  while (at <= text.size()) {
    size_t end = text.find('\n', at);
    if (end == std::string::npos) end = text.size();
    const std::string line = text.substr(at, end - at);
    at = end + 1;
    const size_t tab = line.find('\t');
    if (tab != std::string::npos) {
      if (!columns) {
        ImGui::Columns(2, nullptr, false);
        ImGui::SetColumnWidth(0, key_width);
        columns = true;
      }
      ImGui::TextColored(ImVec4(1.f, 0.85f, 0.4f, 1.f), "%s", line.substr(0, tab).c_str());
      ImGui::NextColumn();
      ImGui::TextWrapped("%s", line.substr(tab + 1).c_str());
      ImGui::NextColumn();
      continue;
    }
    if (columns) {
      ImGui::Columns(1);
      columns = false;
    }
    if (line.rfind("## ", 0) == 0) {
      ImGui::Spacing();
      ImGui::TextColored(ImVec4(0.55f, 0.8f, 1.f, 1.f), "%s", line.substr(3).c_str());
      ImGui::Separator();
    } else if (line.empty()) {
      ImGui::Spacing();
    } else {
      ImGui::TextWrapped("%s", line.c_str());
    }
  }
  if (columns) ImGui::Columns(1);
}

void choices_page(TinyPathTracerPanel::State& st) {
  for (int k = 0; k < int(st.choices.size()); ++k) {
    if (ImGui::Selectable(st.choices[k].c_str(), k == st.choice_current)) st.chosen = k;
  }
}

void settings_page(TinyPathTracerPanel::State& st, TinyGLInstancingRenderer& renderer, float frame_ms);
void text_size(TinyPathTracerPanel::State& st);

// the window and its pages
void panel(TinyPathTracerPanel::State& st, TinyGLInstancingRenderer& renderer, float frame_ms) {
  const ImVec2 display = ImGui::GetIO().DisplaySize;
  const float width = std::min(360.f * st.font_scale, std::max(display.x - 20.f, 100.f));
  ImGui::SetNextWindowPos(ImVec2(std::max(display.x - width - 10.f, 0.f), 10.f),
                          st.reposition ? ImGuiCond_Always : ImGuiCond_FirstUseEver);
  st.reposition = false;
  // as tall as its page, up to the window's height (then it scrolls)
  ImGui::SetNextWindowSizeConstraints(ImVec2(width, 0.f), ImVec2(width, std::max(display.y - 20.f, 100.f)));
  ImGui::SetNextWindowBgAlpha(0.85f);
  char title[64];
  std::snprintf(title, sizeof(title), "Path tracer  (%c: hide)###tiny_path_tracer_panel",
                st.toggle_key > 0 && st.toggle_key < 128 ? char(std::toupper(st.toggle_key)) : ' ');
  if (!ImGui::Begin(title, &st.visible, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::End();
    return;
  }
  if (!st.status.empty()) ImGui::TextWrapped("%s", st.status.c_str());
  if (ImGui::BeginTabBar("##pages")) {
    if (ImGui::BeginTabItem("settings")) {
      text_size(st);
      settings_page(st, renderer, frame_ms);
      ImGui::EndTabItem();
    }
    if (!st.choices.empty() && ImGui::BeginTabItem(st.choices_title.empty() ? "choices" : st.choices_title.c_str())) {
      choices_page(st);
      ImGui::EndTabItem();
    }
    if (!st.help.empty() && ImGui::BeginTabItem("help")) {
      help_page(st.help);
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
  }
  ImGui::End();
}

// the settings and statistics
void settings_page(TinyPathTracerPanel::State& st, TinyGLInstancingRenderer& renderer, float frame_ms) {
  if (!renderer.path_tracer_enabled()) {
    ImGui::Text("%.1f FPS  (%.2f ms)", frame_ms > 0.f ? 1000.f / frame_ms : 0.f, frame_ms);
    ImGui::TextWrapped("Rasterizing: the path tracer is off.");
    const std::string& error = renderer.get_path_tracer().last_error();
    if (!error.empty()) ImGui::TextWrapped("%s", error.c_str());
    return;
  }
  ImGui::PushItemWidth(-ImGui::GetFontSize() * 11.f);
  TinyPathTracer& t = renderer.get_path_tracer();
  if (!t.last_error().empty()) ImGui::TextWrapped("error: %s", t.last_error().c_str());

  // statistics
  ImGui::Text("%.1f FPS  (%.2f ms)", frame_ms > 0.f ? 1000.f / frame_ms : 0.f, frame_ms);
  char overlay[32];
  std::snprintf(overlay, sizeof(overlay), "%.1f ms", frame_ms);
  // (up to twice the recent frame time: a slow frame, loading a scene, does not flatten the rest)
  ImGui::PlotLines("##frame times", st.frame_ms, 240, st.frame_k, overlay, 0.f, std::max(2.f * frame_ms, 1.f),
                   ImVec2(ImGui::GetContentRegionAvail().x, 40.f * st.font_scale));
  ImGui::Text("traced %dx%d -> shown %dx%d", t.trace_width(), t.trace_height(), t.width(), t.height());
  if (t.gpu_count() > 1) {
    ImGui::Text("2 GPUs: rows %.0f%% / %.0f%%", 100.f * t.split(), 100.f * (1.f - t.split()));
  } else {
    ImGui::Text("1 GPU");
  }
  const int still = t.still_frames(), averaged = t.averaged_frames();
  if (!t.converge) {
    ImGui::Text("averaging: off");
  } else if (averaged > 0) {
    ImGui::Text("still: averaging %d frames", averaged);
  } else if (still > 0) {
    ImGui::Text("still for %d frames: averaging after %.1f s", still, t.converge_after);
  } else {
    ImGui::Text("moving");
  }
  ImGui::Separator();

  if (ImGui::CollapsingHeader("image", ImGuiTreeNodeFlags_DefaultOpen)) {
    ImGui::SliderFloat("exposure", &t.exposure, 0.05f, 20.f, "%.2f", ImGuiSliderFlags_Logarithmic);
    const char* tonemaps[] = {"clamp", "ACES", "Reinhard"};
    ImGui::Combo("tonemap", &t.tonemap, tonemaps, 3);
    tip("Reinhard: c / (1 + max(c)), which keeps the colors' hue and saturation.");
    ImGui::SliderFloat("contrast", &t.contrast, 0.5f, 2.f, "%.2f");
    ImGui::SliderFloat("saturation", &t.saturation, 0.f, 2.f, "%.2f");
    tip("After the tonemapping, in sRGB.");
    ImGui::Combo("view", &t.view, kViews, TINY_PT_VIEW_COUNT);
    tip("The image, or one of the buffers behind it: the G-buffer's, the denoiser's.");
  }
  if (ImGui::CollapsingHeader("averaging while still", ImGuiTreeNodeFlags_DefaultOpen)) {
    ImGui::Checkbox("average the frames", &t.converge);
    tip("Once the camera, the scene and these settings have not changed for a while, the image shown is the "
         "mean of the frames since: it settles and stops changing. Anything that moves starts it over.");
    ImGui::SliderFloat("after (s)", &t.converge_after, 0.f, 5.f, "%.2f");
  }
  if (ImGui::CollapsingHeader("resolution and GPUs", ImGuiTreeNodeFlags_DefaultOpen)) {
    ImGui::SliderFloat("scale", &t.scale, 0.25f, 1.f, "%.2f");
    tip("The fraction of the window's resolution traced; below 1, the frames are upscaled over time "
         "(temporal upscaling).");
    bool two = t.second_device >= 0;
    if (ImGui::Checkbox("second GPU", &two)) {
      if (two) {
        t.second_device = st.other_gpu >= 0 ? st.other_gpu : (t.cuda_device() == 0 ? 1 : 0);
      } else {
        st.other_gpu = t.second_device;
        t.second_device = -1;
      }
    }
    tip("A second GPU traces the rows below the split, balanced by the GPUs' times.");
  }
  if (ImGui::CollapsingHeader("denoiser")) {
    ImGui::Checkbox("denoise", &t.denoise);
    ImGui::SliderInt("a-trous passes", &t.denoise_passes, 1, 6);
    tip("Each pass filters twice as wide as the last: 4 span 31 pixels.");
    ImGui::SliderFloat("history (frames)", &t.history_frames, 1.f, 100.f, "%.0f");
    tip("Frames of history of the diffuse light, at most: more is smoother and slower to follow changes.");
    ImGui::SliderFloat("reflections (frames)", &t.spec_history_frames, 1.f, 100.f, "%.0f");
    ImGui::SliderFloat("history clamp (sigma)", &t.history_clamp, 0.f, 16.f, "%.1f");
    ImGui::SliderInt("near moving (frames)", &t.moving_history, 0, 32);
    tip("Near an object that moves, the history is this short: its shadow follows it and does not linger. "
        "0: as anywhere else.");
    tip("The history is kept within this many standard deviations of the new frame's neighbourhood, and starts "
        "over where light changed: a shadow that moves away does not linger. 0: not clamped.");
    ImGui::SliderFloat("firefly clamp", &t.firefly_clamp, 0.f, 50.f, "%.1f", ImGuiSliderFlags_Logarithmic);
    tip("Bounce light brighter than this (as a white surface's radiance) is scaled down to it. 0: no clamp.");
  }
  if (ImGui::CollapsingHeader("anti-aliasing")) {
    ImGui::Checkbox("TAA", &t.taa);
    ImGui::SliderFloat("TAA blend", &t.taa_blend, 0.01f, 1.f, "%.3f", ImGuiSliderFlags_Logarithmic);
    tip("The share of a new frame in TAA's history: less is smoother, and ghosts more.");
    ImGui::SliderFloat("TAA clamp (sigma)", &t.taa_clamp, 0.25f, 8.f, "%.2f");
    tip("The history is kept within this many standard deviations of the new frame's neighbourhood: more is "
         "smoother, and ghosts more.");
    ImGui::SliderFloat("upscale sharpness", &t.taau_sharpness, 0.5f, 20.f, "%.1f");
    ImGui::SliderFloat("upscale floor", &t.taau_floor, 0.f, 1.f, "%.2f");
  }
  if (ImGui::CollapsingHeader("lights and paths")) {
    ImGui::SliderFloat("sun", &t.sun_scale, 0.f, 10.f, "%.2f");
    ImGui::SliderFloat("sky", &t.sky_scale, 0.f, 10.f, "%.2f");
    ImGui::SliderFloat("environment rotation", &t.environment_rotation, -180.f, 180.f, "%.1f deg");
    ImGui::SliderFloat("lamp", &t.lamp_scale, 0.f, 10.f, "%.2f");
    ImGui::SliderInt("metal, glass bounces", &t.specular_bounces, 1, 16);
    ImGui::SliderInt("coat samples", &t.coat_samples, 1, 8);
    tip("Reflection rays a pixel of a glossy coat traces each frame (set_shape_coat).");
  }
  if (ImGui::Button("defaults")) {
    t.converge = true;
    t.converge_after = 0.5f;
    t.taa = true;
    t.environment_rotation = 0.f;
    t.taa_blend = 0.1f;
    t.taa_clamp = 1.25f;
    t.taau_sharpness = 4.5f;
    t.taau_floor = 0.5f;
    t.history_frames = 25.f;
    t.spec_history_frames = 33.f;
    t.history_clamp = 8.f;
    t.moving_history = 4;
    t.denoise_passes = 4;
    t.denoise = true;
    t.firefly_clamp = 6.f;
    t.specular_bounces = 8;
    t.coat_samples = 2;
    t.sun_scale = t.sky_scale = t.lamp_scale = 1.f;
    t.view = TINY_PT_VIEW_IMAGE;
  }
  tip("All but the exposure, the scale and the GPUs.");
  ImGui::PopItemWidth();
}

// the text's size: applied when the slider is let go (the font is made again at that size)
void text_size(TinyPathTracerPanel::State& st) {
  ImGui::PushItemWidth(-ImGui::GetFontSize() * 11.f);
  ImGui::SliderFloat("text size", &st.edit_scale, 0.5f, 4.f, "%.2fx");
  if (ImGui::IsItemDeactivatedAfterEdit()) st.font_scale = st.edit_scale;
  ImGui::PopItemWidth();
}

}  // namespace

TinyPathTracerPanel::TinyPathTracerPanel(TinyOpenGL3App& app) : state_(std::make_shared<State>()) {
  State& st = *state_;
  st.app = &app;
  {
    ImGuiContext* before = ImGui::GetCurrentContext();
    st.context = ImGui::CreateContext();
    ImGui::SetCurrentContext(st.context);
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.KeyMap[ImGuiKey_Tab] = TINY_KEY_TAB;
    io.KeyMap[ImGuiKey_LeftArrow] = TINY_KEY_LEFT_ARROW;
    io.KeyMap[ImGuiKey_RightArrow] = TINY_KEY_RIGHT_ARROW;
    io.KeyMap[ImGuiKey_UpArrow] = TINY_KEY_UP_ARROW;
    io.KeyMap[ImGuiKey_DownArrow] = TINY_KEY_DOWN_ARROW;
    io.KeyMap[ImGuiKey_PageUp] = TINY_KEY_PAGE_UP;
    io.KeyMap[ImGuiKey_PageDown] = TINY_KEY_PAGE_DOWN;
    io.KeyMap[ImGuiKey_Home] = TINY_KEY_HOME;
    io.KeyMap[ImGuiKey_End] = TINY_KEY_END;
    io.KeyMap[ImGuiKey_Insert] = TINY_KEY_INSERT;
    io.KeyMap[ImGuiKey_Delete] = TINY_KEY_DELETE;
    io.KeyMap[ImGuiKey_Backspace] = TINY_KEY_BACKSPACE;
    io.KeyMap[ImGuiKey_Space] = ' ';
    io.KeyMap[ImGuiKey_Enter] = TINY_KEY_RETURN;
    io.KeyMap[ImGuiKey_Escape] = TINY_KEY_ESCAPE;
    io.KeyMap[ImGuiKey_A] = 'a';
    io.KeyMap[ImGuiKey_C] = 'c';
    io.KeyMap[ImGuiKey_V] = 'v';
    io.KeyMap[ImGuiKey_X] = 'x';
    io.KeyMap[ImGuiKey_Y] = 'y';
    io.KeyMap[ImGuiKey_Z] = 'z';
    ImGui::StyleColorsDark();
    ImGui::SetCurrentContext(before);
  }
  TinyWindowInterface* w = app.m_window;
  if (!w) return;
  st.key = current_key(w);
  st.move = current_move(w);
  st.button = current_button(w);
  st.wheel = current_wheel(w);
  // the callbacks hold the state: they outlive the panel until replaced
  std::shared_ptr<State> s = state_;
  w->set_keyboard_callback2([s](int key, int down) {
    if (s->alive && s->context) {
      State::Use use(s->context);
      ImGuiIO& io = ImGui::GetIO();
      if (key >= 0 && key < 512) io.KeysDown[key] = down != 0;
      if (key == TINY_KEY_SHIFT) io.KeyShift = down != 0;
      if (key == TINY_KEY_CONTROL) io.KeyCtrl = down != 0;
      if (key == TINY_KEY_ALT) io.KeyAlt = down != 0;
      const bool typing = s->visible && io.WantTextInput;
      if (typing) {
        if (down && key >= 32 && key < 127) io.AddInputCharacter(unsigned(key));
        return;  // a number typed into a slider is not the app's
      }
      if (s->toggle_key > 0 && (key == s->toggle_key || (key < 128 && std::tolower(key) == s->toggle_key))) {
        if (down) s->visible = !s->visible;
        return;
      }
    }
    if (s->key) s->key(key, down);
  });
  w->set_mouse_move_callback2([s](float x, float y) {
    if (s->alive && s->context) {
      State::Use use(s->context);
      ImGui::GetIO().MousePos = ImVec2(x, y);
      if (s->forwarded.empty() && s->captures_mouse()) return;
    }
    if (s->move) s->move(x, y);
  });
  w->set_mouse_button_callback2([s](int button, int state, float x, float y) {
    if (s->alive && s->context) {
      State::Use use(s->context);
      ImGui::GetIO().MousePos = ImVec2(x, y);
      // pytinyopengl3: left 0, middle 1, right 2; ImGui: left 0, right 1, middle 2
      const int b = button == 1 ? 2 : (button == 2 ? 1 : button);
      if (b >= 0 && b < 5) {
        s->down[b] = state != 0;
        if (state) s->pressed[b] = true;
      }
      if (state) {
        if (s->captures_mouse()) return;
        s->forwarded.insert(button);
      } else {
        if (!s->forwarded.count(button)) return;
        s->forwarded.erase(button);
      }
    }
    if (s->button) s->button(button, state, x, y);
  });
  w->set_wheel_callback2([s](float dx, float dy) {
    if (s->alive && s->context) {
      State::Use use(s->context);
      if (s->captures_mouse()) {
        ImGui::GetIO().MouseWheel += dy > 0.f ? 1.f : (dy < 0.f ? -1.f : 0.f);
        return;
      }
    }
    if (s->wheel) s->wheel(dx, dy);
  });
}

TinyPathTracerPanel::~TinyPathTracerPanel() {
  close();
  state_->alive = false;
  if (state_->context) {
    ImGuiContext* before = ImGui::GetCurrentContext();
    ImGui::DestroyContext(state_->context);
    if (before && before != state_->context) ImGui::SetCurrentContext(before);
    state_->context = nullptr;
  }
}

void TinyPathTracerPanel::close() {
  State& st = *state_;
  if (st.gl_ready && st.context) {
    State::Use use(st.context);
    ImGui_ImplOpenGL3_Shutdown();
  }
  st.gl_ready = false;
  st.visible = false;
}

bool TinyPathTracerPanel::visible() const { return state_->visible; }
void TinyPathTracerPanel::set_visible(bool visible) { state_->visible = visible; }
int TinyPathTracerPanel::toggle_key() const { return state_->toggle_key; }
void TinyPathTracerPanel::set_toggle_key(int key) { state_->toggle_key = key > 0 && key < 128 ? std::tolower(key) : key; }
float TinyPathTracerPanel::font_scale() const { return state_->font_scale; }
void TinyPathTracerPanel::set_font_scale(float scale) { state_->font_scale = std::min(std::max(scale, 0.25f), 8.f); }
void TinyPathTracerPanel::set_status(const std::string& text) { state_->status = text; }
void TinyPathTracerPanel::set_help(const std::string& text) { state_->help = text; }
void TinyPathTracerPanel::set_choices(const std::string& title, const std::vector<std::string>& items, int current) {
  state_->choices_title = title;
  state_->choices = items;
  state_->choice_current = current;
}
int TinyPathTracerPanel::take_choice() {
  const int k = state_->chosen;
  state_->chosen = -1;
  return k;
}

bool TinyPathTracerPanel::want_capture_mouse() const {
  State& st = *state_;
  if (!st.context || !st.visible) return false;
  State::Use use(st.context);
  return ImGui::GetIO().WantCaptureMouse;
}

bool TinyPathTracerPanel::want_capture_keyboard() const {
  State& st = *state_;
  if (!st.context || !st.visible) return false;
  State::Use use(st.context);
  return ImGui::GetIO().WantTextInput;
}

void TinyPathTracerPanel::draw() {
  State& st = *state_;
  // the frame time, measured between calls whether or not the panel shows
  const auto now = std::chrono::steady_clock::now();
  float ms = 0.f;
  if (st.have_last) ms = std::chrono::duration<float, std::milli>(now - st.last).count();
  st.last = now;
  st.have_last = true;
  st.frame_ms[st.frame_k] = ms;
  st.frame_k = (st.frame_k + 1) % 240;
  if (!st.visible || !st.context || !st.app || !st.app->m_window || !st.app->m_renderer) return;
  State::Use use(st.context);
  if (!st.gl_ready) {
    if (!ImGui_ImplOpenGL3_Init("#version 330 core")) return;
    st.gl_ready = true;
  }
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(float(st.app->m_window->get_width()), float(st.app->m_window->get_height()));
  io.DisplayFramebufferScale = ImVec2(1.f, 1.f);
  io.DeltaTime = ms > 0.f ? std::min(ms * 1e-3f, 0.5f) : 1.f / 60.f;
  if (st.built_scale != st.font_scale) {
    // the font at the text's size in pixels (sharp, where scaling a small one blurs), and the style's sizes
    io.Fonts->Clear();
    ImFontConfig font;
    font.FontDataOwnedByAtlas = false;
    font.OversampleH = 2;
    io.Fonts->AddFontFromMemoryTTF(OpenSansData, OpenSansDataSize, std::round(13.f * st.font_scale), &font);
    ImGuiStyle& style = ImGui::GetStyle();
    style = ImGuiStyle();
    ImGui::StyleColorsDark();
    style.ScaleAllSizes(st.font_scale);
    if (st.device_ready) {  // (else ImGui's first frame makes the font's texture)
      ImGui_ImplOpenGL3_DestroyFontsTexture();
      ImGui_ImplOpenGL3_CreateFontsTexture();
    }
    st.built_scale = st.font_scale;
    st.edit_scale = st.font_scale;
    st.reposition = true;
  }
  for (int b = 0; b < 5; ++b) {
    io.MouseDown[b] = st.down[b] || st.pressed[b];
    st.pressed[b] = false;
  }
  // the frame time shown: the mean of the last 30
  float sum = 0.f;
  int n = 0;
  for (int k = 1; k <= 30; ++k) {
    const float v = st.frame_ms[(st.frame_k - k + 240) % 240];
    if (v > 0.f) {
      sum += v;
      ++n;
    }
  }
  ImGui_ImplOpenGL3_NewFrame();
  st.device_ready = true;
  ImGui::NewFrame();
  panel(st, *st.app->m_renderer, n ? sum / n : 0.f);
  ImGui::Render();
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}
