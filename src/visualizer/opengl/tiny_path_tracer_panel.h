#ifndef TINY_PATH_TRACER_PANEL_H
#define TINY_PATH_TRACER_PANEL_H

// A Dear ImGui window over a TinyOpenGL3App with its path tracer's settings
// (TinyPathTracer's: averaging, resolution and GPUs, denoiser, anti-aliasing,
// lights, the buffers to view) and statistics, hidden until its key (H) is
// pressed:
//
//   app.m_renderer->enable_path_tracer(true);
//   ... set the window's callbacks (camera, keys) ...
//   TinyPathTracerPanel panel(app);   // after them: it goes in front of them
//   while (...) {
//     app.m_renderer->render_scene();
//     panel.draw();                   // over the frame (nothing while hidden)
//     app.swap_buffer();
//   }
//
// The panel wraps the window's callbacks as they are when it is made: input
// goes to ImGui first, and the mouse over the panel (or dragging a slider), a
// number typed into it and its key do not reach the callbacks it wrapped. One
// panel at a time (ImGui's OpenGL backend is global).

#include <memory>
#include <string>

struct TinyOpenGL3App;

class TinyPathTracerPanel {
 public:
  explicit TinyPathTracerPanel(TinyOpenGL3App& app);
  ~TinyPathTracerPanel();
  TinyPathTracerPanel(const TinyPathTracerPanel&) = delete;
  TinyPathTracerPanel& operator=(const TinyPathTracerPanel&) = delete;

  // shown or hidden, and the key that toggles it (a lower-case character; 0: none)
  bool visible() const;
  void set_visible(bool visible);
  int toggle_key() const;
  void set_toggle_key(int key);
  // the size of its text and widgets (1: ImGui's 13-pixel font)
  float font_scale() const;
  void set_font_scale(float scale);
  // a line of the app's own, at the top (say the scene's name)
  void set_status(const std::string& text);

  // the panel over the frame, if visible: call after render_scene(), before
  // swap_buffer(), with the window's OpenGL context current
  void draw();
  // whether ImGui has the mouse (over the panel, dragging a slider) or the
  // keyboard (a number being typed)
  bool want_capture_mouse() const;
  bool want_capture_keyboard() const;
  // releases ImGui's OpenGL objects (while the context is still there); the
  // destructor does if this was not called
  void close();

  struct State;

 private:
  std::shared_ptr<State> state_;
};

#endif  // TINY_PATH_TRACER_PANEL_H
