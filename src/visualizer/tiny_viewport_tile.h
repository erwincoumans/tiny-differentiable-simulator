#pragma once

#include <array>
#include <vector>

struct TinyViewportTile
{
  std::vector<int> visual_instances;
  std::vector<int> internal_visual_instances;
  std::array<int, 4> viewport_dims;
  std::array<float, 16> view_matrix;
  std::array<float, 16> projection_matrix;
  // which tile this is from frame to frame (-1: its index in the list), for
  // the path tracer, which keeps a tile's history while it moves or changes
  // size on the window: a caller that passes only the tiles in view sets it
  int id{-1};
  // the path tracer's light set this tile takes its lights, exposure and
  // tonemapping from (TinyPathTracer::store_lights; -1: the tracer's own), for
  // tiles that each show a scene of their own
  int lights{-1};
  // for the path tracer: keep showing the tile's last image instead of
  // tracing it (to save energy). The caller decides when, e.g. when its camera
  // and the objects it shows have not moved for a while; it is honored only
  // while the tile is where it was last frame, with the same camera.
  bool frozen{false};
};
