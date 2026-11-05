// Offline entry for equivalence checks: render one view from a JSON description.
//   render_cli <spec.json> <out.png>   (view metadata is written to <out.png>.json)
// The spec mirrors fusion_map_renderer::RenderState, see test/test_render_golden.py.
#include <fstream>
#include <iostream>
#include <sstream>

#include "fusion_map_renderer/render.hpp"

namespace fmr = fusion_map_renderer;

namespace {

std::optional<fmr::Point2> point(const fmr::Json& j) {
  if (!j.is_object()) return std::nullopt;
  return fmr::Point2{j["x"].number(), j["y"].number()};
}

std::vector<fmr::Point2> pairs(const fmr::Json& j) {
  std::vector<fmr::Point2> out;
  for (const auto& item : j.items()) out.push_back({item.items().at(0).number(), item.items().at(1).number()});
  return out;
}

std::optional<fmr::Grid> grid(const fmr::Json& j) {
  if (!j.is_object()) return std::nullopt;
  fmr::Grid g;
  g.width = static_cast<int>(j["width"].integer());
  g.height = static_cast<int>(j["height"].integer());
  g.resolution = j["resolution"].number();
  g.origin_x = j["origin_x"].number();
  g.origin_y = j["origin_y"].number();
  g.stamp_ns = j["stamp_ns"].integer();
  auto data = std::make_shared<std::vector<std::int8_t>>();
  for (const auto& v : j["data"].items()) data->push_back(static_cast<std::int8_t>(v.integer()));
  g.data = data;
  return g;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: render_cli <spec.json> <out.png>\n";
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary);
  std::stringstream text;
  text << in.rdbuf();
  try {
    const fmr::Json spec = fmr::Json::parse(text.str());
    const fmr::Json& s = spec["state"];
    fmr::RenderState state;
    state.session_id = s["session_id"].string();
    if (s["pose"].is_object()) state.pose = fmr::Pose{s["pose"]["x"].number(), s["pose"]["y"].number(), s["pose"]["yaw"].number()};
    state.start = point(s["start"]);
    state.target = point(s["target"]);
    state.waypoint_queue = s["waypoint_queue"];
    state.path = pairs(s["path"]);
    state.planned_path = pairs(s["planned_path"]);
    state.observation_grid = grid(s["observation_grid"]);
    state.display_grid = grid(s["display_grid"]);
    if (s["planning_bounds"].is_object()) {
      const auto& b = s["planning_bounds"];
      state.planning_bounds = fmr::Bounds{b["xmin"].number(), b["xmax"].number(), b["ymin"].number(), b["ymax"].number()};
    }
    state.planning_resolution = s["planning_resolution"].number();
    state.planning_map_stamp_ns = s["planning_map_stamp_ns"].integer();
    state.history = pairs(s["history"]);
    state.history_stamp_ns = s["history_stamp_ns"].integer();
    if (s["dynamic"].type() == fmr::Json::Type::Array) state.dynamic = pairs(s["dynamic"]);
    state.dynamic_stamp_ns = s["dynamic_stamp_ns"].integer();
    state.resolution = s["resolution"].number(0.1);
    std::optional<int> width, height;
    std::optional<double> radius;
    if (spec["width"].is_number()) width = static_cast<int>(spec["width"].integer());
    if (spec["height"].is_number()) height = static_cast<int>(spec["height"].integer());
    if (spec["radius"].is_number()) radius = spec["radius"].number();
    const auto result = fmr::render_map(state, spec["view"].string(), width, height, radius, spec["circular_local"].boolean());
    std::ofstream png(argv[2], std::ios::binary);
    png.write(reinterpret_cast<const char*>(result.png.data()), static_cast<std::streamsize>(result.png.size()));
    std::ofstream meta(std::string(argv[2]) + ".json", std::ios::binary);
    meta << result.bounds.dump();
  } catch (const std::exception& error) {
    std::cerr << "render_cli failed: " << error.what() << "\n";
    return 1;
  }
  return 0;
}
