#pragma once
// ROS-free map renderer using the upstream console's map/point-cloud appearance,
// retaining the PNG and view-geometry contract consumed by the Codex bridge.
// Inputs are plain structures; no message copies are required (grids are views).
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "fusion_map_renderer/json.hpp"

namespace fusion_map_renderer {

struct Color { std::uint8_t r, g, b; };
struct Point2 { double x{}, y{}; };
struct Pose { double x{}, y{}, yaw{}; };
struct Bounds { double xmin{}, xmax{}, ymin{}, ymax{}; };

// OccupancyGrid view: row-major, origin at the lower-left corner of cell (0,0),
// metres, int8 values with -1 unknown and 0..100 occupancy or ESDF code.
struct Grid {
  int width{0}, height{0};
  double resolution{0}, origin_x{0}, origin_y{0};
  std::int64_t stamp_ns{0};
  std::shared_ptr<const std::vector<std::int8_t>> data;
};

// Everything render_map reads. Coordinates are in the fixed map frame, metres.
struct RenderState {
  std::string session_id;
  std::optional<Pose> pose;            // absent renders the robot at the origin
  std::optional<Point2> start;
  std::optional<Point2> target;
  Json waypoint_queue;                // read-only manager queue snapshot for point markers
  std::vector<Point2> path;            // travelled samples
  std::vector<Point2> planned_path;
  std::optional<Grid> observation_grid;  // /g1/navigation/local_grid
  std::optional<Grid> display_grid;      // /esdf_map, display-only clearance
  std::optional<Bounds> planning_bounds;
  double planning_resolution{0};       // 0 means unset
  std::int64_t planning_map_stamp_ns{0};
  std::vector<Point2> history;         // /static_history_obstacles XY projection
  std::int64_t history_stamp_ns{0};
  // nullopt: no current-obstacle snapshot received; empty: upstream cleared it.
  std::optional<std::vector<Point2>> dynamic;  // /dynamic_obstacles XY projection
  std::int64_t dynamic_stamp_ns{0};
  double resolution{0.1};              // observation-grid resolution once known
};

struct RenderResult {
  std::vector<std::uint8_t> png;
  Json bounds;  // same keys as the Python render_map metadata
};

// view: "overview" or "local". A radius selects a robot-centred local viewport;
// rectangular like the upstream console by default, optionally circular.
// width/height absent selects the adaptive layout. Throws std::invalid_argument
// for the same invalid arguments the Python version rejects.
RenderResult render_map(const RenderState& state, const std::string& view,
                        std::optional<int> width = std::nullopt, std::optional<int> height = std::nullopt,
                        std::optional<double> local_radius_m = std::nullopt,
                        bool circular_local = false);

// True when the grid has a consistent shape, finite geometry and matching data size.
bool grid_is_valid(const Grid& grid);

}  // namespace fusion_map_renderer
