#include "fusion_map_renderer/render.hpp"

#include <zlib.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace fusion_map_renderer {
namespace {

constexpr Color kBackground{235, 235, 235};
constexpr Color kUnknown{128, 128, 128};
constexpr Color kEsdfUnknown{112, 137, 134};
constexpr Color kObstacle{0, 0, 0};
// g1_console/config/observe.yaml: fixed screen-pixel obstacle layers.
constexpr Color kDynamic{230, 81, 0};
constexpr Color kHistory{106, 27, 154};
constexpr Color kText{35, 35, 35};
constexpr Color kWaypoint{125, 70, 190};
constexpr Color kActiveWaypoint{230, 120, 0};
constexpr double kMaxCoordinate = 1e6;

const std::map<char, std::array<const char*, 5>>& font() {
  static const std::map<char, std::array<const char*, 5>> table = {
#include "font_table.inc"
  };
  return table;
}

// Python int(): truncation toward zero. Values far outside the canvas saturate,
// which clips to the same empty rectangle as the unbounded Python integer.
int to_int(double value) {
  if (!(value > -2e9)) return -2000000000;
  if (!(value < 2e9)) return 2000000000;
  return static_cast<int>(value);
}

class Canvas {
 public:
  Canvas(int width, int height, Color color)
      : width_(width), height_(height), pixels_(static_cast<std::size_t>(width) * height * 3) {
    for (std::size_t i = 0; i < pixels_.size(); i += 3) {
      pixels_[i] = color.r; pixels_[i + 1] = color.g; pixels_[i + 2] = color.b;
    }
  }

  void set_clip(std::optional<std::array<double, 4>> clip) { clip_ = clip; }
  std::optional<std::array<double, 4>> clip() const { return clip_; }

  void rect(double x0, double y0, double x1, double y1, Color color) {
    if (clip_) {
      x0 = std::max((*clip_)[0], x0); y0 = std::max((*clip_)[1], y0);
      x1 = std::min((*clip_)[2], x1); y1 = std::min((*clip_)[3], y1);
    }
    const int ix0 = std::max(0, to_int(x0)), iy0 = std::max(0, to_int(y0));
    const int ix1 = std::min(width_, to_int(x1)), iy1 = std::min(height_, to_int(y1));
    if (ix1 <= ix0 || iy1 <= iy0) return;
    for (int y = iy0; y < iy1; ++y) {
      std::uint8_t* p = &pixels_[(static_cast<std::size_t>(y) * width_ + ix0) * 3];
      for (int x = ix0; x < ix1; ++x, p += 3) { p[0] = color.r; p[1] = color.g; p[2] = color.b; }
    }
  }

  void blend_rect(double x0, double y0, double x1, double y1, Color color, double alpha) {
    if (clip_) {
      x0 = std::max((*clip_)[0], x0); y0 = std::max((*clip_)[1], y0);
      x1 = std::min((*clip_)[2], x1); y1 = std::min((*clip_)[3], y1);
    }
    for (int y = std::max(0, to_int(y0)); y < std::min(height_, to_int(y1)); ++y) {
      for (int x = std::max(0, to_int(x0)); x < std::min(width_, to_int(x1)); ++x) {
        auto* p = &pixels_[(static_cast<std::size_t>(y) * width_ + x) * 3];
        p[0] = static_cast<std::uint8_t>(std::round(p[0] * (1 - alpha) + color.r * alpha));
        p[1] = static_cast<std::uint8_t>(std::round(p[1] * (1 - alpha) + color.g * alpha));
        p[2] = static_cast<std::uint8_t>(std::round(p[2] * (1 - alpha) + color.b * alpha));
      }
    }
  }

  // Fills everything inside `box` that lies outside the circle, one row at a time.
  void mask_circle(double cx, double cy, double radius, std::array<double, 4> box, Color color) {
    const int left = to_int(box[0]), top = to_int(box[1]), right = to_int(box[2]), bottom = to_int(box[3]);
    for (int y = std::max(0, top); y < std::min(height_, bottom); ++y) {
      const double dy = y + .5 - cy;
      if (std::abs(dy) > radius) { rect(left, y, right, y + 1, color); continue; }
      const double span = std::sqrt(std::max(0.0, radius * radius - dy * dy));
      const int lo = static_cast<int>(std::ceil(cx - span - .5));
      const int hi = static_cast<int>(std::floor(cx + span - .5)) + 1;
      rect(left, y, std::max(left, std::min(right, lo)), y + 1, color);
      rect(std::max(left, std::min(right, hi)), y, right, y + 1, color);
    }
  }

  void line(double x0, double y0, double x1, double y1, Color color, int thick = 1) {
    const int steps = std::max({std::abs(to_int(x1 - x0)), std::abs(to_int(y1 - y0)), 1});
    // Out-of-view long paths must not cause unbounded raster work.
    const int limited = std::min(steps, 3000);
    for (int i = 0; i <= limited; ++i) {
      const double t = static_cast<double>(i) / limited;
      const double x = x0 + t * (x1 - x0), y = y0 + t * (y1 - y0);
      rect(x - thick, y - thick, x + thick + 1, y + thick + 1, color);
    }
  }

  void text(double x, double y, const std::string& text, Color color = kText, int scale = 2) {
    for (char raw : text) {
      const char c = static_cast<char>(std::toupper(static_cast<unsigned char>(raw)));
      const auto glyph = font().find(c);
      if (glyph != font().end()) {
        for (int j = 0; j < 5; ++j) {
          for (int i = 0; i < 3; ++i) {
            if (glyph->second[j][i] == '1') rect(x + i * scale, y + j * scale, x + (i + 1) * scale, y + (j + 1) * scale, color);
          }
        }
      }
      x += 4 * scale;
    }
  }

  std::vector<std::uint8_t> png() const {
    std::vector<std::uint8_t> raw;
    raw.reserve((static_cast<std::size_t>(width_) * 3 + 1) * height_);
    for (int y = 0; y < height_; ++y) {
      raw.push_back(0);
      const std::uint8_t* row = &pixels_[static_cast<std::size_t>(y) * width_ * 3];
      raw.insert(raw.end(), row, row + static_cast<std::size_t>(width_) * 3);
    }
    uLongf compressed_size = compressBound(raw.size());
    std::vector<std::uint8_t> compressed(compressed_size);
    if (compress2(compressed.data(), &compressed_size, raw.data(), raw.size(), 3) != Z_OK) {
      throw std::runtime_error("zlib compression failed");
    }
    compressed.resize(compressed_size);
    std::vector<std::uint8_t> out = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
    auto be32 = [&](std::uint32_t v) { for (int s = 24; s >= 0; s -= 8) out.push_back(static_cast<std::uint8_t>(v >> s)); };
    auto chunk = [&](const char* tag, const std::vector<std::uint8_t>& data) {
      be32(static_cast<std::uint32_t>(data.size()));
      std::vector<std::uint8_t> body(tag, tag + 4);
      body.insert(body.end(), data.begin(), data.end());
      out.insert(out.end(), body.begin(), body.end());
      be32(static_cast<std::uint32_t>(crc32(0, body.data(), static_cast<uInt>(body.size()))));
    };
    std::vector<std::uint8_t> header;
    auto put32 = [&](std::uint32_t v) { for (int s = 24; s >= 0; s -= 8) header.push_back(static_cast<std::uint8_t>(v >> s)); };
    put32(static_cast<std::uint32_t>(width_)); put32(static_cast<std::uint32_t>(height_));
    header.insert(header.end(), {8, 2, 0, 0, 0});
    chunk("IHDR", header);
    chunk("IDAT", compressed);
    chunk("IEND", {});
    return out;
  }

 private:
  int width_, height_;
  std::vector<std::uint8_t> pixels_;
  std::optional<std::array<double, 4>> clip_;
};

Bounds grid_bounds(const Grid& g) {
  return {g.origin_x, g.origin_x + g.width * g.resolution, g.origin_y, g.origin_y + g.height * g.resolution};
}

Json bounds_json(const Bounds& b) {
  Json j = Json::object();
  j.set("xmin", b.xmin); j.set("xmax", b.xmax); j.set("ymin", b.ymin); j.set("ymax", b.ymax);
  return j;
}

// Python's str(int) or repr(float) for the axis labels.
std::string axis_label(long value, bool integral_step, double step) {
  if (integral_step) return std::to_string(static_cast<long long>(value * static_cast<long long>(std::llround(step))));
  return python_float_repr(value * step);
}

// Clip annotations only; the source grid is always fitted in full.
std::optional<std::pair<Point2, Point2>> clip_line(Point2 a, Point2 b, const Bounds& w) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  double low = 0.0, high = 1.0;
  const std::array<std::pair<double, double>, 4> edges = {{{-dx, a.x - w.xmin}, {dx, w.xmax - a.x}, {-dy, a.y - w.ymin}, {dy, w.ymax - a.y}}};
  for (const auto& [p, q] : edges) {
    if (std::abs(p) < 1e-12) {
      if (q < 0) return std::nullopt;
    } else if (p < 0) {
      low = std::max(low, q / p);
    } else {
      high = std::min(high, q / p);
    }
    if (low > high) return std::nullopt;
  }
  return std::make_pair(Point2{a.x + low * dx, a.y + low * dy}, Point2{a.x + high * dx, a.y + high * dy});
}

Color esdf_color(int value) {
  // Port of jiarun g1_console/web/src/scene/decode.ts mapPixels(map):
  // /esdf_map encodes SDF clearance as 91..1, displayed near-black..white.
  const int gray = 255 - (255 * value / 100);
  return {static_cast<std::uint8_t>(gray), static_cast<std::uint8_t>(gray), static_cast<std::uint8_t>(gray)};
}

bool finite_pair(const Bounds& b) {
  return std::isfinite(b.xmin) && std::isfinite(b.xmax) && std::isfinite(b.ymin) && std::isfinite(b.ymax);
}

struct QueueMarker {
  Point2 point;
  std::string waypoint_id, goal_id, status;
  int order{0};
  bool active{false};
};

struct QueueMarkers {
  std::vector<QueueMarker> intermediates;
  std::optional<QueueMarker> final;
  bool present() const { return !intermediates.empty() || final.has_value(); }
};

QueueMarkers queue_markers(const Json& queue) {
  QueueMarkers result;
  auto read = [&](const Json& point, int order) -> std::optional<QueueMarker> {
    if (!point.is_object() || !point["x"].is_number() || !point["y"].is_number()) return std::nullopt;
    const double x = point["x"].number(), y = point["y"].number();
    if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x) > kMaxCoordinate || std::abs(y) > kMaxCoordinate) return std::nullopt;
    const std::string id = point["waypoint_id"].string(), goal_id = point["goal_id"].string();
    const bool active = (!id.empty() && id == queue["active_id"].string()) ||
                        (!goal_id.empty() && goal_id == queue["active_goal_id"].string());
    return QueueMarker{{x, y}, id, goal_id, point["status"].string(), order, active};
  };
  int order = 0;
  for (const auto& point : queue["intermediates"].items()) {
    if (++order > 4) break;  // Match the execution queue's existing capacity.
    if (auto marker = read(point, order)) result.intermediates.push_back(*marker);
  }
  if (queue["has_final"].boolean(true)) result.final = read(queue["final_goal"], 0);
  return result;
}

Bounds source_bounds_for(const RenderState& s, const Grid* grid, const std::string& view, const Pose& pose,
                         const std::optional<Point2>& target, double resolution, const QueueMarkers& queue) {
  if (view == "local" && grid) return grid_bounds(*grid);
  // The overview fits the current upstream planning window and annotations.
  std::vector<Point2> points = {{pose.x, pose.y}};
  auto add_bounds = [&](const Bounds& b) {
    if (!finite_pair(b)) return;
    points.push_back({b.xmin, b.ymin}); points.push_back({b.xmax, b.ymax});
  };
  if (s.planning_bounds) add_bounds(*s.planning_bounds);
  if (grid) add_bounds(grid_bounds(*grid));
  if (!s.planning_bounds) {
    // Every displayed historical cell already fits the planning footprint; without
    // it the history itself defines the footprint.
    for (const auto& p : s.history) {
      points.push_back({p.x - resolution / 2, p.y - resolution / 2});
      points.push_back({p.x + resolution / 2, p.y + resolution / 2});
    }
    if (s.dynamic) for (const auto& p : *s.dynamic) points.push_back(p);
  }
  for (const auto* path : {&s.path, &s.planned_path}) for (const auto& p : *path) points.push_back(p);
  if (s.start) points.push_back(*s.start);
  if (target) points.push_back(*target);
  for (const auto& marker : queue.intermediates) points.push_back(marker.point);
  Bounds b{points[0].x, points[0].x, points[0].y, points[0].y};
  for (const auto& p : points) {
    b.xmin = std::min(b.xmin, p.x); b.xmax = std::max(b.xmax, p.x);
    b.ymin = std::min(b.ymin, p.y); b.ymax = std::max(b.ymax, p.y);
  }
  return b;
}

}  // namespace

bool grid_is_valid(const Grid& g) {
  return g.width > 0 && g.height > 0 && g.data &&
         g.data->size() == static_cast<std::size_t>(g.width) * static_cast<std::size_t>(g.height) &&
         std::isfinite(g.resolution) && g.resolution > 0 && std::isfinite(g.origin_x) && std::isfinite(g.origin_y);
}

RenderResult render_map(const RenderState& s, const std::string& view, std::optional<int> width_in,
                        std::optional<int> height_in, std::optional<double> radius_in, bool circular_local) {
  if (view != "overview" && view != "local") throw std::invalid_argument("invalid map view");
  const bool bounded = view == "local" && radius_in.has_value();
  const bool circular = bounded && circular_local;
  const double radius = radius_in.value_or(0.0);
  if (bounded && !(std::isfinite(radius) && radius > 0)) throw std::invalid_argument("local viewport radius must be positive");
  const bool adaptive = !width_in || !height_in;
  const int max_width = width_in.value_or(960), max_height = height_in.value_or(960);
  if (max_width < 200 || max_height < 240) throw std::invalid_argument("map canvas is too small");

  const Pose pose = s.pose.value_or(Pose{0, 0, 0});
  const double resolution = s.resolution;
  const Grid* observation = (s.observation_grid && grid_is_valid(*s.observation_grid)) ? &*s.observation_grid : nullptr;
  const Grid* display = (s.display_grid && grid_is_valid(*s.display_grid)) ? &*s.display_grid : nullptr;
  const Grid* grid = display ? display : observation;
  const QueueMarkers queue = queue_markers(s.waypoint_queue);
  // A pending intermediate is the current execution target, not the final destination.
  const std::optional<Point2> target = queue.present() ?
      (queue.final ? std::optional<Point2>(queue.final->point) : std::nullopt) : s.target;

  Bounds source;
  if (bounded) {
    source = {pose.x - radius, pose.x + radius, pose.y - radius, pose.y + radius};
  } else {
    source = source_bounds_for(s, grid, view, pose, target, resolution, queue);
  }
  // Pad outside the complete footprint, then fit with one uniform scale.
  const double margin = bounded ? 0.0 : (view == "local" && grid ? resolution : 1.0);
  double xmin = source.xmin - margin, xmax = source.xmax + margin;
  double ymin = source.ymin - margin, ymax = source.ymax + margin;
  int width = max_width, height = max_height;
  if (adaptive) {
    const double fit_scale = std::min((max_width - 100) / std::max(xmax - xmin, 4.0),
                                      (max_height - 180) / std::max(ymax - ymin, 4.0));
    width = std::min(max_width, std::max(std::min(360, max_width),
                                         static_cast<int>(std::ceil(std::max(xmax - xmin, 4.0) * fit_scale)) + 100));
    height = std::min(max_height, std::max(std::min(300, max_height),
                                           static_cast<int>(std::ceil(std::max(ymax - ymin, 4.0) * fit_scale)) + 180));
  }
  Canvas canvas(width, height, kBackground);
  const double available_width = width - 100, available_height = height - 180;
  const double scale = std::min(available_width / std::max(xmax - xmin, 4.0), available_height / std::max(ymax - ymin, 4.0));
  const double cx = (xmin + xmax) / 2, cy = (ymin + ymax) / 2;
  const double left = 60, top = 65;
  xmin = cx - available_width / scale / 2; xmax = cx + available_width / scale / 2;
  ymin = cy - available_height / scale / 2; ymax = cy + available_height / scale / 2;
  auto pixel = [&](double x, double y) { return Point2{left + (x - xmin) * scale, top + (ymax - y) * scale}; };

  Point2 center_pixel{};
  const std::array<double, 4> plot_rect = {left, top, left + available_width, top + available_height};
  if (circular) {
    center_pixel = pixel(pose.x, pose.y);
  }
  canvas.set_clip(plot_rect);
  canvas.rect(left, top, left + available_width, top + available_height, kUnknown);

  // Axis step. The Python code mixes int and float steps, which changes the label text.
  bool integral_step = true;
  double step = 1;
  if (!bounded) {
    const double p = std::pow(10.0, std::floor(std::log10(std::max(xmax - xmin, ymax - ymin) / 8)));
    step = std::max(1.0, p);
  } else {
    const double rough = std::max(xmax - xmin, ymax - ymin) / 8;
    const int exponent = static_cast<int>(std::floor(std::log10(rough)));
    const double base = std::pow(10.0, exponent);
    integral_step = exponent >= 0;
    step = base * (rough / base >= 5 ? 5 : rough / base >= 2 ? 2 : 1);
  }
  // Upstream's local view uses a 1 m grid, independent of the 0.1 m ESDF cells.
  if (bounded) { step = radius <= 25.0 ? 1.0 : std::max(1.0, step); integral_step = true; }
  auto paint_axes = [&]() {
  for (int axis = 0; axis < 2; ++axis) {
    const double lower = axis == 0 ? xmin : ymin, upper = axis == 0 ? xmax : ymax;
    for (long value = static_cast<long>(std::ceil(lower / step)); value < static_cast<long>(std::floor(upper / step)) + 1; ++value) {
      const double coordinate = value * step;
      const Point2 a = axis == 0 ? pixel(coordinate, ymin) : pixel(xmin, coordinate);
      const Point2 b = axis == 0 ? pixel(coordinate, ymax) : pixel(xmax, coordinate);
      canvas.blend_rect(std::min(a.x, b.x), std::min(a.y, b.y),
                        std::max(a.x, b.x) + 1, std::max(a.y, b.y) + 1, {174, 186, 197}, .35);
      const auto saved = canvas.clip();
      canvas.set_clip(std::nullopt);
      canvas.text(axis == 0 ? a.x - 10 : left - 48, axis == 0 ? top + available_height + 7 : a.y,
                  axis_label(value, integral_step, step), kText, 1);
      canvas.set_clip(saved);
    }
  }
  };

  // Merge adjacent same-row rectangles without changing their raster union. With an
  // ESDF display only occupied (>=50) observation cells overlay it, as in render.py.
  const bool occupied_only = display != nullptr;
  auto paint_current = [&](bool occupied) {
    if (!observation) return;
    const Grid& g = *observation;
    const auto& data = *g.data;
    bool have_run = false;
    double run_start = 0, run_y = 0, run_end = 0;
    auto flush = [&]() {
      if (!have_run) return;
      have_run = false;
      if (circular && std::abs(run_y - pose.y) > radius + g.resolution) return;
      const Point2 p0 = pixel(run_start, run_y), p1 = pixel(run_end, run_y);
      const double r = std::max(.5, g.resolution * scale / 2);
      canvas.rect(p0.x - r, p0.y - r, p1.x + r + 1, p1.y + r + 1, occupied ? kObstacle : Color{255, 255, 255});
    };
    for (std::size_t index = 0; index < data.size(); ++index) {
      const int value = data[index];
      if (value < 0 || (occupied_only && value < 50)) continue;
      if ((value >= 50) != occupied) continue;
      const double x = g.origin_x + (static_cast<int>(index % g.width) + .5) * g.resolution;
      const double y = g.origin_y + (static_cast<int>(index / g.width) + .5) * g.resolution;
      if (have_run && y == run_y && std::abs(x - run_end - g.resolution) <= g.resolution * 1e-6) {
        run_end = x;
      } else {
        flush();
        have_run = true; run_start = x; run_y = y; run_end = x;
      }
    }
    flush();
  };

  if (display) {
    // Keep raw ESDF values; a distance-field value is not an occupancy hit.
    const Grid& g = *display;
    const auto& data = *g.data;
    const int x0 = std::max(0, static_cast<int>(std::floor((xmin - g.origin_x) / g.resolution)));
    const int x1 = std::min(g.width, static_cast<int>(std::ceil((xmax - g.origin_x) / g.resolution)));
    const int y0 = std::max(0, static_cast<int>(std::floor((ymin - g.origin_y) / g.resolution)));
    const int y1 = std::min(g.height, static_cast<int>(std::ceil((ymax - g.origin_y) / g.resolution)));
    for (int row = y0; row < y1; ++row) {
      int start = x0;
      while (start < x1) {
        const int value = data[static_cast<std::size_t>(row) * g.width + start];
        int end = start + 1;
        while (end < x1 && data[static_cast<std::size_t>(row) * g.width + end] == value) ++end;
        {
          const Point2 p0 = pixel(g.origin_x + (start + .5) * g.resolution, g.origin_y + (row + .5) * g.resolution);
          const Point2 p1 = pixel(g.origin_x + (end - .5) * g.resolution, g.origin_y + (row + .5) * g.resolution);
          const double r = std::max(.5, g.resolution * scale / 2);
          canvas.rect(p0.x - r, p0.y - r, p1.x + r + 1, p1.y + r + 1,
                      value < 0 ? kEsdfUnknown : esdf_color(value));
        }
        start = end;
      }
    }
  } else {
    paint_current(false);
  }

  // Same visual layering as the console: ESDF, metric grid, current/history
  // PointCloud2 snapshots. The independent observation grid is not an extra
  // obstacle layer over ESDF (its height/known-free rules differ).
  paint_axes();
  if (!display && !s.dynamic) paint_current(true);
  auto paint_points = [&](const std::vector<Point2>& points, Color color, int size) {
    for (const auto& p : points) {
      if (s.planning_bounds) {
        const Bounds& b = *s.planning_bounds;
        if (!(b.xmin <= p.x && p.x < b.xmax && b.ymin <= p.y && p.y < b.ymax)) continue;
      }
      if (circular && std::hypot(p.x - pose.x, p.y - pose.y) > radius) continue;
      const Point2 px = pixel(p.x, p.y);
      const int x = to_int(px.x) - size / 2, y = to_int(px.y) - size / 2;
      canvas.rect(x, y, x + size, y + size, color);
    }
  };
  if (s.dynamic) paint_points(*s.dynamic, kDynamic, 5);
  paint_points(s.history, kHistory, 4);

  const Bounds window{xmin, xmax, ymin, ymax};
  // Fixed map axes from the upstream console, in metres (not robot heading).
  const std::array<std::pair<Point2, Color>, 2> axes = {{{{1.5, 0}, {255, 0, 0}}, {{0, 1.5}, {0, 255, 0}}}};
  for (const auto& axis : axes) {
    if (auto segment = clip_line({0, 0}, axis.first, window)) {
      const auto a = pixel(segment->first.x, segment->first.y), b = pixel(segment->second.x, segment->second.y);
      canvas.line(a.x, a.y, b.x, b.y, axis.second, 1);
    }
  }
  const std::array<std::pair<const std::vector<Point2>*, Color>, 2> paths = {{{&s.planned_path, Color{235, 199, 67}}, {&s.path, Color{67, 173, 244}}}};
  for (const auto& [path, color] : paths) {
    std::set<std::pair<int, int>> painted;
    Point2 previous{};
    bool have_previous = false;
    for (std::size_t i = 0; i + 1 < path->size(); ++i) {
      const Point2 a = (*path)[i], b = (*path)[i + 1];
      Point2 p0{}, p1{};
      // Most travelled segments are entirely inside the displayed map: reuse the
      // shared endpoint and clip only boundary crossings.
      if (xmin <= a.x && a.x <= xmax && ymin <= a.y && a.y <= ymax && xmin <= b.x && b.x <= xmax && ymin <= b.y && b.y <= ymax) {
        p0 = have_previous ? previous : pixel(a.x, a.y);
        p1 = pixel(b.x, b.y);
        previous = p1;
        have_previous = true;
      } else {
        have_previous = false;
        const auto clipped = clip_line(a, b, window);
        if (!clipped) continue;
        p0 = pixel(clipped->first.x, clipped->first.y);
        p1 = pixel(clipped->second.x, clipped->second.y);
      }
      if (std::abs(p1.x - p0.x) < 1 && std::abs(p1.y - p0.y) < 1) {
        // Subpixel segments paint only endpoint squares; repeats share a raster footprint.
        for (const Point2& p : {p0, p1}) {
          const std::pair<int, int> key{to_int(p.x), to_int(p.y)};
          if (painted.insert(key).second) canvas.rect(p.x - 1, p.y - 1, p.x + 2, p.y + 2, color);
        }
      } else {
        canvas.line(p0.x, p0.y, p1.x, p1.y, color);
      }
    }
  }

  auto in_view = [&](Point2 point) {
    if (circular && std::hypot(point.x - pose.x, point.y - pose.y) > radius) return false;
    const Point2 p = pixel(point.x, point.y);
    return left <= p.x && p.x <= left + available_width && top <= p.y && p.y <= top + available_height;
  };
  // Draw only the queue's current snapshot. Removed or reached intermediates
  // disappear on the next frame; no execution or completion is inferred here.
  const auto old_clip = canvas.clip();
  canvas.set_clip(plot_rect);
  for (const auto& marker : queue.intermediates) {
    if (!in_view(marker.point)) continue;
    const auto p = pixel(marker.point.x, marker.point.y);
    const Color color = marker.active ? kActiveWaypoint : kWaypoint;
    const int r = marker.active ? 8 : 6;
    canvas.line(p.x, p.y - r, p.x + r, p.y, color);
    canvas.line(p.x + r, p.y, p.x, p.y + r, color);
    canvas.line(p.x, p.y + r, p.x - r, p.y, color);
    canvas.line(p.x - r, p.y, p.x, p.y - r, color);
    canvas.rect(p.x - 2, p.y - 2, p.x + 3, p.y + 3, color);
    canvas.text(p.x + r + 3, p.y - 13,
                "WP" + std::to_string(marker.order) + (marker.active ? " ACTIVE" : ""), color, 1);
  }
  canvas.set_clip(old_clip);

  struct Marker { const char* label; std::optional<Point2> point; Color color; };
  const std::array<Marker, 3> markers = {{{"START", s.start, {87, 224, 156}}, {queue.present() ? "FINAL" : "GOAL", target, {246, 207, 73}},
                                          {"ROBOT", Point2{pose.x, pose.y}, {84, 191, 255}}}};
  for (const auto& m : markers) {
    if (!m.point) continue;
    if (circular && std::hypot(m.point->x - pose.x, m.point->y - pose.y) > radius) continue;
    const Point2 p = pixel(m.point->x, m.point->y);
    if (left <= p.x && p.x <= left + available_width && top <= p.y && p.y <= top + available_height) {
      canvas.rect(p.x - 4, p.y - 4, p.x + 5, p.y + 5, m.color);
      canvas.text(p.x + 7, p.y - 13, m.label, m.color, 1);
      if (std::string(m.label) == "ROBOT") {
        canvas.line(p.x, p.y, p.x + 22 * std::cos(pose.yaw), p.y - 22 * std::sin(pose.yaw), m.color, 2);
      }
    }
  }
  canvas.set_clip(std::nullopt);
  const double pi = std::acos(-1.0);
  if (circular) {
    // One mask pass keeps the circular boundary exact without clipping every cell.
    canvas.mask_circle(center_pixel.x, center_pixel.y, radius * scale, plot_rect, kBackground);
    for (int i = 0; i < 360; ++i) {
      const double a = i * (pi / 180.0), b = (i + 1) * (pi / 180.0);  // math.radians
      canvas.line(center_pixel.x + radius * scale * std::cos(a), center_pixel.y + radius * scale * std::sin(a),
                  center_pixel.x + radius * scale * std::cos(b), center_pixel.y + radius * scale * std::sin(b), {90, 90, 90}, 0);
    }
  }

  auto format = [](const char* fmt, auto... args) {
    char buffer[160];
    std::snprintf(buffer, sizeof buffer, fmt, args...);
    return std::string(buffer);
  };
  std::string title = std::string(display ? "LIDAR ESDF " : "LIDAR OBSERVATION ") + view;
  if (bounded) title += format(" R %.0f M", radius);
  title += "   MAP " + s.session_id.substr(0, 10);
  canvas.text(25, 18, title, kText, 2);
  if (queue.present()) {
    int cursor = 25;
    for (const auto& marker : queue.intermediates) {
      const std::string label = "WP" + std::to_string(marker.order) +
          (marker.active ? " ACTIVE" : "") + (in_view(marker.point) ? "" : " OUT");
      canvas.text(cursor, 43, label, marker.active ? kActiveWaypoint : kWaypoint, 1);
      cursor += static_cast<int>(label.size() + 3) * 4;
    }
    if (queue.final) canvas.text(cursor, 43,
        std::string("FINAL") + (queue.final->active ? " ACTIVE" : "") + (in_view(queue.final->point) ? "" : " OUT"), kText, 1);
  }
  canvas.text(25, height - 94, "X +RIGHT  Y +UP  METRES  YAW +CCW", kText, 2);
  canvas.text(25, height - 70, display ? "ESDF LIGHT=HIGH CLEARANCE / NOT OBSERVED FREE" : "WAITING ESDF / OBSERVATION ONLY / GREY UNKNOWN", kText, 1);
  canvas.text(25, height - 59, "ORANGE CURRENT / PURPLE HISTORY", kText, 1);
  canvas.text(25, height - 45, "BLUE TRAVELLED / YELLOW PLANNED / GREEN START", kText, 1);
  canvas.text(25, height - 28, format("POSE %.2f %.2f YAW %.1f DEG", pose.x, pose.y, pose.yaw * (180.0 / pi)), kText, 2);

  Json out = Json::object();
  out.set("xmin", xmin); out.set("xmax", xmax); out.set("ymin", ymin); out.set("ymax", ymax);
  out.set("pixels_per_metre", scale); out.set("x_right", true); out.set("y_up", true);
  out.set("width", width); out.set("height", height);
  Json rect = Json::array();  // integral pixels, as in the Python metadata
  for (double v : plot_rect) rect.push(static_cast<std::int64_t>(v));
  out.set("plot_rect", rect);
  out.set("source_bounds", bounds_json(source));
  out.set("source_kind", display ? (circular ? "circular_esdf_grid" : (view == "local" ? "esdf_grid" : "esdf_active_window"))
                                 : (circular ? "circular_upstream_layers" : (view == "local" && grid ? "current_grid" : "upstream_active_window")));
  out.set("source_grid_topic", display ? "/esdf_map" : "/g1/navigation/local_grid");
  out.set("display_grid_available", display != nullptr);
  out.set("display_stamp_semantics", display ? "publisher_time_not_sensor_observation" : "sensor_observation_time");
  out.set("display_semantics", display ? "planning_clearance_not_observed_free" : "observed_occupancy_waiting_esdf");
  out.set("display_palette", "jiarun_rviz_map_grayscale");
  out.set("obstacle_palette", "jiarun_console_pointcloud_layers");
  Json obstacle = Json::array();
  obstacle.push(0); obstacle.push(0); obstacle.push(0);
  out.set("obstacle_color", obstacle);
  out.set("obstacle_color_semantics", "observation_fallback_only");
  auto color_json = [](Color color) {
    Json value = Json::array(); value.push(color.r); value.push(color.g); value.push(color.b); return value;
  };
  out.set("dynamic_color", color_json(kDynamic));
  out.set("history_color", color_json(kHistory));
  out.set("dynamic_point_size_px", 5);
  out.set("history_point_size_px", 4);
  out.set("dynamic_source", "/dynamic_obstacles");
  out.set("dynamic_available", s.dynamic.has_value());
  out.set("dynamic_point_count", static_cast<std::int64_t>(s.dynamic ? s.dynamic->size() : 0));
  out.set("dynamic_stamp_ns", s.dynamic_stamp_ns);
  out.set("dynamic_semantics", "upstream_current_projection_snapshot_not_motion_classification");
  out.set("observation_obstacle_fallback", !display && !s.dynamic);
  out.set("planning_bounds_m", s.planning_bounds ? bounds_json(*s.planning_bounds) : Json());
  out.set("planning_map_stamp_ns", static_cast<std::int64_t>(s.planning_map_stamp_ns));
  out.set("planning_geometry_source", "/sdf_map");
  out.set("history_source", "/static_history_obstacles");
  out.set("history_semantics", "upstream_xyz_active_window_snapshot");
  out.set("history_stamp_ns", static_cast<std::int64_t>(s.history_stamp_ns));
  out.set("history_active_columns", static_cast<std::int64_t>(s.history.size()));
  out.set("source_grid_available", grid != nullptr);
  out.set("source_grid_width", grid ? Json(grid->width) : Json());
  out.set("source_grid_height", grid ? Json(grid->height) : Json());
  out.set("source_grid_resolution", grid ? Json(grid->resolution) : Json());
  out.set("source_grid_origin_x", grid ? Json(grid->origin_x) : Json());
  out.set("source_grid_origin_y", grid ? Json(grid->origin_y) : Json());
  out.set("source_grid_stamp_ns", grid ? Json(grid->stamp_ns) : Json());
  out.set("source_grid_bounds", grid ? bounds_json(grid_bounds(*grid)) : Json());
  out.set("observation_grid_topic", "/g1/navigation/local_grid");
  out.set("observation_grid_bounds", observation ? bounds_json(grid_bounds(*observation)) : Json());
  out.set("observation_grid_stamp_ns", observation ? Json(observation->stamp_ns) : Json());
  out.set("view_shape", circular ? "circle" : "rectangle");
  if (circular) {
    Json circle = Json::object();
    circle.set("x", pose.x); circle.set("y", pose.y); circle.set("radius_m", radius);
    out.set("circle", circle);
  } else {
    out.set("circle", Json());
  }
  out.set("viewport_radius_m", bounded ? Json(radius) : Json());
  out.set("crop_applied", bounded);
  out.set("scaling", "uniform_fit");
  out.set("canvas_layout", adaptive ? "adaptive_aspect" : "fixed");
  if (queue.present()) {
    Json markers = Json::array();
    for (const auto& marker : queue.intermediates) {
      Json item = Json::object();
      item.set("waypoint_id", marker.waypoint_id); item.set("goal_id", marker.goal_id);
      item.set("order", marker.order); item.set("label", "WP" + std::to_string(marker.order));
      item.set("x", marker.point.x); item.set("y", marker.point.y);
      item.set("status", marker.status); item.set("active", marker.active);
      item.set("in_view", in_view(marker.point));
      markers.push(std::move(item));
    }
    out.set("waypoint_markers", std::move(markers));
    Json final = Json::object();
    if (queue.final) {
      final.set("waypoint_id", queue.final->waypoint_id);
      final.set("x", queue.final->point.x); final.set("y", queue.final->point.y);
      final.set("active", queue.final->active); final.set("in_view", in_view(queue.final->point));
    }
    out.set("queue_final_goal", queue.final ? final : Json());
    out.set("waypoint_queue_revision", s.waypoint_queue["revision"]);
  }
  return {canvas.png(), out};
}

}  // namespace fusion_map_renderer
