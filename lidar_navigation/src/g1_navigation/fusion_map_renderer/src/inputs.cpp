#include "fusion_map_renderer/inputs.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace fusion_map_renderer {

bool grid_geometry_valid(std::uint32_t width, std::uint32_t height, double resolution, double origin_x,
                         double origin_y, std::size_t data_size) {
  if (width == 0 || height == 0) return false;
  const std::uint64_t cells = static_cast<std::uint64_t>(width) * height;
  if (cells > 36000000ULL || data_size != cells) return false;
  return std::isfinite(resolution) && resolution > 0 && resolution <= kMaxCoordinate &&
         std::isfinite(origin_x) && std::abs(origin_x) <= kMaxCoordinate &&
         std::isfinite(origin_y) && std::abs(origin_y) <= kMaxCoordinate;
}

bool esdf_values_valid(const std::vector<std::int8_t>& data) {
  return std::all_of(data.begin(), data.end(), [](std::int8_t v) { return v >= -1 && v <= 100; });
}

std::optional<std::vector<Point2>> decode_xy_cloud(const CloudView& cloud, std::string& error) {
  const std::uint64_t count = static_cast<std::uint64_t>(cloud.width) * cloud.height;
  if (count > 1000000 || cloud.row_step < static_cast<std::uint64_t>(cloud.width) * cloud.point_step ||
      cloud.size != static_cast<std::uint64_t>(cloud.row_step) * cloud.height) {
    error = "invalid history cloud layout";
    return std::nullopt;
  }
  std::vector<Point2> points;
  if (count == 0) return points;
  std::int64_t offset[2] = {-1, -1};
  bool is_double[2] = {false, false};
  for (const auto& field : cloud.fields) {
    const int axis = field.name == "x" ? 0 : field.name == "y" ? 1 : -1;
    if (axis < 0) continue;
    const std::uint32_t width = field.datatype == kFloat32 ? 4 : field.datatype == kFloat64 ? 8 : 0;
    if (offset[axis] >= 0 || field.count != 1 || width == 0 || field.offset + width > cloud.point_step) {
      error = "invalid history cloud XY field";
      return std::nullopt;
    }
    offset[axis] = field.offset;
    is_double[axis] = width == 8;
  }
  if (offset[0] < 0 || offset[1] < 0) {
    error = "missing history cloud XY fields";
    return std::nullopt;
  }
  auto read = [&](const std::uint8_t* base, int axis) {
    std::uint8_t bytes[8];
    const std::size_t width = is_double[axis] ? 8 : 4;
    std::memcpy(bytes, base + offset[axis], width);
    if (cloud.is_bigendian) std::reverse(bytes, bytes + width);
    if (is_double[axis]) { double v; std::memcpy(&v, bytes, 8); return v; }
    float v;
    std::memcpy(&v, bytes, 4);
    return static_cast<double>(v);
  };
  points.reserve(count);
  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    for (std::uint32_t column = 0; column < cloud.width; ++column) {
      const std::uint8_t* base = cloud.data + static_cast<std::size_t>(row) * cloud.row_step +
                                 static_cast<std::size_t>(column) * cloud.point_step;
      const double x = read(base, 0), y = read(base, 1);
      if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x) > kMaxCoordinate || std::abs(y) > kMaxCoordinate) {
        error = "invalid history cloud coordinate";
        return std::nullopt;
      }
      points.push_back({x, y});
    }
  }
  return points;
}

PathThinner::PathThinner(double spacing_m, std::size_t capacity)
    : base_spacing_(spacing_m), spacing_now_(spacing_m), capacity_(capacity) {}

void PathThinner::clear() {
  samples_.clear();
  spacing_now_ = base_spacing_;
}

bool PathThinner::add(const PathSample& s) {
  if (!samples_.empty() && std::hypot(s.x - samples_.back().x, s.y - samples_.back().y) < spacing_now_) return false;
  samples_.push_back(s);
  if (samples_.size() > capacity_) {
    std::deque<PathSample> thinned;
    for (std::size_t i = 0; i < samples_.size(); i += 2) thinned.push_back(samples_[i]);
    // The newest sample is always kept so the drawn path ends at the robot.
    if ((samples_.size() - 1) % 2 != 0) thinned.push_back(samples_.back());
    samples_.swap(thinned);
    spacing_now_ *= 2;
  }
  return true;
}

}  // namespace fusion_map_renderer
