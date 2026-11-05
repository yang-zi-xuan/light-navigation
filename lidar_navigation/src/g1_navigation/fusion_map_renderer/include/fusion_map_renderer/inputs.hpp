#pragma once
// ROS-free input handling for the renderer node: message validation, history cloud
// decoding and travelled-path thinning. Kept out of the node so it can be unit tested.
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "fusion_map_renderer/render.hpp"

namespace fusion_map_renderer {

constexpr double kMaxCoordinate = 1e6;  // numerical guard, not a traversability limit
constexpr std::uint8_t kFloat32 = 7;    // sensor_msgs/PointField datatype codes
constexpr std::uint8_t kFloat64 = 8;

// Header and size checks for an OccupancyGrid: non-empty, at most 36M cells, matching
// data length, finite geometry and positive resolution.
bool grid_geometry_valid(std::uint32_t width, std::uint32_t height, double resolution, double origin_x,
                         double origin_y, std::size_t data_size);

// ESDF display values are -1 (unknown) or a 0..100 clearance code.
bool esdf_values_valid(const std::vector<std::int8_t>& data);

struct CloudField {
  std::string name;
  std::uint32_t offset{0};
  std::uint8_t datatype{0};
  std::uint32_t count{1};
};

// PointCloud2 layout plus a borrowed view of the point bytes.
struct CloudView {
  std::uint32_t width{0}, height{0}, point_step{0}, row_step{0};
  bool is_bigendian{false};
  std::vector<CloudField> fields;
  const std::uint8_t* data{nullptr};
  std::size_t size{0};
};

// Decodes x and y of an organised or unorganised cloud (at most one million points).
// A bad layout, missing field or non-finite/oversized coordinate rejects the whole
// cloud: returns nullopt and a reason. Empty clouds need no fields.
std::optional<std::vector<Point2>> decode_xy_cloud(const CloudView& cloud, std::string& error);

struct PathSample { double x{}, y{}, yaw{}; std::int64_t stamp_ns{0}; };

// Distance-thinned travelled path. A sample is kept only after the robot moved at
// least `spacing` metres. When `capacity` is exceeded every second sample is dropped
// and the spacing doubles, so an arbitrarily long run stays bounded.
class PathThinner {
 public:
  PathThinner(double spacing_m, std::size_t capacity);
  bool add(const PathSample& sample);  // true when the sample was kept
  void clear();
  const std::deque<PathSample>& samples() const { return samples_; }
  double spacing() const { return spacing_now_; }

 private:
  double base_spacing_, spacing_now_;
  std::size_t capacity_;
  std::deque<PathSample> samples_;
};

}  // namespace fusion_map_renderer
