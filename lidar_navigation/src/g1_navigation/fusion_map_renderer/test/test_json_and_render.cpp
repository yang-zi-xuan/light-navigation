// Unit checks for the ROS-free parts. View geometry against the Python reference is
// covered by test_render_golden.py; these tests pin the upstream console palette, JSON,
// writer, render semantics ported from the old lidar_fusion Python tests, input
// validation, history decoding and travelled-path thinning.
#include <gtest/gtest.h>
#include <zlib.h>

#include <cmath>
#include <cstring>

#include "fusion_map_renderer/inputs.hpp"
#include "fusion_map_renderer/json.hpp"
#include "fusion_map_renderer/render.hpp"

namespace fmr = fusion_map_renderer;

namespace {

struct Image {
  int width{0}, height{0};
  std::vector<std::uint8_t> rgb;
  std::array<int, 3> at(int x, int y) const {
    const std::size_t i = (static_cast<std::size_t>(y) * width + x) * 3;
    return {rgb[i], rgb[i + 1], rgb[i + 2]};
  }
  bool contains(std::array<int, 3> c) const {
    for (std::size_t i = 0; i + 2 < rgb.size(); i += 3) if (rgb[i] == c[0] && rgb[i + 1] == c[1] && rgb[i + 2] == c[2]) return true;
    return false;
  }
};

// Minimal PNG reader for the renderer's own output: 8-bit RGB, filter 0.
Image decode(const std::vector<std::uint8_t>& png) {
  Image image;
  std::vector<std::uint8_t> idat;
  std::size_t pos = 8;
  while (pos + 8 <= png.size()) {
    const std::uint32_t length = (png[pos] << 24) | (png[pos + 1] << 16) | (png[pos + 2] << 8) | png[pos + 3];
    const std::string tag(png.begin() + pos + 4, png.begin() + pos + 8);
    const std::uint8_t* body = &png[pos + 8];
    if (tag == "IHDR") {
      image.width = (body[0] << 24) | (body[1] << 16) | (body[2] << 8) | body[3];
      image.height = (body[4] << 24) | (body[5] << 16) | (body[6] << 8) | body[7];
    } else if (tag == "IDAT") {
      idat.insert(idat.end(), body, body + length);
    }
    pos += 12 + length;
  }
  std::vector<std::uint8_t> raw(static_cast<std::size_t>(image.height) * (image.width * 3 + 1));
  uLongf size = raw.size();
  EXPECT_EQ(uncompress(raw.data(), &size, idat.data(), idat.size()), Z_OK);
  EXPECT_EQ(size, raw.size());
  for (int y = 0; y < image.height; ++y) {
    EXPECT_EQ(raw[static_cast<std::size_t>(y) * (image.width * 3 + 1)], 0);
    image.rgb.insert(image.rgb.end(), raw.begin() + static_cast<std::size_t>(y) * (image.width * 3 + 1) + 1,
                     raw.begin() + static_cast<std::size_t>(y + 1) * (image.width * 3 + 1));
  }
  return image;
}

fmr::Grid make_grid(int w, int h, double res, double ox, double oy, std::int8_t fill, std::int64_t stamp = 10) {
  fmr::Grid g;
  g.width = w; g.height = h; g.resolution = res; g.origin_x = ox; g.origin_y = oy; g.stamp_ns = stamp;
  g.data = std::make_shared<std::vector<std::int8_t>>(static_cast<std::size_t>(w) * h, fill);
  return g;
}

void set_cell(fmr::Grid& g, int x, int y, std::int8_t v) {
  const_cast<std::vector<std::int8_t>&>(*g.data)[static_cast<std::size_t>(y) * g.width + x] = v;
}

// Pixel of a world point in a rendered view, mirroring how consumers use the metadata.
std::array<int, 2> pixel_of(const fmr::Json& b, double x, double y) {
  const double scale = b["pixels_per_metre"].number();
  return {static_cast<int>(60 + (x - b["xmin"].number()) * scale), static_cast<int>(65 + (b["ymax"].number() - y) * scale)};
}

fmr::RenderState base_state() {
  fmr::RenderState s;
  s.session_id = "abcdef0123456789";
  return s;
}

}  // namespace

TEST(PythonFloatRepr, MatchesCPythonRepr) {
  EXPECT_EQ(fmr::python_float_repr(1.0), "1.0");
  EXPECT_EQ(fmr::python_float_repr(-25.0), "-25.0");
  EXPECT_EQ(fmr::python_float_repr(0.1), "0.1");
  EXPECT_EQ(fmr::python_float_repr(0.30000000000000004), "0.30000000000000004");
  EXPECT_EQ(fmr::python_float_repr(1e16), "1e+16");
  EXPECT_EQ(fmr::python_float_repr(1.5e-7), "1.5e-07");
  EXPECT_EQ(fmr::python_float_repr(0.0001), "0.0001");
  EXPECT_EQ(fmr::python_float_repr(123456789.125), "123456789.125");
  EXPECT_THROW(fmr::python_float_repr(std::nan("")), std::invalid_argument);
}

TEST(Json, RoundTripKeepsOrderAndTypes) {
  const auto j = fmr::Json::parse(R"({"b":[1,2.5,"x\n",null,true],"a":{"k":-3}})");
  EXPECT_EQ(j.dump(), R"({"b":[1,2.5,"x\n",null,true],"a":{"k":-3}})");
  EXPECT_EQ(j["a"]["k"].integer(), -3);
  EXPECT_TRUE(j["missing"]["deeper"].is_null());
  EXPECT_THROW(fmr::Json::parse("{\"a\":1"), std::invalid_argument);
  EXPECT_THROW(fmr::Json::parse("[1] x"), std::invalid_argument);
}

TEST(Render, RejectsInvalidArguments) {
  auto s = base_state();
  EXPECT_THROW(fmr::render_map(s, "bogus"), std::invalid_argument);
  EXPECT_THROW(fmr::render_map(s, "local", std::nullopt, 640, -1.0), std::invalid_argument);
  EXPECT_THROW(fmr::render_map(s, "overview", 100, 100), std::invalid_argument);
}

TEST(Render, EmptyMapIsValidWithDefinedCoordinates) {
  const auto r = fmr::render_map(base_state(), "overview");
  const auto image = decode(r.png);
  EXPECT_EQ(image.width, r.bounds["width"].integer());
  EXPECT_EQ(image.height, r.bounds["height"].integer());
  EXPECT_TRUE(r.bounds["x_right"].boolean() && r.bounds["y_up"].boolean());
  EXPECT_GT(r.bounds["pixels_per_metre"].number(), 0);
  EXPECT_EQ(r.bounds["view_shape"].string(), "rectangle");
  EXPECT_FALSE(r.bounds["display_grid_available"].boolean(true));
}

TEST(Render, EsdfValuesKeepGrayscaleNotOccupancyThreshold) {
  auto s = base_state();
  s.pose = fmr::Pose{-0.9, -0.9, 0};  // keep the robot marker away from the probed cell
  auto esdf = make_grid(20, 20, 0.1, -1, -1, 1);
  set_cell(esdf, 10, 10, 50);  // 255 - 255*50/100 = 255 - 127 = 128 under integer division
  s.display_grid = esdf;
  s.observation_grid = make_grid(20, 20, 0.1, -1, -1, 0);  // current free must not erase clearance
  const auto r = fmr::render_map(s, "local");
  const auto image = decode(r.png);
  const auto p = pixel_of(r.bounds, -1 + 10.5 * 0.1, -1 + 10.5 * 0.1);
  EXPECT_EQ(image.at(p[0], p[1]), (std::array<int, 3>{128, 128, 128}));
  EXPECT_TRUE(r.bounds["display_grid_available"].boolean());
  EXPECT_EQ(r.bounds["display_stamp_semantics"].string(), "publisher_time_not_sensor_observation");
}

TEST(Render, UpstreamPointCloudLayersReplaceLocalOccupancyOverlay) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.display_grid = make_grid(20, 20, 0.1, -1, -1, 1);
  auto obs = make_grid(20, 20, 0.1, -1, -1, 0);
  set_cell(obs, 3, 3, 100);
  s.observation_grid = obs;
  s.planning_bounds = fmr::Bounds{-1, 1, -1, 1};
  s.planning_resolution = 0.1;
  s.history = {{0.55, 0.55}};
  s.dynamic = std::vector<fmr::Point2>{{-0.65, 0.55}};
  const auto r = fmr::render_map(s, "local");
  const auto image = decode(r.png);
  const auto hit = pixel_of(r.bounds, -1 + 3.5 * 0.1, -1 + 3.5 * 0.1);
  const auto hist = pixel_of(r.bounds, 0.55, 0.55);
  const auto current = pixel_of(r.bounds, -0.65, 0.55);
  EXPECT_EQ(image.at(hit[0], hit[1]), (std::array<int, 3>{253, 253, 253}));
  EXPECT_EQ(image.at(hist[0], hist[1]), (std::array<int, 3>{106, 27, 154}));
  EXPECT_EQ(image.at(current[0], current[1]), (std::array<int, 3>{230, 81, 0}));
  EXPECT_FALSE(r.bounds["observation_obstacle_fallback"].boolean());
}

TEST(Render, CurrentPointsHaveFixedPixelSizeAcrossZoomLevels) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.dynamic = std::vector<fmr::Point2>{{2.4, 2.4}};
  s.history = {{-2.4, 2.4}};
  for (double radius : {8.0, 25.0}) {
    const auto r = fmr::render_map(s, "local", std::nullopt, 960, radius);
    const auto image = decode(r.png);
    for (const auto& sample : std::vector<std::pair<fmr::Point2, int>>{{{2.4, 2.4}, 5}, {{-2.4, 2.4}, 4}}) {
      const auto p = pixel_of(r.bounds, sample.first.x, sample.first.y);
      const auto color = sample.second == 5 ? std::array<int, 3>{230, 81, 0} : std::array<int, 3>{106, 27, 154};
      int count = 0;
      for (int y = p[1] - 4; y <= p[1] + 4; ++y)
        for (int x = p[0] - 4; x <= p[0] + 4; ++x) if (image.at(x, y) == color) ++count;
      EXPECT_EQ(count, sample.second * sample.second);
    }
  }
}

TEST(Render, CurrentCloudBeforeMapStillAppearsInOverview) {
  auto s = base_state();
  s.dynamic = std::vector<fmr::Point2>{{20, -15}};
  const auto r = fmr::render_map(s, "overview");
  const auto p = pixel_of(r.bounds, 20, -15);
  EXPECT_GT(r.bounds["xmax"].number(), 20);
  EXPECT_LT(r.bounds["ymin"].number(), -15);
  EXPECT_EQ(decode(r.png).at(p[0], p[1]), (std::array<int, 3>{230, 81, 0}));
}

TEST(Render, ValidEmptyCurrentSnapshotDoesNotResurrectObservationHits) {
  auto s = base_state();
  s.observation_grid = make_grid(20, 20, 0.1, -1, -1, 100);
  s.dynamic = std::vector<fmr::Point2>{};
  const auto r = fmr::render_map(s, "local");
  const auto image = decode(r.png);
  EXPECT_TRUE(r.bounds["dynamic_available"].boolean());
  EXPECT_EQ(r.bounds["dynamic_point_count"].integer(), 0);
  EXPECT_FALSE(image.contains({230, 81, 0}));
  EXPECT_FALSE(image.contains({0, 0, 0}));
}

TEST(Render, LocalViewportMatchesConsoleScaleWithoutChangingPlanningExtent) {
  auto s = base_state();
  s.pose = fmr::Pose{23, -7, 0};
  s.planning_bounds = fmr::Bounds{-100, 100, -100, 100};
  const auto r = fmr::render_map(s, "local", std::nullopt, 960, 8.0);
  EXPECT_EQ(r.bounds["view_shape"].string(), "rectangle");
  EXPECT_TRUE(r.bounds["circle"].is_null());
  EXPECT_TRUE(r.bounds["crop_applied"].boolean());
  EXPECT_EQ(r.bounds["viewport_radius_m"].number(), 8.0);
  EXPECT_DOUBLE_EQ(r.bounds["xmin"].number(), 15);
  EXPECT_DOUBLE_EQ(r.bounds["xmax"].number(), 31);
  EXPECT_DOUBLE_EQ(r.bounds["ymin"].number(), -15);
  EXPECT_DOUBLE_EQ(r.bounds["ymax"].number(), 1);
  EXPECT_DOUBLE_EQ(r.bounds["planning_bounds_m"]["xmin"].number(), -100);
  EXPECT_DOUBLE_EQ(r.bounds["planning_bounds_m"]["xmax"].number(), 100);
  // A corner remains visible in the square and maps back to its true position.
  const auto p = pixel_of(r.bounds, 30, 0);
  EXPECT_NEAR(r.bounds["xmin"].number() + (p[0] - 60) / r.bounds["pixels_per_metre"].number(), 30, .03);
}

TEST(Render, EsdfUnknownAndGridUseConsolePalette) {
  auto s = base_state();
  s.pose = fmr::Pose{-2, -2, 0};
  s.display_grid = make_grid(80, 80, 0.1, -4, -4, -1);
  const auto r = fmr::render_map(s, "local", std::nullopt, 960, 8.0);
  const auto image = decode(r.png);
  const auto unknown = pixel_of(r.bounds, .25, .25);
  EXPECT_EQ(image.at(unknown[0], unknown[1]), (std::array<int, 3>{112, 137, 134}));
  const auto on_grid = pixel_of(r.bounds, 2, 2.5);
  EXPECT_EQ(image.at(on_grid[0], on_grid[1]), (std::array<int, 3>{134, 154, 156}));
}

TEST(Render, HistoryOutsidePlanningWindowIsNotDisplayed) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.observation_grid = make_grid(20, 20, 0.1, -1, -1, 0);
  s.planning_bounds = fmr::Bounds{-1, 1, -1, 1};
  s.planning_resolution = 0.1;
  s.history = {{0.3, 0.3}, {5.0, 5.0}};
  const auto r = fmr::render_map(s, "overview");
  EXPECT_EQ(r.bounds["history_active_columns"].integer(), 2);
  const auto image = decode(r.png);
  const auto outside = pixel_of(r.bounds, 5.0, 5.0);
  if (outside[0] >= 0 && outside[0] < image.width && outside[1] >= 0 && outside[1] < image.height) {
    EXPECT_NE(image.at(outside[0], outside[1]), (std::array<int, 3>{106, 27, 154}));
  }
}

TEST(Render, MissingDisplayFallsBackToExplicitObservationPalette) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  auto obs = make_grid(10, 10, 0.1, -0.5, -0.5, 0);
  set_cell(obs, 0, 0, -1);
  set_cell(obs, 9, 9, 100);
  s.observation_grid = obs;
  const auto r = fmr::render_map(s, "local");
  const auto image = decode(r.png);
  EXPECT_EQ(r.bounds["source_kind"].string(), "current_grid");
  EXPECT_EQ(r.bounds["display_semantics"].string(), "observed_occupancy_waiting_esdf");
  EXPECT_TRUE(image.contains({255, 255, 255}));  // observed free
  EXPECT_TRUE(image.contains({128, 128, 128}));  // unknown
  EXPECT_TRUE(image.contains({0, 0, 0}));        // hit
}

TEST(Render, CircularLocalMasksOutsideDiskAsBackgroundNotFree) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.observation_grid = make_grid(100, 100, 0.5, -25, -25, 0);
  const auto r = fmr::render_map(s, "local", std::nullopt, 640, 25.0, true);
  const auto image = decode(r.png);
  EXPECT_EQ(r.bounds["view_shape"].string(), "circle");
  EXPECT_TRUE(r.bounds["crop_applied"].boolean());
  EXPECT_EQ(r.bounds["circle"]["radius_m"].number(), 25.0);
  const auto corner = pixel_of(r.bounds, 24.0, 24.0);  // inside the square, outside the disk
  EXPECT_EQ(image.at(corner[0], corner[1]), (std::array<int, 3>{235, 235, 235}));
  const auto centre = pixel_of(r.bounds, -1.4, -1.4);  // clear of markers and coordinate grid
  EXPECT_EQ(image.at(centre[0], centre[1]), (std::array<int, 3>{255, 255, 255}));
}

TEST(Render, ReachedGoalStillDrawsGoalMarker) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.target = fmr::Point2{3, 1};
  const auto image = decode(fmr::render_map(s, "overview").png);
  EXPECT_TRUE(image.contains({246, 207, 73}));
}

TEST(Render, PathsStartAndRobotAreColoured) {
  auto s = base_state();
  s.pose = fmr::Pose{-0.7, -0.8, 0.7};
  s.start = fmr::Point2{-1.3, -0.8};
  s.path = {{-1.3, -0.8}, {-0.7, -0.8}};
  s.planned_path = {{-0.7, -0.8}, {-0.7, 0.8}};
  const auto image = decode(fmr::render_map(s, "overview").png);
  for (std::array<int, 3> c : {std::array<int, 3>{67, 173, 244}, {235, 199, 67}, {84, 191, 255}, {87, 224, 156}}) EXPECT_TRUE(image.contains(c));
}

TEST(Render, FractionalGridOriginIsDrawnAtTrueWorldCentre) {
  auto s = base_state();
  s.pose = fmr::Pose{-1, -1, 0};
  s.observation_grid = make_grid(1, 1, 0.4, 1.03, 1.07, 100);
  s.resolution = 0.4;
  const auto r = fmr::render_map(s, "overview");
  const auto image = decode(r.png);
  const auto p = pixel_of(r.bounds, 1.23, 1.27);
  EXPECT_EQ(image.at(p[0], p[1]), (std::array<int, 3>{0, 0, 0}));
}

TEST(Render, ObstacleOnCoordinateGridLineStaysVisible) {
  auto s = base_state();
  s.pose = fmr::Pose{-0.9, -0.9, 0};
  auto obs = make_grid(20, 20, 0.1, -1, -1, 0);
  set_cell(obs, 10, 10, 100);  // centre at (0.05, 0.05), next to the x=0 and y=0 lines
  s.observation_grid = obs;
  const auto r = fmr::render_map(s, "local");
  const auto image = decode(r.png);
  const auto p = pixel_of(r.bounds, 0.05, 0.05);
  EXPECT_EQ(image.at(p[0], p[1]), (std::array<int, 3>{0, 0, 0}));
}

TEST(Render, AllUnknownGridRetainsFullSourceFootprint) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.observation_grid = make_grid(40, 30, 0.1, -2, 4, -1);
  s.resolution = 0.1;
  const auto r = fmr::render_map(s, "local");
  EXPECT_NEAR(r.bounds["source_grid_bounds"]["xmax"].number() - r.bounds["source_grid_bounds"]["xmin"].number(), 4.0, 1e-9);
  EXPECT_EQ(r.bounds["source_grid_width"].integer(), 40);
  EXPECT_EQ(r.bounds["source_grid_stamp_ns"].integer(), 10);
}

TEST(Render, InvalidGridIsIgnoredNotDrawn) {
  auto s = base_state();
  auto bad = make_grid(4, 4, 0.1, 0, 0, 100);
  const_cast<std::vector<std::int8_t>&>(*bad.data).pop_back();  // size mismatch
  s.observation_grid = bad;
  const auto r = fmr::render_map(s, "local");
  EXPECT_FALSE(r.bounds["source_grid_available"].boolean(true));
}

TEST(Inputs, GridGeometryValidation) {
  EXPECT_TRUE(fmr::grid_geometry_valid(2, 2, 0.1, 0, 0, 4));
  EXPECT_FALSE(fmr::grid_geometry_valid(0, 1, 0.1, 0, 0, 0));
  EXPECT_FALSE(fmr::grid_geometry_valid(2, 2, 0.1, 0, 0, 3));
  EXPECT_FALSE(fmr::grid_geometry_valid(1, 1, 0.0, 0, 0, 1));
  EXPECT_FALSE(fmr::grid_geometry_valid(1, 1, std::nan(""), 0, 0, 1));
  EXPECT_FALSE(fmr::grid_geometry_valid(1, 1, 0.1, INFINITY, 0, 1));
  EXPECT_FALSE(fmr::grid_geometry_valid(1, 1, 0.1, 0, 2e6, 1));
  EXPECT_FALSE(fmr::grid_geometry_valid(1000000000U, 1000000000U, 0.1, 0, 0, 0));
}

TEST(Inputs, EsdfValueRange) {
  EXPECT_TRUE(fmr::esdf_values_valid({-1, 0, 1, 91, 100}));
  EXPECT_FALSE(fmr::esdf_values_valid({0, 101}));
  EXPECT_FALSE(fmr::esdf_values_valid({-2}));
}

namespace {
fmr::CloudView cloud_xyf(const std::vector<std::uint8_t>& bytes, std::uint32_t width, std::uint32_t height,
                         std::uint32_t point_step, std::uint32_t row_step) {
  fmr::CloudView c;
  c.width = width; c.height = height; c.point_step = point_step; c.row_step = row_step;
  c.fields = {{"x", 0, fmr::kFloat32, 1}, {"y", 4, fmr::kFloat32, 1}};
  c.data = bytes.data(); c.size = bytes.size();
  return c;
}
void put_f32(std::vector<std::uint8_t>& b, std::size_t at, float v, bool big = false) {
  std::uint8_t t[4];
  std::memcpy(t, &v, 4);
  if (big) std::reverse(t, t + 4);
  std::memcpy(&b[at], t, 4);
}
}  // namespace

TEST(Inputs, OrganizedCloudRowPaddingAndEndianArePreserved) {
  std::vector<std::uint8_t> bytes(2 * 20, 0);  // 2 rows, 2 points of 8 bytes, 4 bytes padding per row
  put_f32(bytes, 0, 1.0f); put_f32(bytes, 4, 2.0f); put_f32(bytes, 8, 3.0f); put_f32(bytes, 12, 4.0f);
  put_f32(bytes, 20, 5.0f); put_f32(bytes, 24, 6.0f); put_f32(bytes, 28, 7.0f); put_f32(bytes, 32, 8.0f);
  std::string error;
  auto points = fmr::decode_xy_cloud(cloud_xyf(bytes, 2, 2, 8, 20), error);
  ASSERT_TRUE(points) << error;
  ASSERT_EQ(points->size(), 4U);
  EXPECT_EQ((*points)[2].x, 5.0);
  EXPECT_EQ((*points)[3].y, 8.0);
  std::vector<std::uint8_t> big(8, 0);
  put_f32(big, 0, 9.5f, true); put_f32(big, 4, -1.5f, true);
  auto view = cloud_xyf(big, 1, 1, 8, 8);
  view.is_bigendian = true;
  points = fmr::decode_xy_cloud(view, error);
  ASSERT_TRUE(points) << error;
  EXPECT_EQ((*points)[0].x, 9.5);
  EXPECT_EQ((*points)[0].y, -1.5);
}

TEST(Inputs, InvalidCloudRejectsTheWholeMessage) {
  std::string error;
  std::vector<std::uint8_t> bytes(16, 0);
  put_f32(bytes, 0, 1.0f); put_f32(bytes, 4, 1.0f); put_f32(bytes, 8, std::nanf("")); put_f32(bytes, 12, 1.0f);
  EXPECT_FALSE(fmr::decode_xy_cloud(cloud_xyf(bytes, 2, 1, 8, 16), error));  // NaN in the second point
  EXPECT_EQ(error, "invalid history cloud coordinate");
  put_f32(bytes, 8, 2e6f);
  EXPECT_FALSE(fmr::decode_xy_cloud(cloud_xyf(bytes, 2, 1, 8, 16), error));  // beyond the numeric guard
  put_f32(bytes, 8, 2.0f);
  EXPECT_TRUE(fmr::decode_xy_cloud(cloud_xyf(bytes, 2, 1, 8, 16), error));
  EXPECT_FALSE(fmr::decode_xy_cloud(cloud_xyf(bytes, 2, 1, 8, 15), error));  // row_step < width*point_step
  EXPECT_FALSE(fmr::decode_xy_cloud(cloud_xyf(bytes, 2, 1, 8, 17), error));  // data size mismatch
  auto missing = cloud_xyf(bytes, 2, 1, 8, 16);
  missing.fields.pop_back();
  EXPECT_FALSE(fmr::decode_xy_cloud(missing, error));
  EXPECT_EQ(error, "missing history cloud XY fields");
  auto duplicate = cloud_xyf(bytes, 2, 1, 8, 16);
  duplicate.fields.push_back({"x", 4, fmr::kFloat32, 1});
  EXPECT_FALSE(fmr::decode_xy_cloud(duplicate, error));
  auto wrong_type = cloud_xyf(bytes, 2, 1, 8, 16);
  wrong_type.fields[0].datatype = 5;  // INT32
  EXPECT_FALSE(fmr::decode_xy_cloud(wrong_type, error));
  auto overflow = cloud_xyf(bytes, 2, 1, 8, 16);
  overflow.fields[1].offset = 6;  // y would run past point_step
  EXPECT_FALSE(fmr::decode_xy_cloud(overflow, error));
}

TEST(Inputs, EmptyCloudNeedsNoFields) {
  fmr::CloudView empty;
  std::string error;
  auto points = fmr::decode_xy_cloud(empty, error);
  ASSERT_TRUE(points) << error;
  EXPECT_TRUE(points->empty());
}

TEST(PathThinner, KeepsOnlySamplesAfterSpacingAndBoundsLongRuns) {
  fmr::PathThinner thinner(0.1, 16);
  EXPECT_TRUE(thinner.add({0, 0, 0, 1}));
  EXPECT_FALSE(thinner.add({0.05, 0, 0, 2}));  // standing still adds nothing
  EXPECT_TRUE(thinner.add({0.11, 0, 0, 3}));
  for (int i = 2; i < 400; ++i) thinner.add({0.11 + 0.1 * i, 0, 0, i + 2});
  EXPECT_LE(thinner.samples().size(), 16U);
  EXPECT_GT(thinner.spacing(), 0.1);
  // The newest kept sample is the most recent accepted one and order is preserved.
  for (std::size_t i = 1; i < thinner.samples().size(); ++i) EXPECT_GT(thinner.samples()[i].stamp_ns, thinner.samples()[i - 1].stamp_ns);
  EXPECT_NEAR(thinner.samples().front().x, 0.0, 1e-12);
  thinner.clear();
  EXPECT_TRUE(thinner.samples().empty());
  EXPECT_DOUBLE_EQ(thinner.spacing(), 0.1);
}

TEST(RenderWaypoints, OrderedMarkersShowActivePointAndKeepTheTrueFinal) {
  auto s = base_state();
  s.pose = fmr::Pose{-4, -4, 0};
  s.start = fmr::Point2{-4, -5};
  s.target = fmr::Point2{1, 2};  // The manager's execution target is WP1.
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":17,"active_id":"first","active_goal_id":"first-goal","has_final":true,
    "intermediates":[
      {"waypoint_id":"first","goal_id":"first-goal","x":1,"y":2,"status":"tracking"},
      {"waypoint_id":"second","goal_id":"second-goal","x":5,"y":4,"status":"queued"},
      {"waypoint_id":"third","goal_id":"third-goal","x":6,"y":-1,"status":"queued"}],
    "final_goal":{"waypoint_id":"destination","goal_id":"final-goal","x":9,"y":8,"status":"queued"}
  })");
  const auto r = fmr::render_map(s, "overview");
  const auto image = decode(r.png);
  const auto first = pixel_of(r.bounds, 1, 2);
  const auto second = pixel_of(r.bounds, 5, 4);
  const auto third = pixel_of(r.bounds, 6, -1);
  const auto final = pixel_of(r.bounds, 9, 8);
  EXPECT_EQ(image.at(first[0], first[1]), (std::array<int, 3>{230, 120, 0}));
  EXPECT_EQ(image.at(second[0], second[1]), (std::array<int, 3>{125, 70, 190}));
  EXPECT_EQ(image.at(third[0], third[1]), (std::array<int, 3>{125, 70, 190}));
  EXPECT_EQ(image.at(final[0], final[1]), (std::array<int, 3>{246, 207, 73}));
  const auto& markers = r.bounds["waypoint_markers"].items();
  ASSERT_EQ(markers.size(), 3U);
  const std::array<std::string, 3> ids = {"first", "second", "third"};
  for (std::size_t i = 0; i < markers.size(); ++i) {
    EXPECT_EQ(markers[i]["waypoint_id"].string(), ids[i]);
    EXPECT_EQ(markers[i]["order"].integer(), static_cast<std::int64_t>(i + 1));
    EXPECT_EQ(markers[i]["label"].string(), "WP" + std::to_string(i + 1));
    EXPECT_EQ(markers[i]["active"].boolean(), i == 0);
    EXPECT_TRUE(markers[i]["in_view"].boolean());
  }
  EXPECT_EQ(markers[0]["goal_id"].string(), "first-goal");
  EXPECT_EQ(markers[0]["status"].string(), "tracking");
  EXPECT_EQ(markers[1]["status"].string(), "queued");
  EXPECT_EQ(r.bounds["waypoint_queue_revision"].integer(), 17);
  EXPECT_EQ(r.bounds["queue_final_goal"]["waypoint_id"].string(), "destination");
  EXPECT_EQ(r.bounds["queue_final_goal"]["x"].number(), 9);
  EXPECT_EQ(r.bounds["queue_final_goal"]["y"].number(), 8);
  EXPECT_FALSE(r.bounds["queue_final_goal"]["active"].boolean(true));
  EXPECT_TRUE(r.bounds["queue_final_goal"]["in_view"].boolean());
}

TEST(RenderWaypoints, OverviewIncludesFarQueuedPointsAndFinalBeyondThePlanningWindow) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.planning_bounds = fmr::Bounds{-5, 5, -5, 5};
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":3,"active_goal_id":"next-goal","has_final":true,
    "intermediates":[
      {"waypoint_id":"next","goal_id":"next-goal","x":-80,"y":-45,"status":"accepted"},
      {"waypoint_id":"later","goal_id":"later-goal","x":120,"y":35,"status":"queued"}],
    "final_goal":{"waypoint_id":"destination","goal_id":"final-goal","x":150,"y":90}
  })");
  const auto r = fmr::render_map(s, "overview");
  EXPECT_LT(r.bounds["xmin"].number(), -80);
  EXPECT_GT(r.bounds["xmax"].number(), 150);
  EXPECT_LT(r.bounds["ymin"].number(), -45);
  EXPECT_GT(r.bounds["ymax"].number(), 90);
  const auto& markers = r.bounds["waypoint_markers"].items();
  ASSERT_EQ(markers.size(), 2U);
  EXPECT_EQ(markers[0]["waypoint_id"].string(), "next");
  EXPECT_EQ(markers[1]["waypoint_id"].string(), "later");
  EXPECT_TRUE(markers[0]["active"].boolean());  // active_goal_id also identifies execution.
  EXPECT_TRUE(markers[0]["in_view"].boolean());
  EXPECT_TRUE(markers[1]["in_view"].boolean());
  EXPECT_TRUE(r.bounds["queue_final_goal"]["in_view"].boolean());
}

TEST(RenderWaypoints, CircularLocalViewKeepsItsRadiusAndReportsOffCirclePoints) {
  auto s = base_state();
  s.pose = fmr::Pose{0, 0, 0};
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":4,"active_id":"outside","has_final":true,
    "intermediates":[
      {"waypoint_id":"inside","goal_id":"inside-goal","x":-12,"y":0,"status":"queued"},
      {"waypoint_id":"outside","goal_id":"outside-goal","x":20,"y":20,"status":"tracking"}],
    "final_goal":{"waypoint_id":"destination","goal_id":"final-goal","x":-30,"y":0}
  })");
  const auto r = fmr::render_map(s, "local", std::nullopt, 640, 25.0, true);
  EXPECT_DOUBLE_EQ(r.bounds["xmin"].number(), -25);
  EXPECT_DOUBLE_EQ(r.bounds["xmax"].number(), 25);
  EXPECT_DOUBLE_EQ(r.bounds["ymin"].number(), -25);
  EXPECT_DOUBLE_EQ(r.bounds["ymax"].number(), 25);
  const auto& markers = r.bounds["waypoint_markers"].items();
  ASSERT_EQ(markers.size(), 2U);
  EXPECT_TRUE(markers[0]["in_view"].boolean());
  EXPECT_FALSE(markers[1]["in_view"].boolean(true));
  EXPECT_TRUE(markers[1]["active"].boolean());
  EXPECT_FALSE(r.bounds["queue_final_goal"]["in_view"].boolean(true));
  const auto image = decode(r.png);
  const auto inside = pixel_of(r.bounds, -12, 0);
  const auto outside = pixel_of(r.bounds, 20, 20);  // In the square, outside the circle.
  EXPECT_EQ(image.at(inside[0], inside[1]), (std::array<int, 3>{125, 70, 190}));
  EXPECT_NE(image.at(outside[0], outside[1]), (std::array<int, 3>{230, 120, 0}));
}

TEST(RenderWaypoints, ReplacingTheSnapshotRemovesOldPointsAndEmptyQueueKeepsLegacyOutput) {
  auto s = base_state();
  s.pose = fmr::Pose{-15, -15, 0};
  s.display_grid = make_grid(40, 40, 1, -20, -20, 1);
  const auto background = decode(fmr::render_map(s, "local").png);
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":1,"active_id":"old","has_final":true,
    "intermediates":[{"waypoint_id":"old","goal_id":"old-goal","x":0,"y":5}],
    "final_goal":{"waypoint_id":"destination","goal_id":"final-goal","x":10,"y":10}
  })");
  const auto first = fmr::render_map(s, "local");
  const auto old_pixel = pixel_of(first.bounds, 0, 5);
  EXPECT_EQ(decode(first.png).at(old_pixel[0], old_pixel[1]), (std::array<int, 3>{230, 120, 0}));
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":2,"active_id":"replacement","has_final":true,
    "intermediates":[{"waypoint_id":"replacement","goal_id":"new-goal","x":5,"y":7}],
    "final_goal":{"waypoint_id":"destination","goal_id":"final-goal","x":10,"y":10}
  })");
  const auto replacement = fmr::render_map(s, "local");
  const auto& markers = replacement.bounds["waypoint_markers"].items();
  ASSERT_EQ(markers.size(), 1U);
  EXPECT_EQ(markers[0]["waypoint_id"].string(), "replacement");
  const auto image = decode(replacement.png);
  EXPECT_EQ(image.at(old_pixel[0], old_pixel[1]), background.at(old_pixel[0], old_pixel[1]));
  const auto new_pixel = pixel_of(replacement.bounds, 5, 7);
  EXPECT_EQ(image.at(new_pixel[0], new_pixel[1]), (std::array<int, 3>{230, 120, 0}));
  s.waypoint_queue = fmr::Json::parse(R"({"revision":3,"intermediates":[],"has_final":false,"final_goal":null})");
  const auto empty = fmr::render_map(s, "local");
  EXPECT_TRUE(empty.bounds["waypoint_markers"].is_null());
  EXPECT_TRUE(empty.bounds["waypoint_queue_revision"].is_null());
  s.waypoint_queue = fmr::Json();
  const auto legacy = fmr::render_map(s, "local");
  EXPECT_EQ(empty.png, legacy.png);
  EXPECT_EQ(empty.bounds.dump(), legacy.bounds.dump());
}

TEST(RenderWaypoints, StagedIntermediatesHaveNoInventedFinalMarker) {
  auto s = base_state();
  s.pose = fmr::Pose{-5, -5, 0};
  s.target = fmr::Point2{3, 4};  // A stale/legacy target must not become a fake final.
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":8,"active_id":null,"active_goal_id":null,"has_final":false,"final_goal":null,
    "intermediates":[{"waypoint_id":"staged","goal_id":"staged-goal","x":3,"y":4,"status":"queued"}]
  })");
  const auto r = fmr::render_map(s, "overview");
  const auto image = decode(r.png);
  const auto staged = pixel_of(r.bounds, 3, 4);
  EXPECT_EQ(image.at(staged[0], staged[1]), (std::array<int, 3>{125, 70, 190}));
  EXPECT_FALSE(image.contains({246, 207, 73}));
  ASSERT_EQ(r.bounds["waypoint_markers"].items().size(), 1U);
  EXPECT_FALSE(r.bounds["waypoint_markers"].items()[0]["active"].boolean(true));
  EXPECT_TRUE(r.bounds["queue_final_goal"].is_null());
}

TEST(RenderWaypoints, InvalidCoordinatesAreIgnoredWithoutChangingOtherPoints) {
  auto s = base_state();
  s.pose = fmr::Pose{-5, -5, 0};
  s.waypoint_queue = fmr::Json::parse(R"({
    "revision":9,"active_id":"good","has_final":true,
    "intermediates":[
      {"waypoint_id":"text","x":"3","y":4},
      {"waypoint_id":"oversize","x":2000000,"y":0},
      {"waypoint_id":"good","goal_id":"good-goal","x":3,"y":4,"status":"tracking"}],
    "final_goal":{"waypoint_id":"bad-final","x":false,"y":1}
  })");
  const auto r = fmr::render_map(s, "overview");
  const auto& markers = r.bounds["waypoint_markers"].items();
  ASSERT_EQ(markers.size(), 1U);
  EXPECT_EQ(markers[0]["waypoint_id"].string(), "good");
  EXPECT_TRUE(markers[0]["active"].boolean());
  EXPECT_TRUE(r.bounds["queue_final_goal"].is_null());
  EXPECT_LT(r.bounds["xmax"].number(), 100);
  const auto image = decode(r.png);
  const auto p = pixel_of(r.bounds, 3, 4);
  EXPECT_EQ(image.at(p[0], p[1]), (std::array<int, 3>{230, 120, 0}));
}

TEST(RenderWaypoints, NonFiniteCoordinatesAreIgnoredAndInputIsLimitedToFourSlots) {
  auto s = base_state();
  s.pose = fmr::Pose{-5, -5, 0};
  auto queue = fmr::Json::object();
  queue.set("revision", 10);
  queue.set("has_final", false);
  auto points = fmr::Json::array();
  for (const double x : std::array<double, 5>{std::nan(""), INFINITY, -INFINITY, 3.0, 5000.0}) {
    auto point = fmr::Json::object();
    point.set("x", x); point.set("y", 4.0);
    point.set("waypoint_id", "point");
    points.push(std::move(point));
  }
  queue.set("intermediates", std::move(points));
  s.waypoint_queue = std::move(queue);
  const auto r = fmr::render_map(s, "overview");
  const auto& markers = r.bounds["waypoint_markers"].items();
  ASSERT_EQ(markers.size(), 1U);
  EXPECT_DOUBLE_EQ(markers[0]["x"].number(), 3.0);
  EXPECT_DOUBLE_EQ(markers[0]["y"].number(), 4.0);
  EXPECT_LT(r.bounds["xmax"].number(), 100);
}
