// Fusion map renderer node.
//
// Renders the two 2D map views (overview and local top-down) that the Python
// navigation_manager used to rasterise in-process. The manager's GIL and state
// lock therefore no longer wait on pixel work, and the append-only travelled
// path is thinned here instead of being re-serialised by rclpy every second.
//
// Data flow (all in the fixed `map` frame, metres, ROS time):
//   /g1/navigation/state (manager JSON)  -> session, pose, start, goal
//   /esdf_map, /g1/navigation/local_grid -> display and observation grids
//   /static_history_obstacles            -> upstream XYZ history projected to XY
//   /dynamic_obstacles                  -> current upstream obstacle XY snapshot
//   /sdf_map                             -> planning window geometry
//   /g1/navigation/active_path           -> planned route
// Outputs:
//   /g1/navigation/map/{overview,local}/compressed  PNG, latched
//   /g1/navigation/map/views                        JSON: session, sequence, per-view
//                                                   bounds and ages, and the same PNGs as
//                                                   base64 so image and geometry stay paired
//   /g1/navigation/travelled_path                   thinned Path, latched
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sdf_interfaces/msg/sdf_map.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>

#include "fusion_map_renderer/inputs.hpp"
#include "fusion_map_renderer/render.hpp"

namespace fmr = fusion_map_renderer;
using std::placeholders::_1;

namespace {

using fmr::kMaxCoordinate;

std::int64_t stamp_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<std::int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

bool valid_stamp(const builtin_interfaces::msg::Time& t) { return t.sec >= 0 && t.nanosec < 1000000000U; }

std::string base64(const std::vector<std::uint8_t>& data) {
  static const char* alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((data.size() + 2) / 3 * 4);
  for (std::size_t i = 0; i < data.size(); i += 3) {
    const std::uint32_t chunk = (data[i] << 16) | (i + 1 < data.size() ? data[i + 1] << 8 : 0) | (i + 2 < data.size() ? data[i + 2] : 0);
    out += alphabet[(chunk >> 18) & 63];
    out += alphabet[(chunk >> 12) & 63];
    out += i + 1 < data.size() ? alphabet[(chunk >> 6) & 63] : '=';
    out += i + 2 < data.size() ? alphabet[chunk & 63] : '=';
  }
  return out;
}

// Only an axis-aligned, unit origin matches the pixel geometry of the renderer.
bool axis_aligned_origin(const geometry_msgs::msg::Quaternion& q) {
  return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
         std::abs(q.x) + std::abs(q.y) + std::abs(q.z) <= 1e-8 && std::abs(std::abs(q.w) - 1.0) <= 1e-8;
}

}  // namespace

class FusionMapRenderer : public rclcpp::Node {
 public:
  FusionMapRenderer() : Node("fusion_map_renderer") {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = "Map snapshot rendering rate in Hz; finite and positive, startup only.";
    snapshot_hz_ = declare_parameter("snapshot_hz", 1.0, d);
    d.description = "Half-width in metres of the local top-down viewport; finite and positive, startup only.";
    local_radius_m_ = declare_parameter("local_view_radius_m", 8.0, d);
    d.description = "Pixel height of the local view canvas, at least 240; startup only.";
    local_height_px_ = static_cast<int>(declare_parameter("local_view_image_height_px", 960, d));
    d.description = "Minimum distance in metres between kept travelled-path samples.";
    path_spacing_m_ = declare_parameter("travelled_path_min_spacing_m", 0.1, d);
    d.description = "Maximum kept travelled-path samples; when full every second sample is dropped and spacing doubles.";
    path_capacity_ = static_cast<std::size_t>(declare_parameter("travelled_path_capacity", 20000, d));
    d.description = "Travelled path publication rate in Hz; the Path is only sent when it changed.";
    path_hz_ = declare_parameter("travelled_path_publish_hz", 0.5, d);
    if (!std::isfinite(snapshot_hz_) || snapshot_hz_ <= 0 || !std::isfinite(local_radius_m_) || local_radius_m_ <= 0 ||
        local_height_px_ < 240 || !std::isfinite(path_spacing_m_) || path_spacing_m_ <= 0 || path_capacity_ < 16 ||
        !std::isfinite(path_hz_) || path_hz_ <= 0) {
      throw std::invalid_argument("invalid fusion_map_renderer parameters");
    }
    thinner_ = fmr::PathThinner(path_spacing_m_, path_capacity_);

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    overview_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("/g1/navigation/map/overview/compressed", latched);
    local_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("/g1/navigation/map/local/compressed", latched);
    views_pub_ = create_publisher<std_msgs::msg::String>("/g1/navigation/map/views", latched);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/g1/navigation/travelled_path", latched);

    state_sub_ = create_subscription<std_msgs::msg::String>("/g1/navigation/state", latched, std::bind(&FusionMapRenderer::on_state, this, _1));
    esdf_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("/esdf_map", latched, std::bind(&FusionMapRenderer::on_esdf, this, _1));
    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("/g1/navigation/local_grid", rclcpp::SensorDataQoS(), std::bind(&FusionMapRenderer::on_grid, this, _1));
    history_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/static_history_obstacles", latched, std::bind(&FusionMapRenderer::on_history, this, _1));
    // map_bridge publishes the current cloud with best-effort, volatile sensor QoS.
    dynamic_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles", rclcpp::SensorDataQoS().keep_last(1), std::bind(&FusionMapRenderer::on_dynamic, this, _1));
    sdf_sub_ = create_subscription<sdf_interfaces::msg::SdfMap>("/sdf_map", latched, std::bind(&FusionMapRenderer::on_sdf, this, _1));
    plan_sub_ = create_subscription<nav_msgs::msg::Path>("/g1/navigation/active_path", 1, std::bind(&FusionMapRenderer::on_plan, this, _1));

    render_timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / snapshot_hz_)),
                                      std::bind(&FusionMapRenderer::render, this));
    path_timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / path_hz_)),
                                    std::bind(&FusionMapRenderer::publish_path, this));
    RCLCPP_INFO(get_logger(), "fusion_map_renderer ready: %.2f Hz views, local radius %.1f m, path spacing %.2f m capacity %zu",
                snapshot_hz_, local_radius_m_, path_spacing_m_, path_capacity_);
  }

 private:
  // The manager owns navigation state; this node only mirrors what it draws.
  void on_state(const std_msgs::msg::String::ConstSharedPtr msg) {
    fmr::Json state;
    try {
      state = fmr::Json::parse(msg->data);
    } catch (const std::exception& error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring invalid navigation state: %s", error.what());
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string session = state["map_session_id"].string();
    if (session != session_) {
      // A new map session is a new coordinate system: nothing from the old one may be drawn.
      session_ = session;
      thinner_.clear();
      path_dirty_ = true;
      last_pose_stamp_ = 0;
      planned_.clear();
    }
    const auto& pose = state["pose"];
    pose_.reset();
    if (pose.is_object() && pose["x"].is_number() && pose["y"].is_number() && pose["yaw"].is_number()) {
      pose_ = fmr::Pose{pose["x"].number(), pose["y"].number(), pose["yaw"].number()};
    }
    start_.reset();
    const auto& start = state["start"];
    if (start.is_object() && start["x"].is_number() && start["y"].is_number()) start_ = fmr::Point2{start["x"].number(), start["y"].number()};
    // Same priority as the manager: pending, then active, then the latest goal.
    target_.reset();
    waypoint_queue_ = state["waypoint_queue"];
    has_live_goal_ = state["pending_goal"].is_object() || state["active_goal"].is_object();
    for (const char* key : {"pending_goal", "active_goal", "last_goal"}) {
      const auto& goal = state[key];
      if (goal.is_object() && goal["x"].is_number() && goal["y"].is_number()) {
        target_ = fmr::Point2{goal["x"].number(), goal["y"].number()};
        break;
      }
    }
    const std::int64_t pose_stamp = state["pose_stamp_ns"].integer();
    if (pose_ && pose_stamp > last_pose_stamp_) {
      last_pose_stamp_ = pose_stamp;
      if (thinner_.add({pose_->x, pose_->y, pose_->yaw, pose_stamp})) path_dirty_ = true;
    }
    const auto& bounds = state["planning_bounds_m"];
    planning_bounds_.reset();
    if (bounds.is_object()) {
      planning_bounds_ = fmr::Bounds{bounds["xmin"].number(), bounds["xmax"].number(), bounds["ymin"].number(), bounds["ymax"].number()};
    }
  }

  void on_esdf(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
    auto grid = to_grid(*msg, msg);
    if (!grid) return;
    // Display-only clearance codes are 0..100; reject frames with out-of-range values.
    if (!fmr::esdf_values_valid(msg->data)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (display_ && grid->stamp_ns < display_->stamp_ns) return;
    display_ = *grid;
    display_received_ = std::chrono::steady_clock::now();
  }

  void on_grid(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
    auto grid = to_grid(*msg, msg);
    if (!grid || grid->stamp_ns <= 0) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (observation_ && grid->stamp_ns <= observation_->stamp_ns) return;
    observation_ = *grid;
  }

  std::optional<fmr::Grid> to_grid(const nav_msgs::msg::OccupancyGrid& msg, const nav_msgs::msg::OccupancyGrid::ConstSharedPtr& owner) const {
    const auto& info = msg.info;
    if (msg.header.frame_id != "map" || !valid_stamp(msg.header.stamp) || !axis_aligned_origin(info.origin.orientation)) return std::nullopt;
    if (!fmr::grid_geometry_valid(info.width, info.height, info.resolution, info.origin.position.x,
                                  info.origin.position.y, msg.data.size())) return std::nullopt;
    fmr::Grid grid;
    grid.width = static_cast<int>(info.width);
    grid.height = static_cast<int>(info.height);
    grid.resolution = info.resolution;
    grid.origin_x = info.origin.position.x;
    grid.origin_y = info.origin.position.y;
    grid.stamp_ns = stamp_ns(msg.header.stamp);
    // Alias the message storage; no copy of up to 36M cells.
    grid.data = std::shared_ptr<const std::vector<std::int8_t>>(owner, &msg.data);
    return grid;
  }

  // Both obstacle topics are full upstream snapshots, not incrementally accumulated points.
  // Any malformed layout or coordinate rejects the whole cloud.
  std::optional<std::vector<fmr::Point2>> decode_obstacles(
      const sensor_msgs::msg::PointCloud2& msg, const char* layer) {
    if (msg.header.frame_id != "map" || !valid_stamp(msg.header.stamp)) return std::nullopt;
    const std::int64_t source = stamp_ns(msg.header.stamp);
    if (source > now().nanoseconds() + 50000000) return std::nullopt;
    fmr::CloudView cloud;
    cloud.width = msg.width;
    cloud.height = msg.height;
    cloud.point_step = msg.point_step;
    cloud.row_step = msg.row_step;
    cloud.is_bigendian = msg.is_bigendian;
    cloud.data = msg.data.data();
    cloud.size = msg.data.size();
    for (const auto& field : msg.fields) cloud.fields.push_back({field.name, field.offset, field.datatype, field.count});
    std::string error;
    auto decoded = fmr::decode_xy_cloud(cloud, error);
    if (!decoded) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Rejecting upstream %s cloud: %s", layer, error.c_str());
    }
    return decoded;
  }

  void on_history(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    auto decoded = decode_obstacles(*msg, "history");
    if (!decoded) return;
    const std::int64_t source = stamp_ns(msg->header.stamp);
    std::vector<fmr::Point2> points = std::move(*decoded);
    std::lock_guard<std::mutex> lock(mutex_);
    // Equal stamps are valid: map_bridge can move its window without a new sensor frame.
    if (source < history_stamp_ns_ && (source != 0 || !points.empty())) return;
    history_ = std::move(points);
    history_stamp_ns_ = source;
    history_received_ = std::chrono::steady_clock::now();
  }

  void on_dynamic(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    auto decoded = decode_obstacles(*msg, "current obstacle");
    if (!decoded) return;
    const std::int64_t source = stamp_ns(msg->header.stamp);
    std::lock_guard<std::mutex> lock(mutex_);
    // Equal stamps may accompany a changed rolling window. A zero-stamped empty
    // snapshot explicitly clears a reset map, as on the history topic.
    if (source < dynamic_stamp_ns_ && (source != 0 || !decoded->empty())) return;
    dynamic_ = std::move(*decoded);
    dynamic_stamp_ns_ = source;
    dynamic_received_ = std::chrono::steady_clock::now();
  }

  void on_sdf(const sdf_interfaces::msg::SdfMap::ConstSharedPtr msg) {
    if (msg->header.frame_id != "map") return;
    const std::int64_t stamp = stamp_ns(msg->header.stamp);
    const double width = msg->map_size.x, height = msg->map_size.y;
    if (!(width > 0 && height > 0 && width * height <= 36000000.0 && std::isfinite(msg->scale) && msg->scale > 0 &&
          std::isfinite(msg->origin.x) && std::isfinite(msg->origin.y)) || stamp <= 0) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (stamp < planning_stamp_ns_) return;
    planning_stamp_ns_ = stamp;
    planning_resolution_ = msg->scale;
  }

  void on_plan(const nav_msgs::msg::Path::ConstSharedPtr msg) {
    if (msg->header.frame_id != "map") return;
    std::vector<fmr::Point2> route;
    route.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
      const double x = pose.pose.position.x, y = pose.pose.position.y;
      if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x) > kMaxCoordinate || std::abs(y) > kMaxCoordinate) return;
      route.push_back({x, y});
    }
    std::lock_guard<std::mutex> lock(mutex_);
    planned_ = std::move(route);
  }

  void render() {
    fmr::RenderState state;
    std::chrono::steady_clock::time_point history_received, display_received, dynamic_received;
    std::int64_t display_stamp = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (session_.empty()) return;  // nothing to draw before the manager publishes state
      state.session_id = session_;
      state.pose = pose_;
      state.start = start_;
      state.target = target_;
      state.waypoint_queue = waypoint_queue_;
      for (const auto& s : thinner_.samples()) state.path.push_back({s.x, s.y});
      // The planned route is only meaningful while a goal is live.
      if (has_live_goal_) state.planned_path = planned_;
      state.observation_grid = observation_;
      state.display_grid = display_;
      state.planning_bounds = planning_bounds_;
      state.planning_resolution = planning_resolution_;
      state.planning_map_stamp_ns = planning_stamp_ns_;
      state.history = history_;
      state.history_stamp_ns = history_stamp_ns_;
      state.dynamic = dynamic_;
      state.dynamic_stamp_ns = dynamic_stamp_ns_;
      if (observation_ && fmr::grid_is_valid(*observation_)) state.resolution = observation_->resolution;
      history_received = history_received_;
      display_received = display_received_;
      dynamic_received = dynamic_received_;
      display_stamp = display_ ? display_->stamp_ns : 0;
    }
    const auto started = std::chrono::steady_clock::now();
    const std::int64_t now_ns = now().nanoseconds();
    auto age_since = [&](std::chrono::steady_clock::time_point t) -> fmr::Json {
      if (t == std::chrono::steady_clock::time_point{}) return fmr::Json();
      return fmr::Json(std::max(0.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count()));
    };
    fmr::Json views = fmr::Json::object();
    views.set("sequence", static_cast<std::int64_t>(++sequence_));
    views.set("session_id", state.session_id);
    views.set("rendered_stamp_ns", now_ns);
    fmr::Json images = fmr::Json::object();
    for (const std::string view : {"overview", "local"}) {
      fmr::RenderResult result;
      try {
        result = view == "local" ? fmr::render_map(state, view, std::nullopt, local_height_px_, local_radius_m_)
                                 : fmr::render_map(state, view);
      } catch (const std::exception& error) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Rendering %s failed: %s", view.c_str(), error.what());
        views.set(view + "_error", error.what());
        continue;
      }
      auto bounds = result.bounds;
      bounds.set("history_source_age_s", state.history_stamp_ns ? fmr::Json((now_ns - state.history_stamp_ns) / 1e9) : fmr::Json());
      bounds.set("history_received_age_s", age_since(history_received));
      bounds.set("display_source_age_s", display_stamp ? fmr::Json((now_ns - display_stamp) / 1e9) : fmr::Json());
      bounds.set("display_received_age_s", age_since(display_received));
      bounds.set("dynamic_source_age_s", state.dynamic_stamp_ns ? fmr::Json((now_ns - state.dynamic_stamp_ns) / 1e9) : fmr::Json());
      bounds.set("dynamic_received_age_s", age_since(dynamic_received));
      sensor_msgs::msg::CompressedImage image;
      image.header.frame_id = "map";
      image.format = "png";
      const std::int64_t source_stamp = bounds["source_grid_stamp_ns"].integer(0);
      image.header.stamp.sec = static_cast<int32_t>(source_stamp / 1000000000LL);
      image.header.stamp.nanosec = static_cast<uint32_t>(source_stamp % 1000000000LL);
      images.set(view, base64(result.png));
      image.data = std::move(result.png);
      (view == "local" ? local_pub_ : overview_pub_)->publish(image);
      views.set(view, std::move(bounds));
    }
    views.set("images", std::move(images));
    views.set("render_ms", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
    std_msgs::msg::String out;
    out.data = views.dump();
    views_pub_->publish(out);
  }

  void publish_path() {
    nav_msgs::msg::Path path;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!path_dirty_) return;
      path_dirty_ = false;
      path.header.frame_id = "map";
      path.header.stamp = now();
      for (const auto& s : thinner_.samples()) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.header.stamp.sec = static_cast<int32_t>(s.stamp_ns / 1000000000LL);
        pose.header.stamp.nanosec = static_cast<uint32_t>(s.stamp_ns % 1000000000LL);
        pose.pose.position.x = s.x;
        pose.pose.position.y = s.y;
        pose.pose.orientation.z = std::sin(s.yaw / 2);
        pose.pose.orientation.w = std::cos(s.yaw / 2);
        path.poses.push_back(pose);
      }
    }
    path_pub_->publish(path);
  }

  double snapshot_hz_{}, local_radius_m_{}, path_spacing_m_{}, path_hz_{};
  int local_height_px_{};
  std::size_t path_capacity_{};

  std::mutex mutex_;
  std::string session_;
  std::optional<fmr::Pose> pose_;
  std::optional<fmr::Point2> start_, target_;
  fmr::Json waypoint_queue_;
  bool has_live_goal_{false}, path_dirty_{false};
  std::int64_t last_pose_stamp_{0};
  fmr::PathThinner thinner_{0.1, 20000};
  std::vector<fmr::Point2> planned_, history_;
  std::optional<std::vector<fmr::Point2>> dynamic_;
  std::optional<fmr::Grid> observation_, display_;
  std::optional<fmr::Bounds> planning_bounds_;
  double planning_resolution_{0};
  std::int64_t planning_stamp_ns_{0}, history_stamp_ns_{0}, dynamic_stamp_ns_{0};
  std::chrono::steady_clock::time_point history_received_{}, display_received_{}, dynamic_received_{};
  std::uint64_t sequence_{0};

  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr overview_pub_, local_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr views_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr esdf_sub_, grid_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr history_sub_, dynamic_sub_;
  rclcpp::Subscription<sdf_interfaces::msg::SdfMap>::SharedPtr sdf_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::TimerBase::SharedPtr render_timer_, path_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  // The executor only keeps a weak reference: main must own the node for its lifetime.
  const auto node = std::make_shared<FusionMapRenderer>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
