// Bounded capture of original registered returns. Classification runs on the workstation.
// Output is a single atomically linked file; convert_region_capture.py documents the wire format.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <point_lio_enhance/msg/lio_info.hpp>
#include <g1_spatial_memory/msg/memory_pose.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <unistd.h>

namespace {
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Health = point_lio_enhance::msg::LioInfo;
using Session = g1_spatial_memory::msg::MemoryPose;
using Pose = std::array<double, 7>;
using Clock = std::chrono::steady_clock;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
std::string hex_gid(const uint8_t* data) {
  constexpr char digits[] = "0123456789abcdef";
  std::string text;
  for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    text += digits[data[i] >> 4];
    text += digits[data[i] & 15];
  }
  return text;
}
enum Stream { cloud, odom, health, session };
const std::array<std::string, 4> topics{"/cloud_registered", "/Odometry_to_base_link",
  "/point_lio_enhance/lio_info", "/spatial_memory/pose"};
constexpr int64_t second_ns = 1000000000;

void require(bool ok, const std::string& reason) {
  if (!ok) throw std::runtime_error(reason);
}

struct Options {
  std::filesystem::path output;
  double seconds;
  unsigned limit;
  uint64_t session;
  std::array<double, 6> box;
};

double number(const char* arg) {
  size_t used = 0;
  double value = std::stod(arg, &used);
  require(used == std::strlen(arg) && std::isfinite(value), "invalid number");
  return value;
}

uint64_t integer(const char* arg) {
  const std::string s(arg);
  require(!s.empty() && s.find_first_not_of("0123456789") == std::string::npos, "invalid integer");
  return std::stoull(s);
}

Options parse(int argc, char** argv) {
  require(argc == 11, "usage: observe_region OUTPUT.roi SECONDS MAX_POINTS EXPECTED_SESSION xmin ymin zmin xmax ymax zmax");
  const auto limit = integer(argv[3]);
  require(limit >= 1 && limit <= 400000, "point limit must be 1..400000");
  Options o{argv[1], number(argv[2]), static_cast<unsigned>(limit), integer(argv[4]), {}};
  require(o.seconds >= 3 && o.seconds <= 45 && o.session != 0, "seconds must be 3..45 and map session nonzero");
  for (size_t i = 0; i < o.box.size(); ++i) o.box[i] = number(argv[5+i]);
  for (size_t i = 0; i < 3; ++i) require(o.box[i] < o.box[i+3], "invalid map box");
  require(!std::filesystem::exists(o.output), "output exists");
  return o;
}

Pose validated_pose(const geometry_msgs::msg::Pose& p) {
  Pose result{p.position.x, p.position.y, p.position.z, p.orientation.x,
              p.orientation.y, p.orientation.z, p.orientation.w};
  double squared = 0.;
  for (size_t i = 0; i < result.size(); ++i) {
    require(std::isfinite(result[i]), "invalid pose");
    if (i >= 3) squared += result[i]*result[i];
  }
  require(std::abs(std::sqrt(squared)-1.) <= .01, "invalid orientation");
  return result;
}

struct Row { float xyz[3]; uint32_t index; };
static_assert(sizeof(Row) == 16 && sizeof(float) == 4 && sizeof(double) == 8);
struct Scan {
  unsigned mask = 0;
  Pose odom{}, accepted{};
  uint32_t width = 0;
  std::vector<Row> rows;
};

struct Source {
  std::string name, ns;
  Gid gid;
  bool operator==(const Source& other) const {
    return name == other.name && ns == other.ns && gid == other.gid;
  }
};
using Sources = std::array<Source, 4>;

Sources discover(rclcpp::Node& node) {
  Sources sources{};
  for (size_t i = 0; i < topics.size(); ++i) {
    const auto pub = node.get_publishers_info_by_topic(topics[i]);
    require(pub.size() <= 1, "multiple publishers on " + topics[i]);
    if (pub.empty()) return {};
    sources[i] = {pub[0].node_name(), pub[0].node_namespace(), pub[0].endpoint_gid()};
    if (sources[i].name.empty() || sources[i].ns.empty() || sources[i].ns.front() != '/' ||
        sources[i].gid == Gid{}) return {};
  }
  for (auto i : {odom, health})
    require(sources[i].name == sources[cloud].name && sources[i].ns == sources[cloud].ns,
            "different LIO producers");
  return sources;
}

class Observation {
public:
  Observation(rclcpp::Node& node, const Options& opts) : node_(node), opts_(opts) {
    subscribe<Cloud>(cloud, [this](Scan& s, const Cloud& m) { clip(s, m); });
    subscribe<Odom>(odom, [](Scan& s, const Odom& m) {
      require(m.child_frame_id == "g1_base_link", "unexpected odometry child");
      s.odom = validated_pose(m.pose.pose);
    });
    subscribe<Health>(health, [](Scan&, const Health& m) {
      require(m.tracking_valid, "LIO tracking lost");
    });
    subscribe<Session>(session, [this](Scan& s, const Session& m) {
      require(m.session == opts_.session, "map session mismatch");
      s.accepted = validated_pose(m.pose);
    });
  }

  void collect() {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_.get_node_base_interface());
    const auto discovery = Clock::now() + std::chrono::seconds(8);
    auto stable_since = Clock::now();
    bool ready = false;
    while (rclcpp::ok() && Clock::now() < discovery) {
      const auto current = discover(node_);
      if (current != sources_) {
        sources_ = current;
        stable_since = Clock::now();
      }
      // DDS graph names and endpoints may resolve at different discovery events.
      // Charge only the settled observation window against user-requested seconds.
      if (!sources_[cloud].name.empty() && Clock::now()-stable_since >= std::chrono::milliseconds(500)) {
        ready = true;
        break;
      }
      executor.spin_once(std::chrono::milliseconds(50));
    }
    require(ready, "missing stable, unique publishers");
    start_ = node_.now().nanoseconds();
    const auto stop = Clock::now() + std::chrono::duration<double>(opts_.seconds);
    auto check = Clock::now();
    while (Clock::now() < stop && rclcpp::ok()) {
      executor.spin_once(std::chrono::milliseconds(40));
      if (Clock::now() >= check) {
        check_sources();
        check = Clock::now() + std::chrono::milliseconds(400);
      }
    }
    require(rclcpp::ok(), "capture interrupted");
    check_sources();
    const auto now = node_.now().nanoseconds();
    int64_t last = start_;
    for (auto& item : scans_) {
      if (item.second.mask != 15) continue;
      require(item.first - last <= second_ns, "gap in matched scans");
      require(item.second.odom == item.second.accepted, "session and odometry pose differ");
      last = item.first;
      ++matched_;
    }
    require(matched_ >= 9 && now >= last && now-last <= second_ns, "insufficient fresh matched scans");
  }

  void write(FILE* out) const {
    // First line identifies all source endpoints. Integer stamps/session remain exact in Python.
    std::ostringstream header;
    header << std::setprecision(17) << "{\"format\":\"G1ROI1\",\"frame\":\"map\",\"session\":"
           << std::quoted(std::to_string(opts_.session)) << ",\"box_m\":[";
    for (size_t i = 0; i < opts_.box.size(); ++i) header << (i ? "," : "") << opts_.box[i];
    header << "],\"frames\":" << matched_ << ",\"seconds\":" << opts_.seconds
           << ",\"max_points\":" << opts_.limit << ",\"publishers\":[";
    for (size_t i = 0; i < topics.size(); ++i) {
      const auto& p = sources_[i];
      const std::string gid = hex_gid(p.gid.data());
      header << (i ? "," : "") << "{\"topic\":" << std::quoted(topics[i]) << ",\"node\":"
             << std::quoted(p.name) << ",\"namespace\":" << std::quoted(p.ns)
             << ",\"gid\":" << std::quoted(gid)
             << ",\"message_writer\":" << std::quoted(hex_gid(writers_[i].data())) << "}";
    }
    header << "]}\n";
    const auto json = header.str();
    auto store = [out](const void* p, size_t size) {
      if (size) require(std::fwrite(p, 1, size, out) == size, "capture write failed");
    };
    store(json.data(), json.size());
    for (const auto& [stamp, s] : scans_) {
      if (s.mask != 15) continue;
      const auto count = static_cast<uint32_t>(s.rows.size());
      store(&stamp, sizeof(stamp)); store(&s.width, sizeof(s.width)); store(&count, sizeof(count));
      store(s.odom.data(), sizeof(s.odom)); store(s.rows.data(), count*sizeof(Row));
    }
  }

private:
  template<class Msg, class Read>
  void subscribe(Stream stream, Read read) {
    subscriptions_.push_back(node_.create_subscription<Msg>(topics[stream], rclcpp::SensorDataQoS().keep_last(2),
      [this, stream, read](const std::shared_ptr<const Msg> msg, const rclcpp::MessageInfo& info) {
        const auto t = rclcpp::Time(msg->header.stamp).nanoseconds();
        if (!start_ || t < start_) return;
        const auto age = node_.now().nanoseconds()-t;
        require(age >= -50000000, "future measurement timestamp");
        if (age > second_ns) return;
        // As in node.cpp's handoff validation, Foxy Cyclone message info identifies the
        // writer by its instance handle; graph discovery exposes a separate endpoint GUID.
        // Keep each identity constant throughout this capture, comparing like with like.
        Gid writer{};
        std::memcpy(writer.data(), info.get_rmw_message_info().publisher_gid.data, writer.size());
        require(writer != Gid{}, "missing writer handle on " + topics[stream]);
        if (counts_[stream] == 0) writers_[stream] = writer;
        require(writers_[stream] == writer, "message writer changed on " + topics[stream]);
        require(msg->header.frame_id == "map" && t > last_[stream], "wrong frame or non-increasing timestamp");
        require(++counts_[stream] <= 1200, "scan budget exceeded");
        last_[stream] = t;
        auto& s = scans_[t];
        read(s, *msg);
        s.mask |= 1u << stream;
      }));
  }

  void check_sources() {
    const auto current = discover(node_);
    for (size_t i = 0; i < topics.size(); ++i) {
      if (!(current[i] == sources_[i]))
        throw std::runtime_error("publisher set changed on " + topics[i] + " from " +
          sources_[i].ns + "/" + sources_[i].name + " " + hex_gid(sources_[i].gid.data()) +
          " to " + current[i].ns + "/" + current[i].name + " " + hex_gid(current[i].gid.data()));
    }
  }

  void clip(Scan& s, const Cloud& m) {
    require(m.height == 1 && !m.is_bigendian && m.width <= 90000 && m.point_step >= 12 &&
            m.point_step <= 128 && m.row_step == m.width*m.point_step &&
            m.data.size() == m.row_step, "invalid cloud layout");
    for (unsigned i = 0; i < 3; ++i) {
      const std::string name(1, "xyz"[i]);
      const auto f = std::find_if(m.fields.begin(), m.fields.end(), [&](const auto& v){ return v.name == name; });
      require(f != m.fields.end() && f->offset == i*4 && f->datatype == 7 && f->count == 1, "invalid XYZ fields");
    }
    s.width = m.width;
    for (uint32_t i = 0; i < m.width; ++i) {
      Row row{};
      std::memcpy(row.xyz, m.data.data()+i*m.point_step, 12);
      bool keep = true;
      for (size_t k = 0; k < 3; ++k)
        keep = keep && row.xyz[k] >= opts_.box[k] && row.xyz[k] <= opts_.box[k+3];
      if (!keep) continue;
      require(++points_ <= opts_.limit, "ROI point budget exceeded");
      row.index = i;
      s.rows.push_back(row);
    }
  }

  rclcpp::Node& node_;
  const Options& opts_;
  Sources sources_{};
  std::array<Gid, 4> writers_{};
  std::array<int64_t, 4> last_{};
  std::array<unsigned, 4> counts_{};
  int64_t start_ = 0;
  unsigned points_ = 0, matched_ = 0;
  std::map<int64_t, Scan> scans_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};

void publish_capture(const Observation& observation, const std::filesystem::path& path) {
  // A unique sibling and link(2) provide atomic no-overwrite publication across concurrent callers.
  auto tmp = path.string() + ".part.XXXXXX";
  int fd = ::mkstemp(tmp.data());
  require(fd >= 0, "cannot create temporary capture");
  FILE* out = ::fdopen(fd, "wb");
  if (!out) { ::close(fd); ::unlink(tmp.c_str()); throw std::runtime_error("fdopen failed"); }
  try {
    observation.write(out);
    require(std::fflush(out) == 0 && ::fsync(fd) == 0, "capture flush failed");
    const int closed = std::fclose(out);
    out = nullptr;
    require(closed == 0, "capture close failed");
    require(::link(tmp.c_str(), path.c_str()) == 0, "cannot publish capture (destination exists or filesystem error)");
  } catch (...) {
    if (out) std::fclose(out);
    ::unlink(tmp.c_str());
    throw;
  }
  ::unlink(tmp.c_str());
}
} // namespace

int main(int argc, char** argv) {
  try {
    uint16_t endian = 1;
    require(*reinterpret_cast<const uint8_t*>(&endian) == 1, "little-endian host required");
    Options opts = parse(argc, argv);
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions node_options;
    node_options.start_parameter_services(false).start_parameter_event_publisher(false)
                .enable_rosout(false).use_global_arguments(false);
    auto node = std::make_shared<rclcpp::Node>("observe_region_" + std::to_string(::getpid()), node_options);
    Observation observation(*node, opts);
    observation.collect();
    publish_capture(observation, opts.output);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
