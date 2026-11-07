#pragma once

// Persisted queue snapshot. The whole navigation group restarts on a localization
// fault and the new map session starts at the robot's current pose, so points are
// stored together with their last body-relative offsets and re-anchored on restart.
// No ROS dependencies: the node supplies poses and the store returns plain items.
#include "navigation_bridge/waypoint_queue.hpp"
#include <jsoncpp/json/json.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace navigation_bridge::waypoints {

constexpr double kPi = 3.14159265358979323846;
inline double wrapAngle(double value) { return std::remainder(value, 2 * kPi); }

struct Pose { double x{}, y{}, yaw{}; std::int64_t stamp_ns{}; bool valid{false}; };
struct Relative { double dx{}, dy{}, dyaw{}, distance{}; };

inline bool finitePose(const Pose &pose) {
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

// Body-frame offset of a map point: +x forward, +y left of the given pose.
inline Relative relative(const Pose &pose, const Item &item) {
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double ex = item.x - pose.x, ey = item.y - pose.y;
  Relative out;
  out.dx = c * ex + s * ey;
  out.dy = -s * ex + c * ey;
  out.dyaw = item.has_yaw ? wrapAngle(item.yaw - pose.yaw) : 0;
  out.distance = std::hypot(ex, ey);
  return out;
}

// Map point of a new session from the same body-frame offset at the anchor pose.
inline Item reanchor(const Item &item, const Relative &rel, const Pose &anchor) {
  const double c = std::cos(anchor.yaw), s = std::sin(anchor.yaw);
  Item out = item;
  out.x = anchor.x + c * rel.dx - s * rel.dy;
  out.y = anchor.y + s * rel.dx + c * rel.dy;
  out.yaw = item.has_yaw ? wrapAngle(anchor.yaw + rel.dyaw) : 0;
  return out;
}

// A point expressed in the previous session, given that session's last plausible
// pose and the pose the robot reported first in the current session.
inline Item transformBetweenSessions(const Item &old_point, const Pose &old_pose, const Pose &anchor) {
  return reanchor(old_point, relative(old_pose, old_point), anchor);
}

// Consecutive poses must advance in time and stay under a speed bound; a diverging
// filter before a fault would otherwise poison the stored offsets.
inline bool plausible(const Pose &previous, const Pose &next, double max_speed_m_s, double slack_m = 0.05) {
  if (!finitePose(next) || next.stamp_ns <= 0) return false;
  if (!previous.valid) return true;
  if (next.stamp_ns <= previous.stamp_ns) return false;
  const double dt = (next.stamp_ns - previous.stamp_ns) * 1e-9;
  return std::hypot(next.x - previous.x, next.y - previous.y) <= max_speed_m_s * dt + slack_m;
}

struct StoredItem { Item item; Relative rel; };

struct Snapshot {
  int version{1};
  std::int64_t saved_wall_ns{};
  std::string session, previous_session;
  std::uint64_t restore_count{};
  Pose last_pose;
  std::vector<StoredItem> intermediates;
  std::optional<StoredItem> final;
  bool completed{false};
  Json::Value records{Json::objectValue};
  bool hasPending() const { return (final.has_value() && !completed) || !intermediates.empty(); }
};

inline bool fresh(const Snapshot &snapshot, std::int64_t now_wall_ns, double max_age_s) {
  return snapshot.saved_wall_ns > 0 && now_wall_ns >= snapshot.saved_wall_ns &&
    (now_wall_ns - snapshot.saved_wall_ns) * 1e-9 <= max_age_s;
}

inline Json::Value poseJson(const Pose &pose) {
  Json::Value out(Json::objectValue);
  out["x"] = pose.x; out["y"] = pose.y; out["yaw"] = pose.yaw;
  out["stamp_ns"] = Json::Int64(pose.stamp_ns); out["valid"] = pose.valid;
  return out;
}
inline bool poseFromJson(const Json::Value &value, Pose &pose) {
  if (!value.isObject() || !value["x"].isNumeric() || !value["y"].isNumeric() || !value["yaw"].isNumeric()) return false;
  pose = {value["x"].asDouble(), value["y"].asDouble(), value["yaw"].asDouble(),
          value["stamp_ns"].isIntegral() ? value["stamp_ns"].asInt64() : 0, value["valid"].asBool()};
  return finitePose(pose);
}
inline Json::Value relativeJson(const Relative &rel) {
  Json::Value out(Json::objectValue);
  out["dx"] = rel.dx; out["dy"] = rel.dy; out["dyaw"] = rel.dyaw; out["distance_m"] = rel.distance;
  out["bearing_deg"] = std::atan2(rel.dy, rel.dx) * 180 / kPi;
  return out;
}
inline Json::Value storedItemJson(const StoredItem &stored) {
  Json::Value out(Json::objectValue);
  out["id"] = stored.item.id; out["x"] = stored.item.x; out["y"] = stored.item.y; out["z"] = stored.item.z;
  out["yaw"] = stored.item.yaw; out["has_yaw"] = stored.item.has_yaw; out["rel"] = relativeJson(stored.rel);
  return out;
}
inline bool storedItemFromJson(const Json::Value &value, StoredItem &stored) {
  if (!value.isObject() || !value["id"].isString() || !value["x"].isNumeric() || !value["y"].isNumeric() ||
      !value["rel"].isObject() || !value["rel"]["dx"].isNumeric() || !value["rel"]["dy"].isNumeric()) return false;
  stored.item = {value["id"].asString(), value["x"].asDouble(), value["y"].asDouble(),
                 value["z"].isNumeric() ? value["z"].asDouble() : 0,
                 value["yaw"].isNumeric() ? value["yaw"].asDouble() : 0, value["has_yaw"].asBool()};
  stored.rel = {value["rel"]["dx"].asDouble(), value["rel"]["dy"].asDouble(),
                value["rel"]["dyaw"].isNumeric() ? value["rel"]["dyaw"].asDouble() : 0,
                value["rel"]["distance_m"].isNumeric() ? value["rel"]["distance_m"].asDouble() : 0};
  return valid(stored.item) && std::isfinite(stored.rel.dx) && std::isfinite(stored.rel.dy) && std::isfinite(stored.rel.dyaw);
}

inline Json::Value toJson(const Snapshot &snapshot) {
  Json::Value out(Json::objectValue);
  out["version"] = snapshot.version;
  out["saved_wall_ns"] = Json::Int64(snapshot.saved_wall_ns);
  out["session"] = snapshot.session;
  out["previous_session"] = snapshot.previous_session;
  out["restore_count"] = Json::UInt64(snapshot.restore_count);
  out["last_pose"] = poseJson(snapshot.last_pose);
  out["completed"] = snapshot.completed;
  out["intermediates"] = Json::Value(Json::arrayValue);
  for (const auto &stored : snapshot.intermediates) out["intermediates"].append(storedItemJson(stored));
  out["final"] = snapshot.final ? storedItemJson(*snapshot.final) : Json::Value(Json::nullValue);
  out["records"] = snapshot.records;
  return out;
}

inline bool fromJson(const Json::Value &value, Snapshot &snapshot) {
  if (!value.isObject() || !value["version"].isIntegral() || value["version"].asInt() != 1 ||
      !value["saved_wall_ns"].isIntegral() || !value["session"].isString()) return false;
  Snapshot out;
  out.saved_wall_ns = value["saved_wall_ns"].asInt64();
  out.session = value["session"].asString();
  out.previous_session = value["previous_session"].isString() ? value["previous_session"].asString() : "";
  out.restore_count = value["restore_count"].isUInt64() ? value["restore_count"].asUInt64() : 0;
  if (!poseFromJson(value["last_pose"], out.last_pose)) return false;
  out.completed = value["completed"].asBool();
  if (!value["intermediates"].isArray() || value["intermediates"].size() > 4) return false;
  for (const auto &entry : value["intermediates"]) {
    StoredItem stored;
    if (!storedItemFromJson(entry, stored)) return false;
    out.intermediates.push_back(std::move(stored));
  }
  if (value["final"].isObject()) {
    StoredItem stored;
    if (!storedItemFromJson(value["final"], stored)) return false;
    out.final = std::move(stored);
  }
  out.records = value["records"].isObject() ? value["records"] : Json::Value(Json::objectValue);
  snapshot = std::move(out);
  return true;
}

inline std::string compactJson(const Json::Value &value) {
  Json::StreamWriterBuilder builder; builder["indentation"] = "";
  return Json::writeString(builder, value);
}

// Atomic replace: the reader never sees a partially written file.
inline bool writeSnapshot(const std::string &path, const Snapshot &snapshot) {
  if (path.empty()) return false;
  const auto slash = path.rfind('/');
  if (slash != std::string::npos && slash > 0) ::mkdir(path.substr(0, slash).c_str(), 0775);
  const std::string temporary = path + ".tmp";
  std::FILE *file = std::fopen(temporary.c_str(), "w");
  if (!file) return false;
  const std::string text = compactJson(toJson(snapshot));
  const bool written = std::fwrite(text.data(), 1, text.size(), file) == text.size() &&
    std::fflush(file) == 0 && ::fsync(::fileno(file)) == 0;
  std::fclose(file);
  if (!written || std::rename(temporary.c_str(), path.c_str()) != 0) {std::remove(temporary.c_str()); return false;}
  return true;
}

inline std::optional<Snapshot> readSnapshot(const std::string &path) {
  if (path.empty()) return std::nullopt;
  std::ifstream file(path, std::ios::binary);
  if (!file) return std::nullopt;
  const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  Json::CharReaderBuilder builder; Json::Value value; std::string error;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  if (!reader->parse(text.data(), text.data() + text.size(), &value, &error)) return std::nullopt;
  Snapshot snapshot;
  if (!fromJson(value, snapshot)) return std::nullopt;
  return snapshot;
}

inline void removeSnapshot(const std::string &path) {
  if (!path.empty()) {std::remove(path.c_str()); std::remove((path + ".tmp").c_str());}
}

}  // namespace navigation_bridge::waypoints
