#pragma once

#include "navigation_bridge/manual_step_core.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace navigation_bridge::sonic {

class Client {
public:
  explicit Client(const std::string &path)
  {
    if (path.empty() || path.size() >= sizeof(address_.sun_path))
      throw std::invalid_argument("Invalid SONIC socket path");
    address_.sun_family = AF_UNIX;
    std::memcpy(address_.sun_path, path.c_str(), path.size() + 1);
  }

  Json::Value request(const Json::Value &command) const
  {
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(18);
    const int raw = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (raw < 0) return {};
    const struct Socket {int fd; ~Socket() {::close(fd);}} socket{raw};
    if (::connect(socket.fd, reinterpret_cast<const sockaddr *>(&address_), sizeof(address_)) != 0)
      return {};
    const auto line = manual::compactJson(command) + "\n";
    if (::send(socket.fd, line.data(), line.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(line.size()))
      return {};
    std::string received;
    while (received.size() < 32768) {
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
      if (remaining.count() <= 0) break;
      pollfd fd{socket.fd, POLLIN, 0};
      if (::poll(&fd, 1, static_cast<int>(remaining.count())) <= 0) break;
      char buffer[2048];
      const auto bytes = ::recv(socket.fd, buffer, sizeof(buffer), 0);
      if (bytes <= 0) break;
      received.append(buffer, static_cast<std::size_t>(bytes));
      const auto end = received.find('\n');
      if (end == std::string::npos) continue;
      Json::Value reply;
      Json::CharReaderBuilder settings;
      settings["collectComments"] = false;
      std::unique_ptr<Json::CharReader> reader(settings.newCharReader());
      if (reader->parse(received.data(), received.data() + end, &reply, nullptr) && reply.isObject())
        return reply;
      break;
    }
    return {};
  }

private:
  sockaddr_un address_{};
};

struct Pose {
  double x{}, y{}, yaw{}, speed{}, turning{};
  std::int64_t received{};
};

struct Velocity {double x{}, y{}, yaw{};};

struct Segment {double forward{}, left{}, yaw{}, speed{}, turn_speed{};};

constexpr double kPi = 3.14159265358979323846;
inline double wrap(double angle) {return std::remainder(angle, 2.0 * kPi);}
inline bool fresh(const Pose &pose, std::int64_t now)
{
  return pose.received > 0 && now - pose.received <= 250000000;
}

// Require a continuous sequence of measured body poses. Summing increments
// keeps an excursion that returned to its starting pose visible in the window.
class StandingEvidence {
public:
  void clear() {samples_.clear();}

  void observe(const Pose &pose) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw) ||
        !std::isfinite(pose.speed) || !std::isfinite(pose.turning) ||
        std::abs(pose.speed) > .04 || std::abs(pose.turning) > .10 || pose.received <= 0) {
      clear();
      return;
    }
    if (!samples_.empty() && (pose.received <= samples_.back().received ||
        pose.received - samples_.back().received > max_gap_ns || samples_.size() >= 512)) clear();
    samples_.push_back(pose);
    while (samples_.size() >= 2 && pose.received - samples_[1].received >= window_ns)
      samples_.pop_front();
  }

  bool still(std::int64_t now) const {
    if (samples_.empty() || now < samples_.back().received ||
        now - samples_.back().received > max_gap_ns ||
        samples_.back().received - samples_.front().received < window_ns) return false;
    double travel = 0, yaw_change = 0;
    for (std::size_t i = 1; i < samples_.size(); ++i) {
      travel += std::hypot(samples_[i].x - samples_[i-1].x, samples_[i].y - samples_[i-1].y);
      yaw_change += std::abs(wrap(samples_[i].yaw - samples_[i-1].yaw));
    }
    return travel <= .01 && yaw_change <= .03;
  }

private:
  static constexpr std::int64_t window_ns = 300000000, max_gap_ns = 150000000;
  std::deque<Pose> samples_;
};

inline Pose target(const Pose &start, const Segment &segment)
{
  const auto c = std::cos(start.yaw), s = std::sin(start.yaw);
  return {start.x + c * segment.forward - s * segment.left,
          start.y + s * segment.forward + c * segment.left,
          wrap(start.yaw + segment.yaw)};
}

inline Velocity error(const Pose &from, const Pose &to)
{
  const double dx = to.x - from.x, dy = to.y - from.y;
  const double c = std::cos(from.yaw), s = std::sin(from.yaw);
  return {c * dx + s * dy, -s * dx + c * dy, wrap(to.yaw - from.yaw)};
}

inline Velocity velocity(const Velocity &remaining, const Segment &segment)
{
  const auto distance = std::hypot(remaining.x, remaining.y);
  const auto norm = distance > .04 ? std::min(segment.speed, 1.2 * distance) / distance : 0.0;
  return {remaining.x * norm, remaining.y * norm,
    std::abs(remaining.yaw) > .07 ?
    std::clamp(1.4 * remaining.yaw, -segment.turn_speed, segment.turn_speed) : 0.0};
}

// Closed-loop motion admission and receipts for the same /g1/control services.
class RelativeStep {
public:
  bool active() const {return !active_id_.empty();}

  Json::Value submit(const Json::Value &request, const Pose &odom,
    const manual::Outlet &outlet, std::int64_t now, std::int64_t wall,
    const std::function<bool()> &acquire_velocity = {}, bool walking_available = true)
  {
    const auto id = request["request_id"].asString();
    const auto owner = request["owner_id"].asString();
    const auto signature = manual::compactJson(request);
    if (id.empty() || owner.empty()) return rejected("invalid_request_identity");
    if (const auto it = receipts_.find(id); it != receipts_.end()) {
      if (it->second.owner != owner || (it->second.signature != signature && !it->second.signature.empty()))
        return rejected("request_id_conflict");
      auto replay = it->second.receipt;
      replay["replayed"] = true;
      return replay;
    }
    if (!walking_available) return rejected("sonic_stationary_only");
    if (!outlet.fresh || !outlet.ready || outlet.takeover || outlet.paused)
      return rejected("sonic_not_ready");
    if (!fresh(odom, now)) return rejected("direct_odometry_stale");
    if (active()) return rejected("manual_step_active");
    const auto &given = request["segments"];
    if (!given.isArray() || given.empty() || given.size() > 3) return rejected("invalid_direct_command");
    std::vector<Segment> incoming;
    double seconds = 0;
    for (const auto &item : given) {
      if (!item.isObject()) return rejected("invalid_direct_command");
      for (const auto *key : {"forward_m", "left_m", "turn_rad", "speed_m_s", "turn_speed_rad_s"})
        if (!item[key].isNumeric() || !std::isfinite(item[key].asDouble()))
          return rejected("invalid_direct_command");
      Segment s{item["forward_m"].asDouble(), item["left_m"].asDouble(), item["turn_rad"].asDouble(),
        item["speed_m_s"].asDouble(), item["turn_speed_rad_s"].asDouble()};
      const auto distance = std::hypot(s.forward, s.left);
      if (distance > 2.0 || std::abs(s.yaw) > kPi || (distance <= .04 && std::abs(s.yaw) <= .07) ||
          s.speed <= 0 || s.speed > .4 || s.turn_speed <= 0 || s.turn_speed > 1.0)
        return rejected("direct_segment_outside_sonic_envelope");
      seconds += std::max(distance / s.speed, std::abs(s.yaw) / s.turn_speed);
      incoming.push_back(s);
    }
    if (seconds > 120.0) return rejected("direct_duration_limit");
    if (acquire_velocity && !acquire_velocity())
      return rejected("navigation_velocity_handoff_unconfirmed");
    Json::Value receipt(Json::objectValue);
    receipt["ok"] = true;
    receipt["accepted"] = true;
    receipt["kind"] = "manual_step";
    receipt["controller"] = "sonic";
    receipt["request_id"] = receipt["goal_id"] = id;
    receipt["owner_id"] = owner;
    receipt["found"] = true;
    receipt["started_wall_ns"] = Json::Int64(wall);
    receipt["status"] = "executing";
    receipt["segment_count"] = given.size();
    receipt["segment_index"] = 0;
    receipt["duration_s"] = seconds;
    receipt["remaining_s"] = seconds;
    store(id, {owner, signature, receipt});
    active_id_ = id;
    index_ = 0;
    segments_ = std::move(incoming);
    start_ = odom;
    last_heading_ = odom.yaw;
    segment_turn_ = total_turn_ = 0.0;
    next_ = target(start_, segments_.front());
    planned_seconds_ = seconds;
    started_ = now;
    deadline_ = now + static_cast<std::int64_t>((seconds * 2.5 + 8.0) * 1e9);
    settled_since_ = 0;
    return receipt;
  }

  std::optional<Velocity> tick(const Pose &odom, const manual::Outlet &outlet,
    std::int64_t now, std::int64_t wall)
  {
    if (!active()) return {};
    if (!outlet.fresh || !outlet.ready || outlet.takeover || outlet.paused) {
      finish("interrupted", "sonic_not_ready", wall);
      return Velocity{};
    }
    if (!fresh(odom, now)) {
      finish("interrupted", "direct_odometry_stale", wall);
      return Velocity{};
    }
    if (now > deadline_) {
      finish("interrupted", "direct_goal_timeout", wall);
      return Velocity{};
    }
    const auto heading_change = wrap(odom.yaw - last_heading_);
    last_heading_ = odom.yaw;
    segment_turn_ += heading_change;
    total_turn_ += heading_change;
    auto remaining = error(odom, next_);
    remaining.yaw = segments_[index_].yaw - segment_turn_;
    auto &receipt = receipts_.at(active_id_).receipt;
    receipt["remaining_s"] = std::max(0.0, planned_seconds_ - (now - started_) * 1e-9);
    auto traveled = error(start_, odom);
    traveled.yaw = total_turn_;
    measurement(receipt["measured_displacement"], traveled);
    measurement(receipt["remaining_error"], remaining);
    const bool at_goal = std::hypot(remaining.x, remaining.y) <= .04 && std::abs(remaining.yaw) <= .07;
    if (at_goal && index_ + 1 < segments_.size()) {
      next_ = target(odom, segments_[++index_]);
      receipt["segment_index"] = static_cast<Json::UInt>(index_);
      remaining = error(odom, next_);
      segment_turn_ = 0.;
      remaining.yaw = segments_[index_].yaw;
    } else if (at_goal) {
      if (odom.speed <= .03 && odom.turning <= .07) {
        if (!settled_since_) settled_since_ = odom.received;
        if (odom.received - settled_since_ >= 250000000) finish("finished", "odometry_goal_reached", wall);
      } else {
        settled_since_ = 0;
      }
      return Velocity{};
    } else {
      settled_since_ = 0;
    }
    return velocity(remaining, segments_[index_]);
  }

  Json::Value query(const std::string &id) const
  {
    if (const auto it = receipts_.find(id); it != receipts_.end()) return it->second.receipt;
    auto reply = rejected("request_id_unknown");
    reply["found"] = false;
    return reply;
  }

  Json::Value cancel(const std::string &owner, const std::string &id, const std::string &reason,
    std::int64_t wall)
  {
    if (owner.empty()) return rejected("invalid_owner");
    Json::Value result(Json::objectValue);
    result["ok"] = true;
    if (!id.empty() && !receipts_.count(id)) {
      auto receipt = rejected("cancelled_before_acceptance");
      receipt["status"] = "cancelled";
      receipt["request_id"] = receipt["goal_id"] = id;
      receipt["owner_id"] = owner;
      store(id, {owner, "", receipt});
    }
    const bool matched = active() && (id.empty() || id == active_id_) && receipts_.at(active_id_).owner == owner;
    if (matched) finish("cancelled", reason.empty() ? "cancelled" : reason, wall);
    result["cancelled"] = result["manual_step_cancelled"] = matched;
    return result;
  }

  void interrupt(const std::string &reason, std::int64_t wall)
  {
    if (active()) finish("interrupted", reason, wall);
  }

  Json::Value report() const
  {
    const auto &id = active() ? active_id_ : last_id_;
    if (id.empty()) return {};
    auto result = receipts_.at(id).receipt;
    result["active"] = active();
    return result;
  }

private:
  struct Record {std::string owner, signature; Json::Value receipt;};
  static Json::Value rejected(const std::string &error)
  {
    Json::Value result(Json::objectValue);
    result["ok"] = result["accepted"] = false;
    result["status"] = "rejected";
    result["error"] = error;
    return result;
  }
  static void measurement(Json::Value &out, const Velocity &value)
  {
    out["forward_m"] = value.x;
    out["left_m"] = value.y;
    out["turn_rad"] = value.yaw;
    out["turn_deg"] = value.yaw * (180.0 / kPi);
  }
  void finish(const char *status, const std::string &reason, std::int64_t wall)
  {
    auto &receipt = receipts_.at(active_id_).receipt;
    receipt["status"] = status;
    receipt["reason"] = reason;
    receipt["ended_wall_ns"] = Json::Int64(wall);
    receipt["remaining_s"] = 0.;
    last_id_ = std::move(active_id_);
    active_id_.clear();
  }
  void store(const std::string &id, Record record)
  {
    if (order_.size() >= 1024) {
      const auto discard = std::find_if(order_.begin(), order_.end(), [this](const std::string &key) {
        return key != active_id_ && key != last_id_;
      });
      receipts_.erase(*discard);
      order_.erase(discard);
    }
    order_.push_back(id);
    receipts_.emplace(id, std::move(record));
  }
  std::map<std::string, Record> receipts_;
  std::vector<std::string> order_;
  std::string active_id_, last_id_;
  std::vector<Segment> segments_;
  Pose start_, next_;
  std::size_t index_{};
  double planned_seconds_{}, last_heading_{}, segment_turn_{}, total_turn_{};
  std::int64_t started_{}, deadline_{}, settled_since_{};
};

}  // namespace navigation_bridge::sonic
