#pragma once

#include "navigation_bridge/arm_outlet_core.hpp"

#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <utility>

namespace navigation_bridge::arm {

// One pending calculation per outlet. The SDK loop only copies jobs/replies;
// connection, optimization and JSON decoding run in a separate thread.
class OfficialArmIkClient {
 public:
  struct Result {
    CorrectionJob job;
    Json::Value plan;
  };

  OfficialArmIkClient(std::string path, std::string end_effector)
      : path_(std::move(path)), end_effector_(std::move(end_effector)),
        worker_(&OfficialArmIkClient::run, this) {}

  ~OfficialArmIkClient() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
  }

  void submit(CorrectionJob job) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_ = std::move(job);
    }
    ready_.notify_one();
  }

  std::optional<Result> takeResult() {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(result_, std::nullopt);
  }

 private:
  using Clock = std::chrono::steady_clock;

  class Socket {
   public:
    Socket() : fd(::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0)) {}
    ~Socket() { if (fd >= 0) ::close(fd); }
    const int fd;
  };

  bool wait(int fd, short events, Clock::time_point deadline) const {
    while (Clock::now() < deadline) {
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
      pollfd descriptor{fd, events, 0};
      const int result = ::poll(&descriptor, 1, remaining.count() > 0 ? static_cast<int>(remaining.count()) : 0);
      if (result < 0 && errno == EINTR) continue;
      return result > 0 && (descriptor.revents & events);
    }
    return false;
  }

  Json::Value rpc(const Json::Value &request) const {
    const auto deadline = Clock::now() + std::chrono::milliseconds(1850);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (path_.empty() || path_.size() >= sizeof(address.sun_path)) return {};
    std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
    Socket socket;
    if (socket.fd < 0) return {};
    if (::connect(socket.fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
      if (errno != EINPROGRESS || !wait(socket.fd, POLLOUT, deadline)) return {};
      int error = 0;
      socklen_t size = sizeof(error);
      if (::getsockopt(socket.fd, SOL_SOCKET, SO_ERROR, &error, &size) != 0 || error) return {};
    }
    const std::string message = compactJson(request) + "\n";
    std::size_t sent = 0;
    while (sent < message.size() && wait(socket.fd, POLLOUT, deadline)) {
      const auto amount = ::send(socket.fd, message.data() + sent, message.size() - sent, MSG_NOSIGNAL);
      if (amount > 0) sent += static_cast<std::size_t>(amount);
      else if (amount == 0 || (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)) return {};
    }
    if (sent != message.size()) return {};
    std::string reply;
    char buffer[4096];
    while (reply.size() <= 256 * 1024 && wait(socket.fd, POLLIN, deadline)) {
      const auto amount = ::recv(socket.fd, buffer, sizeof(buffer), 0);
      if (amount <= 0) {
        if (amount < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
        return {};
      }
      reply.append(buffer, static_cast<std::size_t>(amount));
      const auto newline = reply.find('\n');
      if (newline != std::string::npos) {
        Json::CharReaderBuilder builder;
        std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
        Json::Value value;
        std::string errors;
        if (reader->parse(reply.data(), reply.data() + newline, &value, &errors) && value.isObject())
          return value;
        return {};
      }
    }
    return {};
  }

  Json::Value calculate(const CorrectionJob &job) const {
    Json::Value request(Json::objectValue);
    request["op"] = "plan";
    request["end_effector"] = end_effector_;
    request["side"] = job.side;
    request["relative"] = false;
    request["correction"] = true;
    request["speed_m_s"] = job.speed;
    for (double angle : job.q) request["q_command"].append(angle);
    for (double coord : job.target) request["target"].append(coord);
    request["orientation_rpy_rad"] = Json::nullValue;
    if (job.orientation) for (double angle : *job.orientation) request["orientation_rpy_rad"].append(angle);
    const auto reply = rpc(request);
    const auto &plan = reply["plan"];
    const auto &seed = plan["q_start"];
    if (!reply["ok"].isBool() || !reply["ok"].asBool() || !seed.isArray() || seed.size() != kJoints) {
      Json::Value failure(Json::objectValue);
      failure["error"] = reply["error"].isString() ? reply["error"] : Json::Value("official_ik_unavailable");
      return failure;
    }
    Json::Value update(Json::objectValue);
    for (int i = 0; i < kWaist; ++i) update["waist_reference"].append(seed[i]);
    for (int i = kWaist; i < kJoints; ++i) update["start"].append(seed[i]);
    update["points"] = plan["points"];
    update["dt"] = plan["dt"];
    return update;
  }

  void run() {
    while (true) {
      CorrectionJob job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
        if (stopping_) return;
        job = std::move(*pending_);
        pending_.reset();
      }
      Json::Value plan;
      try {
        plan = calculate(job);
      } catch (const std::exception &) {
        plan["error"] = "official_ik_unavailable";
      }
      std::lock_guard<std::mutex> lock(mutex_);
      result_ = Result{std::move(job), std::move(plan)};
    }
  }

  const std::string path_, end_effector_;
  std::mutex mutex_;
  std::condition_variable ready_;
  bool stopping_{false};
  std::optional<CorrectionJob> pending_;
  std::optional<Result> result_;
  std::thread worker_;
};

}  // namespace navigation_bridge::arm
