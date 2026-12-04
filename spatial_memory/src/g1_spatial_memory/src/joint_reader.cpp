// In-process Foxy reader. rclpy's public callback omits the sample's writer GID.
#include "joint_source_tracking.hpp"
#include <rclcpp/rclcpp.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
using LowState = unitree_hg::msg::LowState;
using Steady = std::chrono::steady_clock;
using g1_joint::Sample;
using g1_joint::Gid;
static_assert(std::tuple_size<Gid>::value == RMW_GID_STORAGE_SIZE, "Unexpected Foxy GID size");
int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now().time_since_epoch()).count();
}

class Reader {
 public:
  Reader(const char *preferred, const char *fallback, int64_t freshness)
      : sources_(freshness, fallback && *fallback), context_(std::make_shared<rclcpp::Context>()) {
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_).use_global_arguments(false).start_parameter_services(false)
           .start_parameter_event_publisher(false).enable_rosout(false);
    node_ = std::make_shared<rclcpp::Node>("g1_spatial_joint_input", options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    for (const char *name : {preferred, fallback}) {
      if (!name || !*name) continue;
      const auto i = subscriptions_.size();
      subscriptions_.push_back(node_->create_subscription<LowState>(
          // Co-timed samples from distinct high-rate writers must survive a short
          // scheduler delay so both can be checked against the same low-rate tick.
          name, rclcpp::SensorDataQoS().keep_last(i == 0 && fallback && *fallback ? 8 : 1),
          [this, i](LowState::ConstSharedPtr msg, const rclcpp::MessageInfo &info) {
            receive(i, *msg, info.get_rmw_message_info());
          }));
    }
    executor_->add_node(node_);
    thread_ = std::thread([this]() {
      try {
        executor_->spin();
      } catch (const std::exception &e) {
        std::lock_guard<std::mutex> lock(mutex_);
        error_ = e.what();
      }
    });
  }
  ~Reader() {
    executor_->cancel();
    context_->shutdown("joint observer closed");
    if (thread_.joinable()) thread_.join();
  }
  int latest(unsigned index, Sample &out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!error_.empty()) throw std::runtime_error(error_);
    return sources_.latest(index, steady_ns(), out);
  }

 private:
  void receive(unsigned index, const LowState &msg, const rmw_message_info_t &info) {
    Sample sample;
    sample.steady = steady_ns();
    sample.wall = node_->now().nanoseconds();
    sample.source = info.source_timestamp;
    sample.tick = msg.tick;
    sample.mode = msg.mode_pr;
    sample.machine = msg.mode_machine;
    for (size_t k = 0; k < 29; ++k) sample.angles[k] = msg.motor_state[k].q;
    Gid gid;
    std::copy_n(info.publisher_gid.data, gid.size(), gid.begin());
    std::lock_guard<std::mutex> lock(mutex_);
    sources_.observe(index, gid, sample);
  }
  g1_joint::SourceTracking sources_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::vector<rclcpp::Subscription<LowState>::SharedPtr> subscriptions_;
  std::mutex mutex_;
  std::thread thread_;
  std::string error_;
};
thread_local std::string last_error;
}  // namespace

extern "C" {
size_t g1_sample_size() { return sizeof(Sample); }
const char *g1_reader_error() { return last_error.c_str(); }
void *g1_reader_open(const char *preferred, const char *fallback, int64_t freshness) {
  try {
    return new Reader(preferred, fallback, freshness);
  } catch (const std::exception &e) {
    last_error = e.what();
    return nullptr;
  }
}
int g1_reader_latest(void *reader, unsigned topic, Sample *result) {
  try {
    return static_cast<Reader*>(reader)->latest(topic, *result);
  } catch (const std::exception &e) {
    last_error = e.what();
    return -1;
  }
}
void g1_reader_close(void *reader) { delete static_cast<Reader*>(reader); }
}
