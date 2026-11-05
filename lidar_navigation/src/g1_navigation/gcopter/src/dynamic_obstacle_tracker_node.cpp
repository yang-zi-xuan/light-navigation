#include "gcopter/dynamic_obstacle_tracker.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <plan_interfaces/msg/dynamic_obstacle_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <chrono>
#include <cstring>
#include <memory>

namespace {
double steadySeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double seconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<double>(stamp.sec)+1e-9*stamp.nanosec;
}
}

class DynamicObstacleTrackerNode final: public rclcpp::Node {
 public:
  DynamicObstacleTrackerNode():Node("dynamic_obstacle_tracker") {
    g1_dynamic::Config c;
    c.roi_radius=declare_parameter("dynamic_tracker.roi_radius_m",c.roi_radius);
    c.voxel_size=declare_parameter("dynamic_tracker.voxel_size_m",c.voxel_size);
    c.cluster_distance=declare_parameter("dynamic_tracker.cluster_distance_m",c.cluster_distance);
    c.timeout=declare_parameter("dynamic_tracker.timeout_s",c.timeout);
    c.future_tolerance=declare_parameter("dynamic_tracker.future_tolerance_s",c.future_tolerance);
    c.miss_retention=declare_parameter("dynamic_tracker.miss_retention_s",c.miss_retention);
    c.association_gate=declare_parameter("dynamic_tracker.association_gate_m",c.association_gate);
    c.max_speed=declare_parameter("dynamic_tracker.max_obstacle_speed_mps",c.max_speed);
    c.position_uncertainty=declare_parameter("dynamic_tracker.position_uncertainty_m",c.position_uncertainty);
    c.velocity_noise=declare_parameter("dynamic_tracker.velocity_uncertainty_mps",c.velocity_noise);
    c.max_disc_radius=declare_parameter("dynamic_tracker.max_disc_radius_m",c.max_disc_radius);
    c.stationary_min_span=declare_parameter("dynamic_tracker.stationary_min_span_s",c.stationary_min_span);
    c.stationary_speed=declare_parameter("dynamic_tracker.stationary_speed_mps",c.stationary_speed);
    c.stationary_residual=declare_parameter("dynamic_tracker.stationary_residual_m",c.stationary_residual);
    c.stationary_velocity_noise=declare_parameter("dynamic_tracker.stationary_velocity_uncertainty_mps",c.stationary_velocity_noise);
    c.max_points=countParameter("dynamic_tracker.max_points",c.max_points);
    c.max_cells=countParameter("dynamic_tracker.max_cells",c.max_cells);
    c.max_tracks=countParameter("dynamic_tracker.max_tracks",c.max_tracks);
    tracker_=std::make_unique<g1_dynamic::Tracker>(c);
    publisher_=create_publisher<plan_interfaces::msg::DynamicObstacleArray>(
      "/g1/dynamic_obstacles",rclcpp::QoS(1).reliable().transient_local());
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS().keep_last(1),
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        observeClock();
        const double stamp=seconds(msg->header.stamp),ros_now=now().seconds();
        const auto &p=msg->pose.pose.position;
        if(msg->header.frame_id!="map" || msg->child_frame_id!="g1_base_link" ||
           !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
           stamp<=0 || stamp<=odom_stamp_ || ros_now-stamp>tracker_->config().timeout ||
           stamp-ros_now>tracker_->config().future_tolerance) {
          odom_valid_=false;publish(tracker_->invalidate("invalid_roi_odometry"));return;
        }
        robot_={p.x,p.y};odom_stamp_=stamp;odom_arrival_=steadySeconds();odom_valid_=true;
      });
    cloud_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles",rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg){onCloud(*msg);});
    timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{
      observeClock();
      const double ros_now=now().seconds(),steady_now=steadySeconds();
      auto state=tracker_->poll(ros_now,steady_now);
      if(!freshOdometry(ros_now,steady_now)) state=tracker_->invalidate("roi_odometry_stale");
      // No periodic fresh-looking copy of a valid observation is emitted.
      if(!state.valid && (last_published_valid_ || state.reason!=last_reason_)) publish(state);
    });
  }
 private:
  std::size_t countParameter(const std::string &name,std::size_t initial) {
    const auto count=declare_parameter<std::int64_t>(name,static_cast<std::int64_t>(initial));
    if(count<=0) throw std::invalid_argument("nonpositive dynamic tracker capacity");
    return static_cast<std::size_t>(count);
  }
  void observeClock() {
    const double t=now().seconds();
    if(t<=0 || (clock_seen_ && t<last_ros_-1e-6)) {
      tracker_->reset();odom_valid_=false;odom_stamp_=0;
      source_stamp_=builtin_interfaces::msg::Time();
      publish(tracker_->invalidate("clock_reset"));
    }
    last_ros_=t;clock_seen_=true;
  }
  bool freshOdometry(double ros_now,double steady_now) const {
    return odom_valid_ && steady_now-odom_arrival_<=tracker_->config().timeout &&
      ros_now-odom_stamp_<=tracker_->config().timeout &&
      odom_stamp_-ros_now<=tracker_->config().future_tolerance;
  }
  // Decode explicit float32/float64 XYZ layouts without assuming alignment,
  // tightly packed rows, native endianness, or PCL allocation sizes.
  static double readNumber(const std::uint8_t *p,std::uint8_t datatype,bool bigendian) {
    const std::size_t n=datatype==sensor_msgs::msg::PointField::FLOAT32?4:8;
    std::uint8_t bytes[8]{};
    const std::uint16_t one=1;const bool native_big=*reinterpret_cast<const std::uint8_t *>(&one)==0;
    if(bigendian==native_big) std::memcpy(bytes,p,n);
    else for(std::size_t i=0;i<n;++i) bytes[i]=p[n-1-i];
    if(n==4) {float v;std::memcpy(&v,bytes,4);return v;}
    double v;std::memcpy(&v,bytes,8);return v;
  }
  void onCloud(const sensor_msgs::msg::PointCloud2 &msg) {
    observeClock();
    const double ros_now=now().seconds(),steady_now=steadySeconds();
    auto reject=[this](const std::string &reason){publish(tracker_->invalidate(reason));};
    if(!freshOdometry(ros_now,steady_now)) {reject("roi_odometry_stale");return;}
    if(msg.header.frame_id!="map") {reject("invalid_cloud_frame");return;}
    if(msg.header.stamp.sec==source_stamp_.sec && msg.header.stamp.nanosec==source_stamp_.nanosec &&
       seconds(source_stamp_)>0) {
      const auto state=tracker_->poll(ros_now,steady_now);
      if(!state.valid && (last_published_valid_||state.reason!=last_reason_))publish(state);
      return;
    }
    const std::uint64_t count=static_cast<std::uint64_t>(msg.width)*msg.height;
    if(count>tracker_->config().max_points) {reject("point_capacity_exceeded");return;}
    if(msg.fields.size()>16 || msg.point_step>256 ||
       msg.data.size()>tracker_->config().max_points*256) {reject("cloud_byte_capacity_exceeded");return;}
    std::vector<g1_dynamic::Point> points;points.reserve(static_cast<std::size_t>(count));
    if(count!=0) {
      if(msg.point_step==0 || static_cast<std::uint64_t>(msg.width)*msg.point_step>msg.row_step ||
         static_cast<std::uint64_t>(msg.row_step)*msg.height!=msg.data.size()) {
        reject("invalid_cloud_layout");return;
      }
      const sensor_msgs::msg::PointField *fields[3]={nullptr,nullptr,nullptr};
      for(const auto &field:msg.fields) for(int axis=0;axis<3;++axis) {
        if(field.name!=std::string(1,"xyz"[axis]))continue;
        const std::size_t n=field.datatype==sensor_msgs::msg::PointField::FLOAT32?4:
          field.datatype==sensor_msgs::msg::PointField::FLOAT64?8:0;
        if(fields[axis] || n==0 || field.count!=1 || static_cast<std::uint64_t>(field.offset)+n>msg.point_step) {
          reject("invalid_cloud_fields");return;
        }
        fields[axis]=&field;
      }
      if(!fields[0]||!fields[1]||!fields[2]) {reject("missing_cloud_xyz");return;}
      for(std::uint32_t row=0;row<msg.height;++row) for(std::uint32_t col=0;col<msg.width;++col) {
        const auto *data=msg.data.data()+static_cast<std::size_t>(row)*msg.row_step+
          static_cast<std::size_t>(col)*msg.point_step;
        double p[3];
        for(int axis=0;axis<3;++axis)p[axis]=readNumber(data+fields[axis]->offset,fields[axis]->datatype,msg.is_bigendian);
        if(!std::isfinite(p[0])||!std::isfinite(p[1])||!std::isfinite(p[2])) {
          reject("nonfinite_cloud_point");return;
        }
        points.push_back({p[0],p[1]});
      }
    } else if(!msg.data.empty()) {reject("invalid_empty_cloud_layout");return;}
    const auto result=tracker_->observe(points,seconds(msg.header.stamp),ros_now,steady_now,robot_);
    if(result.valid) source_stamp_=msg.header.stamp;
    publish(result);
  }
  void publish(const g1_dynamic::Snapshot &state) {
    plan_interfaces::msg::DynamicObstacleArray msg;
    // An invalidation keeps the last observation time. A zero time only occurs
    // before the first accepted observation or after a clock reset.
    msg.header.stamp=source_stamp_;
    msg.header.frame_id="map";msg.valid=state.valid;msg.reason=state.reason;
    for(const auto &o:state.obstacles) {
      plan_interfaces::msg::DynamicObstacle d;d.id=o.id;
      d.center.x=o.center.x;d.center.y=o.center.y;
      d.velocity.x=o.velocity.x;d.velocity.y=o.velocity.y;
      d.radius=o.radius;d.uncertainty_radius=o.uncertainty_radius;
      d.velocity_uncertainty=o.velocity_uncertainty;msg.obstacles.push_back(d);
    }
    publisher_->publish(msg);last_published_valid_=state.valid;last_reason_=state.reason;
  }
  std::unique_ptr<g1_dynamic::Tracker> tracker_;
  builtin_interfaces::msg::Time source_stamp_;
  g1_dynamic::Point robot_;
  double odom_stamp_=0,odom_arrival_=0,last_ros_=0;
  bool odom_valid_=false,clock_seen_=false,last_published_valid_=false;
  std::string last_reason_;
  rclcpp::Publisher<plan_interfaces::msg::DynamicObstacleArray>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<DynamicObstacleTrackerNode>());
  rclcpp::shutdown();return 0;
}
