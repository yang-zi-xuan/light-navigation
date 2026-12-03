#include "g1_spatial_memory/depth_adapter.hpp"
#include "g1_spatial_memory/memory.hpp"
#include "g1_spatial_memory/lidar_adapter.hpp"
#include "g1_spatial_memory/lio_surface_support.hpp"
#include "g1_spatial_memory/spin_readonly.hpp"
#include "g1_spatial_memory/msg/memory_pose.hpp"
#include "g1_spatial_memory/srv/get_history.hpp"
#include "g1_spatial_memory/srv/get_region.hpp"
#include "g1_spatial_memory/srv/get_scene.hpp"
#include "g1_spatial_memory/srv/get_scene_chunk.hpp"
#include "g1_spatial_memory/srv/get_scene_delta.hpp"
#include "g1_spatial_memory/srv/locate.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "point_lio_enhance/msg/lio_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <algorithm>
#include <array>
#include <boost/property_tree/json_parser.hpp>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace g1_spatial_memory {
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Info = point_lio_enhance::msg::LioInfo;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Clock = std::chrono::steady_clock;
using Stamp = std::int64_t;
using Gid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;
constexpr size_t kMaxCloudBytes = 1536 * 1024;
constexpr size_t kPendingLimit = 8;

Stamp stamp_ns(const std_msgs::msg::Header &h) {
    if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000U) return 0;
    return static_cast<Stamp>(h.stamp.sec) * 1000000000LL + h.stamp.nanosec;
}

bool finite(Vec3 p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

template<class P> Vec3 xyz(const P &p) { return {p.x,p.y,p.z}; }
tf2::Vector3 tfvec(Vec3 p) { return {p.x,p.y,p.z}; }
Vec3 coords(const tf2::Vector3& p) { return {p.x(),p.y(),p.z()}; }

template<class Q>
bool good_rotation(const Q &q) {
    const double n = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    return std::isfinite(n) && std::abs(n - 1.0) < 0.01;
}

template<class P,class Q>
tf2::Transform rigid(const P &p,const Q &q) {
    tf2::Quaternion rotation(q.x,q.y,q.z,q.w);
    rotation.normalize();
    return tf2::Transform(rotation, {p.x,p.y,p.z});
}

struct Layout { std::array<uint32_t,3> offset{}; bool swap{}; };

std::optional<Layout> read_layout(const Cloud &m) {
    // row_step may include padding on organized clouds. Never treat it as another point.
    if (!m.width || !m.height || m.point_step<12 ||
        uint64_t(m.width)*m.point_step > m.row_step ||
        uint64_t(m.row_step)*m.height != m.data.size() || m.data.size()>kMaxCloudBytes)
        return std::nullopt;
    Layout l;
    uint16_t endian=1;
    const bool host_big=*reinterpret_cast<const uint8_t*>(&endian)==0;
    l.swap=host_big!=m.is_bigendian;
    bool found[3]={false,false,false};
    for (const auto &f:m.fields) {
        const int i=f.name=="x"?0:f.name=="y"?1:f.name=="z"?2:-1;
        if(i<0) continue;
        if(found[i] || f.count!=1 || f.datatype!=sensor_msgs::msg::PointField::FLOAT32 ||
           f.offset>m.point_step-4) return std::nullopt;
        found[i]=true;
        l.offset[i]=f.offset;
    }
    if(!found[0] || !found[1] || !found[2]) return std::nullopt;
    return l;
}

float coordinate(const uint8_t* p,bool swap) {
    uint8_t bytes[4];
    if(swap) std::reverse_copy(p,p+4,bytes);
    else std::memcpy(bytes,p,4);
    float result;
    std::memcpy(&result,bytes,4);
    return result;
}

Vec3 read_xyz(const Cloud& cloud,const Layout& layout,size_t i) {
    const auto bytes=cloud.data.data()+i/cloud.width*cloud.row_step+i%cloud.width*cloud.point_step;
    return {coordinate(bytes+layout.offset[0],layout.swap),coordinate(bytes+layout.offset[1],layout.swap),
            coordinate(bytes+layout.offset[2],layout.swap)};
}

const char* reason(EndReason why) {
    switch(why) {
        case EndReason::Cleared:return "cleared";
        case EndReason::OutsideHeight:return "outside_height";
        case EndReason::OutsideTimeout:return "outside_timeout";
        case EndReason::CapacityReplaced:return "capacity_replaced";
    }
    return "expired";
}

class SpatialNode final : public rclcpp::Node {
public:
    SpatialNode() : Node("spatial_memory"), clock_(get_clock()), tf_(clock_), listener_(tf_) {
        Config config;
        config.capacity=integer("capacity",8388608,1,8388608);
        config.bucket_limit=integer("bucket_limit",20,1,20);
        config.history_limit=integer("history_limit",16384,1,16384);
        config.radius_m=radius_m_=positive("radius_m",4.0,4.0);
        config.height_m=height_m_=positive("height_m",1.8,1.8);
        config.outside_ns=duration("outside_s",10.,3600.);
        config.max_pose_gap_ns=duration("max_pose_gap_s",0.35,10.);
        pose_gap_=config.max_pose_gap_ns;
        fresh_ns_=duration("fresh_s",0.6,60.);
        reset_gap_=duration("stale_pair_reset_s",3.,3600.);
        speed_=positive("max_pose_speed_mps",8.,100.);
        jump_margin_=positive("pose_jump_margin_m",0.3,10.);
        angular_speed_=positive("max_pose_angular_speed_radps",10.,100.);
        angle_margin_=positive("pose_jump_margin_rad",0.35,3.15);
        world_=declare_parameter<std::string>("map_frame","map");
        handoff_path_=declare_parameter<std::string>("history_handoff","");
        base_=declare_parameter<std::string>("base_frame","g1_base_link");
        if(world_.empty() || base_.empty() || world_==base_) throw std::invalid_argument("invalid frame pair");
        capacity_=config.capacity;
        bucket_limit_=config.bucket_limit;
        memory_=std::make_unique<Memory>(config);
        const bool use_support=declare_parameter<bool>("lio_surface_support_enabled",false);
        depth_=std::make_unique<DepthAdapter>(*this,tf_,*memory_,
            [this](Stamp t){return trust_depth(t);},world_);

        lidar_=std::make_unique<LidarAdapter>(*this,tf_,*memory_,world_);
        auto qos=rclcpp::SensorDataQoS().keep_last(2);
        const auto native_topic=declare_parameter<std::string>("lio_accumulated_topic","/cloud_accumulated");
        const auto primary_topic=declare_parameter<std::string>("cloud_topic","/cloud_registered");
        auto expanded=[this](const std::string& name) {
            return rclcpp::expand_topic_or_service_name(name,get_name(),get_namespace(),false);
        };
        cloud_=create_subscription<Cloud>(primary_topic,
            qos,[this](Cloud::ConstSharedPtr m,const rclcpp::MessageInfo& info){
                const auto t=stamp_ns(m->header);
                if(t<=0 || m->header.frame_id!=world_ || !read_layout(*m)) {++bad_input_;return;}
                if(!accept_source(info,cloud_source_,cloud_->get_publisher_count())) return;
                pending_[t].cloud=std::move(m); consume(t);
            });
        cloud_topic_=cloud_->get_topic_name();
        native_mode_=expanded(primary_topic)==expanded(native_topic) || cloud_topic_==expanded(native_topic);
        if(!native_mode_ && use_support) {
            native_=create_subscription<Cloud>(native_topic,qos,
                [this](Cloud::ConstSharedPtr m,const rclcpp::MessageInfo& info){on_native(std::move(m),info);});
            // Account for two distinct configured names remapped onto a single ROS topic.
            native_mode_=cloud_topic_==native_->get_topic_name();
            if(native_mode_) native_.reset();
            else support_=std::make_unique<LioSurfaceSupport>(config.radius_m);
        }
        source_kind_=native_mode_ ? "lio_accumulated_centroid" : "lio_registered_return";
        const auto registered_topic=declare_parameter<std::string>("registered_ray_topic","/cloud_registered");
        if(native_mode_ && lidar_->enabled()) {
            rays_=create_subscription<Cloud>(registered_topic,qos,
                [this](Cloud::ConstSharedPtr m,const rclcpp::MessageInfo& info){on_rays(std::move(m),info);});
            if(cloud_topic_==rays_->get_topic_name()) throw std::invalid_argument("centroid input cannot supply laser rays");
        }
        odom_=create_subscription<Odom>(declare_parameter<std::string>("odom_topic","/Odometry_to_base_link"),
            qos,[this](Odom::ConstSharedPtr m,const rclcpp::MessageInfo& info){
                const auto t=stamp_ns(m->header);
                if(t<=0 || m->header.frame_id!=world_ || m->child_frame_id!=base_ ||
                   !finite(xyz(m->pose.pose.position)) || !good_rotation(m->pose.pose.orientation)) {++bad_input_;return;}
                if(!accept_source(info,odom_source_,odom_->get_publisher_count())) return;
                pending_[t].odom=std::move(m); consume(t);
            });
        info_=create_subscription<Info>(declare_parameter<std::string>("info_topic","/point_lio_enhance/lio_info"),
            qos,[this](Info::ConstSharedPtr m,const rclcpp::MessageInfo& info){
                const auto t=stamp_ns(m->header);
                if(t<=0 || m->header.frame_id!=world_) {++bad_input_;return;}
                if(!accept_source(info,info_source_,info_->get_publisher_count())) return;
                if(!m->tracking_valid && t>=last_stamp_ && t>blocked_pose_ns_) {
                    ++invalid_tracking_;
                    blocked_pose_ns_=t;
                    waiting_origins_.clear();resolved_origins_.clear();sole_z_.reset();
                    memory_->interrupt_pose_continuity();
                    reset_support();reset_rays();
                }
                pending_[t].info=std::move(m); consume(t);
            });
        region_srv_=create_service<srv::GetRegion>("~/get_region",
            [this](std::shared_ptr<srv::GetRegion::Request> req,std::shared_ptr<srv::GetRegion::Response> res){
                region_query(*req,*res);
            });
        locate_srv_=create_service<srv::Locate>("~/locate",
            [this](std::shared_ptr<srv::Locate::Request> req,std::shared_ptr<srv::Locate::Response> res){
                locate_query(*req,*res);
            });
        history_srv_=create_service<srv::GetHistory>("~/get_history",
            [this](std::shared_ptr<srv::GetHistory::Request> req,std::shared_ptr<srv::GetHistory::Response> res){
                history_query(*req,*res);
            });
        scene_srv_=create_service<srv::GetScene>("~/get_scene",
            [this](std::shared_ptr<srv::GetScene::Request> req,std::shared_ptr<srv::GetScene::Response> res){
                scene_query(*req,*res);
            });
        scene_chunk_srv_=create_service<srv::GetSceneChunk>("~/get_scene_chunk",
            [this](std::shared_ptr<srv::GetSceneChunk::Request> req,
                   std::shared_ptr<srv::GetSceneChunk::Response> res){
                const auto stats=memory_->stats();
                if(!handoff_path_.empty()) {res->status="handoff_pending";return;}
                res->session=stats.session;
                res->revision=stats.revision;
                res->frame=world_;
                res->source_kind=source_kind_; res->cloud_topic=cloud_topic_;
                res->chunk=req->chunk;
                res->allocated_slots=memory_->allocated_slots();
                res->stored_points=stats.points;
                res->delta_head=memory_->delta_head();
                auto* offsets=req->include_slot_offsets ? &res->slot_offsets : nullptr;
                res->status=memory_->read_chunk(req->chunk,res->xyz,offsets) ? "ok" : "invalid_request";
                if(res->status=="ok") res->chunk_revision=memory_->chunk_revisions()[req->chunk];
            });
        delta_srv_=create_service<srv::GetSceneDelta>("~/get_scene_delta",
            [this](std::shared_ptr<srv::GetSceneDelta::Request> req,
                   std::shared_ptr<srv::GetSceneDelta::Response> res){
                const auto stats=memory_->stats();
                res->session=stats.session;
                res->head=memory_->delta_head();
                res->revision=stats.revision;
                res->allocated_slots=memory_->allocated_slots();
                res->stored_points=stats.points;
                if(!handoff_path_.empty()) res->status="handoff_pending";
                else if(req->session!=stats.session) res->status="session_changed";
                else res->status=memory_->read_delta(req->after,req->limit ? req->limit : 32768,
                                                     res->next,res->slots,res->xyz);
            });
        diagnostics_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status",1);
        source_pose_=create_publisher<msg::MemoryPose>("~/pose",rclcpp::SensorDataQoS().keep_last(2));
        height_timer_=create_wall_timer(std::chrono::milliseconds(30),[this]{drain_origins();});
        timer_=create_wall_timer(std::chrono::seconds(1),[this]{publish_status();});
    }

    void dropped_reply(const rclcpp::exceptions::RCLError& error) {
        ++dropped_replies_;
        RCLCPP_WARN_THROTTLE(get_logger(), *clock_, 5000, "Client reply dropped: %s", error.what());
    }

private:
    uint32_t integer(const std::string& name,int64_t value,int64_t lo,int64_t hi) {
        const auto n=declare_parameter<int64_t>(name,value);
        if(n<lo || n>hi) throw std::invalid_argument(name+" out of range");
        return static_cast<uint32_t>(n);
    }
    double positive(const std::string& name,double value,double hi) {
        const auto v=declare_parameter<double>(name,value);
        if(!std::isfinite(v) || v<=0 || v>hi) throw std::invalid_argument(name+" out of range");
        return v;
    }
    Stamp duration(const std::string &name,double value,double hi) {
        return static_cast<Stamp>(positive(name,value,hi)*1e9);
    }

    struct Partial {
        Cloud::ConstSharedPtr cloud;
        Odom::ConstSharedPtr odom;
        Info::ConstSharedPtr info;
        bool pose_accepted{};
    };

    struct Source {
        std::optional<Gid> owner;
        std::deque<Gid> retired;
    };

    bool accept_source(const rclcpp::MessageInfo& message,Source& source,size_t publisher_count) {
        Gid gid;
        std::memcpy(gid.data(),message.get_rmw_message_info().publisher_gid.data,gid.size());
        if(publisher_count!=1 ||
           std::find(source.retired.begin(),source.retired.end(),gid)!=source.retired.end()){
            ++bad_input_;return false;
        }
        if(!source.owner) {source.owner=gid;return true;}
        if(*source.owner==gid) return true;
        source.retired.push_back(*source.owner);
        if(source.retired.size()>4) source.retired.pop_front();
        source.owner=gid;
        reset_scene();
        return true;
    }

    void reset_scene() {
        inherited_centroid_cutoff_=0;
        previous_handle_session_=0;
        std::vector<std::uint32_t>().swap(inherited_generations_);
        reset_support();
        native_owner_.reset();
        pending_.clear(); memory_->reset(); depth_->on_pose();
        primary_confirmed_=false; reset_rays();
        clipped_at_session_start_=clipped_points_;
        last_stamp_=last_cloud_stamp_=blocked_pose_ns_=0;
        waiting_origins_.clear();resolved_origins_.clear();sole_z_.reset();
        source_first_=0; last_backwards_=0; recent_stamps_.clear(); ++resets_;
    }

    bool same_lio_node(const std::string& topic) {
        const auto points=get_publishers_info_by_topic(topic);
        const auto odometry=get_publishers_info_by_topic(odom_->get_topic_name());
        const auto health=get_publishers_info_by_topic(info_->get_topic_name());
        if(points.size()!=1 || odometry.size()!=1 || health.size()!=1) return false;
        return points[0].node_name()==odometry[0].node_name() &&
               points[0].node_namespace()==odometry[0].node_namespace() &&
               points[0].node_name()==health[0].node_name() &&
               points[0].node_namespace()==health[0].node_namespace();
    }
    void reset_rays() {
        lidar_->reset(); pending_rays_.clear();ray_owner_.reset();
    }
    void on_rays(Cloud::ConstSharedPtr cloud,const rclcpp::MessageInfo& message) {
        const auto t=stamp_ns(cloud->header);
        if(t<=blocked_pose_ns_ || cloud->header.frame_id!=world_ || !read_layout(*cloud)) return;
        Gid gid;
        std::memcpy(gid.data(),message.get_rmw_message_info().publisher_gid.data,gid.size());
        if(rays_->get_publisher_count()!=1) {reset_rays();return;}
        if(ray_owner_!=gid) {
            reset_rays();
            if(!same_lio_node(rays_->get_topic_name())) return;
            ray_owner_=gid;
        }
        if(t<=last_stamp_) {
            if(last_stamp_-t<=250000000 && std::binary_search(recent_stamps_.begin(),recent_stamps_.end(),t))
                submit_rays(t,*cloud);
        } else {
            pending_rays_[t]=std::move(cloud);
            while(pending_rays_.size()>3) pending_rays_.erase(pending_rays_.begin());
        }
    }
    void submit_rays(Stamp t,const Cloud& cloud) {
        const auto layout=read_layout(cloud);
        const auto count=static_cast<size_t>(cloud.width)*cloud.height;
        if(!layout || count>24576) {++ray_input_rejected_;return;}
        std::vector<Vec3> points;
        points.reserve(count);
        for(size_t i=0;i<count;++i) points.push_back(read_xyz(cloud,*layout,i));
        lidar_->registered_scan(t,points);
    }

    void reset_support() {
        pending_native_.clear();
        if(support_) support_->reset();
    }

    void on_native(Cloud::ConstSharedPtr cloud,const rclcpp::MessageInfo& info) {
        const auto t=stamp_ns(cloud->header);
        const auto layout=read_layout(*cloud);
        if(!layout || t<=0 || cloud->header.frame_id!=world_) return;
        Gid gid;
        std::memcpy(gid.data(),info.get_rmw_message_info().publisher_gid.data,gid.size());
        if(native_->get_publisher_count()!=1 || cloud_->get_publisher_count()!=1) {
            reset_support(); native_owner_.reset(); return;
        }
        if(!native_owner_ || gid!=*native_owner_) {
            reset_support(); native_owner_.reset();
            const auto native_pubs=get_publishers_info_by_topic(native_->get_topic_name());
            const auto raw_pubs=get_publishers_info_by_topic(cloud_->get_topic_name());
            if(native_pubs.size()!=1 || raw_pubs.size()!=1 ||
               native_pubs[0].node_name()!=raw_pubs[0].node_name() ||
               native_pubs[0].node_namespace()!=raw_pubs[0].node_namespace()) return;
            native_owner_=gid;
        }
        if(t<=blocked_pose_ns_) return;
        if(t<=last_cloud_stamp_) ingest_native(t,*cloud,*layout);
        else {
            pending_native_[t]=std::move(cloud);
            while(pending_native_.size()>3) pending_native_.erase(pending_native_.begin());
        }
    }

    void ingest_native(Stamp t,const Cloud& cloud,const Layout& layout) {
        if(!support_->begin_native(t)) return;
        const size_t count=static_cast<size_t>(cloud.width)*cloud.height;
        const size_t take=std::min<size_t>(count,8192);
        for(size_t j=0;j<take;++j) support_->native_point(read_xyz(cloud,layout,j*count/take));
    }

    bool pose_fresh() const {
        if(!last_stamp_ || blocked_pose_ns_>=last_stamp_) return false;
        const auto age=clock_->now().nanoseconds()-last_stamp_;
        return age>=-50000000 && age<=fresh_ns_ && (Clock::now()-last_receive_)<=std::chrono::nanoseconds(fresh_ns_);
    }

    const char* map_state() const {
        if(!last_stamp_) return "no_valid_pose";
        if(!pose_fresh()) return "stale_pose";
        if(!sole_z_) return "waiting_for_measured_sole";
        if(mask_configured_ && !mask_valid_) return "self_filter_unavailable";
        const auto age=clock_->now().nanoseconds()-last_cloud_stamp_;
        if(!last_cloud_stamp_ || last_cloud_stamp_<=blocked_pose_ns_ || age< -50000000 ||
           age>fresh_ns_ || Clock::now()-last_cloud_receive_>std::chrono::nanoseconds(fresh_ns_))
            return "stale_cloud";
        return "ok";
    }
    bool map_fresh() const {return std::strcmp(map_state(),"ok")==0;}

    bool trust_depth(Stamp t) const {
        if(!last_stamp_ || t<source_first_ || t<=blocked_pose_ns_) return false;
        // An exact LIO pose, or two nearby valid poses flanking the depth acquisition.
        auto upper=std::lower_bound(recent_stamps_.begin(),recent_stamps_.end(),t);
        if(upper==recent_stamps_.end()) return false;
        if(*upper==t) return true;
        if(upper==recent_stamps_.begin()) return false;
        auto lower=std::prev(upper);
        return *lower>blocked_pose_ns_ && *upper-t<=200000000 && t-*lower<=200000000;
    }

    void consume(Stamp t) {
        auto it=pending_.find(t);
        if(it!=pending_.end() && it->second.odom && it->second.info){
            // A pose is useful for retention and reprojection even during a cloud dropout.
            // Move the partial before accepting it: an epoch reset may clear the whole queue.
            Partial p=std::move(it->second);pending_.erase(it);
            if(p.info->tracking_valid && (p.pose_accepted || accept_pose(t,*p.odom))){
                if(p.cloud) {
                    auto waiting=waiting_origins_.find(t);
                    if(waiting!=waiting_origins_.end()) {
                        waiting->second.cloud=std::move(p.cloud);
                        drain_origins();
                    } else {
                        const auto resolved=resolved_origins_.find(t);
                        if(resolved!=resolved_origins_.end()) integrate(t,*p.cloud,resolved->second);
                        else ++late_;
                    }
                } else {
                    p.pose_accepted=true;
                    pending_.emplace(t,std::move(p));
                }
                depth_->on_pose();
            }
        }
        while(pending_.size()>kPendingLimit){pending_.erase(pending_.begin());++unpaired_;}
    }

    void restore_handoff(Stamp t,const Odom& odom) {
        namespace fs=std::filesystem;
        namespace pt=boost::property_tree;
        pt::ptree header;
        pt::read_json(handoff_path_,header);
        const auto cutoff=header.get<Stamp>("cutoff_ns");
        const auto gate=header.get<Stamp>("verified_pose_ns",cutoff);
        auto gid_hex=[](const Gid& id) {
            constexpr char hex[]="0123456789abcdef";
            std::string value;
            for (auto b:id) {value+=hex[b>>4];value+=hex[b&15];}
            return value;
        };
        // The manifest uses endpoint GUIDs from graph discovery. Foxy's Cyclone RMW
        // uses its writer instance handle in MessageInfo. Compare like representations.
        const auto op=get_publishers_info_by_topic(odom_->get_topic_name());
        const auto hp=get_publishers_info_by_topic(info_->get_topic_name());
        if(!odom_source_.owner || !info_source_.owner || op.size()!=1 || hp.size()!=1)
            throw std::runtime_error("nonunique handoff LIO endpoints");
        const auto og=gid_hex(op[0].endpoint_gid()),hg=gid_hex(hp[0].endpoint_gid());
        RCLCPP_INFO(get_logger(),"Checking handoff discovery GUIDs %s / %s; message IDs %s / %s",
            og.c_str(),hg.c_str(),gid_hex(*odom_source_.owner).c_str(),gid_hex(*info_source_.owner).c_str());
        if (!odom_source_.owner || !info_source_.owner || !same_lio_node(cloud_topic_) ||
            header.get<std::string>("odom_gid")!=og ||
            header.get<std::string>("info_gid")!=hg ||
            header.get<std::string>("map_frame")!=world_ || header.get<std::string>("base_frame")!=base_ ||
            header.get<std::string>("source_kind")!="lio_accumulated_centroid" ||
            t<=cutoff || t<=gate || t-gate>120000000000LL)
            throw std::runtime_error("history handoff does not match live localization/time");
        std::array<double,3> pos;std::array<double,4> rot;
        auto unpack=[&](const char* name,auto& out) {
            const auto& values=header.get_child(name);
            if(values.size()!=out.size()) throw std::runtime_error("invalid handoff pose");
            size_t i=0;
            for(const auto& v:values) {
                out[i]=v.second.template get_value<double>();
                if(!std::isfinite(out[i++])) throw std::runtime_error("nonfinite handoff pose");
            }
        };
        unpack("base_xyz",pos);unpack("quat_xyzw",rot);
        const auto current=rigid(odom.pose.pose.position,odom.pose.pose.orientation);
        tf2::Quaternion q(rot[0],rot[1],rot[2],rot[3]);
        if(std::abs(q.length2()-1.)>.01 ||
           (current.getOrigin()-tf2::Vector3(pos[0],pos[1],pos[2])).length()>.12 ||
           current.getRotation().angleShortestPath(q.normalized())>.1)
            throw std::runtime_error("robot moved during stationary history handoff");
        Stats prior{};
        prior.session=header.get<std::uint64_t>("session");prior.revision=header.get<std::uint64_t>("revision");
        prior.points=header.get<std::uint32_t>("count");
        const auto cross=header.get_child_optional("registration");
        if(cross) {
            // A different localization epoch has different map coordinates. Only stable
            // inherited point handles can use the old session; coordinate queries cannot.
            if(!cross->get<bool>("accepted") || cross->get<bool>("control_same_session") ||
               cross->get<std::string>("new.odom_gid")!=og ||
               cross->get<std::string>("new.info_gid")!=hg ||
               cross->get<std::string>("old.odom_gid")!=header.get<std::string>("previous_odom_gid") ||
               cross->get<std::string>("old.info_gid")!=header.get<std::string>("previous_info_gid") ||
               header.get<std::string>("previous_odom_gid")==og)
                throw std::runtime_error("registration epochs do not match the archived and live LIO");
            for(const auto* k:{"distinct_localization","stationary_captures","symmetric_global_coverage",
                    "symmetric_sector_coverage","symmetric_planar_residual","normal_directions",
                    "six_dof_geometry","transform_reproducibility"})
                if(!cross->get<bool>(std::string("checks.")+k)) throw std::runtime_error("registration check failed");
            const auto& matrix=cross->get_child("old_to_new");
            if(matrix.size()!=4) throw std::runtime_error("invalid registration rows");
            std::array<double,12> rigid_matrix{};
            size_t i=0;
            for(const auto& row:matrix) {
                if(row.second.size()!=4) throw std::runtime_error("invalid registration columns");
                for(const auto& element:row.second) {
                    const auto v=element.second.get_value<double>();
                    if(i<12) rigid_matrix[i]=v;
                    else if(v!=(i==15?1.:0.)) throw std::runtime_error("invalid homogeneous registration");
                    ++i;
                }
            }
            if(!memory_->set_anchor_to_map(rigid_matrix)) throw std::runtime_error("invalid rigid history registration");
            previous_handle_session_=prior.session;
            prior.session=memory_->stats().session;
        }
        const auto& s=header.get_child("prior_stats");
        prior.merged=s.get<std::uint64_t>("merged");
        prior.cleared=s.get<std::uint64_t>("cleared");prior.forgotten=s.get<std::uint64_t>("forgotten");
        prior.capacity_replaced=s.get<std::uint64_t>("capacity_replaced");
        prior.measurement_renewed=s.get<std::uint64_t>("measurement_renewed");
        prior.local_detail_replaced=s.get<std::uint64_t>("local_detail_replaced");
        prior.new_bucket_replaced=s.get<std::uint64_t>("new_bucket_replaced");
        prior.bucket_rejected=s.get<std::uint64_t>("bucket_rejected");prior.pool_rejected=s.get<std::uint64_t>("pool_rejected");
        prior.coverage_reserve_rejected=s.get<std::uint64_t>("coverage_reserve_rejected");
        prior.replacement_budget_skipped=s.get<std::uint64_t>("replacement_budget_skipped");
        std::ifstream in(fs::path(handoff_path_).parent_path()/"handoff.records",std::ios::binary);
        memory_->restore_full_history(in,prior,cutoff,header.get<std::uint32_t>("crc32"),
                                     cross?&inherited_generations_:nullptr);
        inherited_centroid_cutoff_=cutoff;
        last_cloud_stamp_=cutoff;
        handoff_path_.clear();
    }

    bool accept_pose(Stamp t,const Odom& odom) {
        if(last_stamp_ && t<=last_stamp_) {
            if(last_stamp_-t < reset_gap_){++late_;return false;}
            // Require two increasing, matching pose/health pairs to accept a backward epoch.
            if(!last_backwards_ || t<=last_backwards_ || t-last_backwards_>reset_gap_) {
                last_backwards_=t; ++late_;return false;
            }
            reset_scene();
        }
        if(t<=blocked_pose_ns_) {++late_;return false;}
        if(!handoff_path_.empty()) {
            // DDS graph discovery can trail the first received data. Wait for owner validation.
            if(!same_lio_node(cloud_topic_)) return false;
            restore_handoff(t,odom);
        }
        const auto base_pose=rigid(odom.pose.pose.position,odom.pose.pose.orientation);
        if(last_stamp_){
            const double dt=(t-last_stamp_)*1e-9;
            const auto angle=base_pose.getRotation().angleShortestPath(pose_.getRotation());
            if((base_pose.getOrigin()-pose_.getOrigin()).length()>jump_margin_+speed_*dt ||
               angle>angle_margin_+angular_speed_*dt)
                reset_scene();
        }
        if(last_stamp_ && t-last_stamp_>pose_gap_) {
            reset_rays();reset_support();recent_stamps_.clear();
            waiting_origins_.clear();resolved_origins_.clear();sole_z_.reset();
            memory_->interrupt_pose_continuity();
        }
        if(!last_stamp_) source_first_=t;
        last_stamp_=t;
        last_backwards_=0;
        pose_=base_pose;
        last_receive_=Clock::now();
        recent_stamps_.push_back(t);
        if(recent_stamps_.size()>32) recent_stamps_.pop_front();
        msg::MemoryPose sample;
        sample.header=odom.header;
        sample.session=memory_->stats().session;
        sample.pose=odom.pose.pose;
        source_pose_->publish(sample);
        ++accepted_poses_;
        // Publishing the physical pose first lets the FK process compute sole_z_m
        // for this very stamp, even on a cold start with an empty history.
        waiting_origins_[t]={coords(base_pose.getOrigin()),{},Clock::now()};
        drain_origins();
        auto rays=pending_rays_.find(t);
        if(rays!=pending_rays_.end()) submit_rays(t,*rays->second);
        pending_rays_.erase(pending_rays_.begin(),pending_rays_.upper_bound(t));
        lidar_->on_pose();
        return true;
    }

    void drain_origins() {
        constexpr Stamp wait_ns=250000000;
        while(!waiting_origins_.empty()) {
            auto it=waiting_origins_.begin();
            const Stamp t=it->first;
            const auto height=lidar_->sole_height(t);
            if(!height) {
                if(last_stamp_-t<wait_ns && Clock::now()-it->second.received<std::chrono::nanoseconds(wait_ns) &&
                   waiting_origins_.size()<=kPendingLimit) return;
                waiting_origins_.erase(it);++missing_sole_;
                sole_z_.reset();memory_->interrupt_pose_continuity();
                continue;
            }
            auto origin=it->second.base;
            origin.z=*height;
            auto cloud=std::move(it->second.cloud);
            waiting_origins_.erase(it);
            const auto advance_start=Clock::now();
            const bool advanced=memory_->update_pose(t,origin);
            retention_us_+=std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-advance_start).count();
            if(!advanced) {++bad_input_;continue;}
            sole_z_=height;
            resolved_origins_[t]=origin;
            while(resolved_origins_.size()>kPendingLimit) resolved_origins_.erase(resolved_origins_.begin());
            if(cloud) integrate(t,*cloud,origin);
            lidar_->on_pose();
        }
    }

    void integrate(Stamp t,const Cloud& cloud,Vec3 source_base) {
        if(t<=last_cloud_stamp_ || t<=blocked_pose_ns_) {
            ++late_;return;
        }
        if(!primary_confirmed_) primary_confirmed_=same_lio_node(cloud_topic_);
        if(!primary_confirmed_) {++bad_input_;return;}
        const auto layout=read_layout(cloud);
        if(!layout) {++bad_input_;return;}
        if(t==memory_->stats().pose_ns) {
            if(!memory_->begin_frame(t,source_base)) {++bad_input_;return;}
        } else {
            if(!memory_->begin_lagged_frame(t,source_base)) {++late_;return;}
            if(native_mode_) ++lagged_native_;
        }
        ++paired_;
        if(!native_mode_ && lidar_->enabled()) submit_rays(t,cloud);
        const auto mask=depth_->body_mask(t);
        mask_configured_=mask.configured; mask_valid_=mask.valid;
        if(mask.configured && !mask.valid) {
            ++masked_frames_;
            reset_support();
        } else {
            if(support_ && native_owner_) {
                const auto q=pose_.getRotation();
                support_->begin_frame(t,coords(pose_.getOrigin()),{q.x(),q.y(),q.z(),q.w()});
            }
            const auto insert_start=Clock::now();
            insert_cloud(cloud,*layout,mask);
            admission_us_+=std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-insert_start).count();
            last_cloud_stamp_=t;last_cloud_receive_=Clock::now();
            // A native increment arriving before its raw frame may only corroborate later frames.
            while(!pending_native_.empty() && pending_native_.begin()->first<=t) {
                auto it=pending_native_.begin();
                if(it->first==t) ingest_native(t,*it->second,*read_layout(*it->second));
                pending_native_.erase(it);
            }
        }
    }

    void insert_cloud(const Cloud& cloud,const Layout &l,const RegisteredBodyMask& mask) {
        const size_t count=static_cast<size_t>(cloud.width)*cloud.height;
        // The validated layout caps payload bytes at 1.5 MiB and point_step at >=12.
        // Preserve all registered returns (at most 131072); only centroids use a sample budget.
        const size_t take=native_mode_ ? std::min<size_t>(count,16000) : count;
        clipped_points_+=count-take;
        for(size_t j=0;j<take;++j){
            const size_t i=take==count ? j : j*count/take;
            Vec3 p=read_xyz(cloud,l,i);
            if(!finite(p)){++nonfinite_;continue;}
            if(mask.configured && mask.contains(p)){++self_removed_;continue;}
            if(native_owner_ && !support_->keep(p)) continue;
            memory_->insert(p);
        }
    }

    std::optional<tf2::Transform> output_transform(const std::string& frame) const {
        if(frame==world_) return tf2::Transform::getIdentity();
        if(frame==base_) return pose_.inverse();
        try{
            // A body-attached TF is resolved at the accepted scan's stamp. Never request latest.
            const auto tr=tf_.lookupTransform(frame,base_,rclcpp::Time(last_stamp_,clock_->get_clock_type())).transform;
            if(!finite(xyz(tr.translation)) || !good_rotation(tr.rotation)) return std::nullopt;
            return rigid(tr.translation,tr.rotation)*pose_.inverse();
        }catch(const tf2::TransformException&){return std::nullopt;}
    }

    template<class Response>
    std::optional<tf2::Transform> prepare(Response& out,uint64_t session,uint64_t revision,
                                           const std::string& target) const {
        auto stats=memory_->stats();
        out.frame=target.empty()?world_:target;
        out.source_kind=source_kind_;out.cloud_topic=cloud_topic_;
        out.session=stats.session;out.revision=stats.revision;
        out.pose_ns=last_stamp_;out.fresh=map_fresh();
        if(!last_stamp_){out.status="no_valid_pose";return std::nullopt;}
        if(session && session!=out.session){out.status="session_mismatch";return std::nullopt;}
        if(revision && revision!=out.revision){out.status="snapshot_expired";return std::nullopt;}
        if(out.frame.size()>192){out.status="invalid_request";return std::nullopt;}
        auto tf=output_transform(out.frame);
        out.status=tf?"ok":"frame_unavailable";
        return tf;
    }

    msg::MemoryPoint describe(const PointView& p,const tf2::Vector3& local,bool current) const {
        msg::MemoryPoint out;
        out.id=p.id.value;
        out.position.x=local.x();out.position.y=local.y();out.position.z=local.z();
        out.first_ns=p.first_ns;out.last_direct_ns=p.last_direct_ns;
        out.evidence_ns=p.evidence_ns;
        out.support_frames=p.support_frames;out.surface=p.surface;
        out.visibility="unknown";out.position_basis="historical_only";
        if (inherited_centroid_cutoff_ && p.last_direct_ns<=inherited_centroid_cutoff_)
            out.position_basis="historical_lio_batch_centroid";
        switch(p.visibility){
            case Evidence::Hit:out.last_evidence="hit";break;
            case Evidence::Occluded:out.last_evidence="occluded";break;
            case Evidence::Passes:out.last_evidence="passes";break;
            default:out.last_evidence="unknown";
        }
        if(current && p.last_direct_ns==last_stamp_){
            out.visibility="direct";out.position_basis=native_mode_ ? "lio_batch_centroid" : "measured";
        }
        if(current && p.evidence_ns>=p.last_direct_ns && p.evidence_ns>=last_stamp_-fresh_ns_){
            if(p.visibility==Evidence::Occluded) out.visibility="occluded";
            if(p.visibility==Evidence::Passes) out.visibility="contradicted";
        }
        return out;
    }

    void scene_query(const srv::GetScene::Request& req,srv::GetScene::Response& out) const {
        const auto stats = memory_->stats();
        if(!handoff_path_.empty()) {out.status="handoff_pending";out.frame=world_;return;}
        out.session=stats.session; out.revision=stats.revision;
        out.source_kind=source_kind_;out.cloud_topic=cloud_topic_;
        out.frame=world_; out.pose_ns=last_stamp_; out.cloud_ns=last_cloud_stamp_;
        out.inherited_centroid_cutoff_ns=inherited_centroid_cutoff_;
        out.point_pool_limit=capacity_;out.horizontal_radius_m=radius_m_;out.height_m=height_m_;
        out.sole_available=sole_z_.has_value() && pose_fresh() && last_stamp_-stats.pose_ns<=fresh_ns_;
        if(out.sole_available) {out.sole_z_m=*sole_z_;out.sole_pose_ns=stats.pose_ns;}
        out.fresh=map_fresh(); out.stored_points=stats.points; out.bucket_cap=bucket_limit_;
        // Include allocated empty chunks so clients can retire geometry removed from a tail block.
        // The single executor serializes this directory with slot mutations and chunk reads.
        out.allocated_slots=memory_->allocated_slots();
        out.delta_head=memory_->delta_head();
        const auto chunks=(out.allocated_slots+Memory::chunk_slots-1)/Memory::chunk_slots;
        const auto& revisions=memory_->chunk_revisions();
        const auto& removals=memory_->chunk_removal_revisions();
        out.chunk_revisions.assign(revisions.begin(),revisions.begin()+chunks);
        out.chunk_removal_revisions.assign(removals.begin(),removals.begin()+chunks);
        if (req.limit>Memory::overview_limit) { out.status="invalid_request"; return; }
        if (!last_stamp_) { out.status="no_valid_pose"; return; }
        out.status=map_state();
        const auto translation=pose_.getOrigin();
        const auto rotation=pose_.getRotation();
        out.base.position.x=translation.x(); out.base.position.y=translation.y(); out.base.position.z=translation.z();
        out.base.orientation.x=rotation.x(); out.base.orientation.y=rotation.y();
        out.base.orientation.z=rotation.z(); out.base.orientation.w=rotation.w();
        const auto points=memory_->overview(req.limit ? req.limit : 4096);
        out.xyz.reserve(points.size()*3);
        for (const auto& point : points) {
            out.xyz.push_back(point.x); out.xyz.push_back(point.y); out.xyz.push_back(point.z);
        }
        out.truncated=points.size()<stats.points;
    }

    void region_query(const srv::GetRegion::Request& req,srv::GetRegion::Response &out) const {
        // Keep the pool summary available even if a frame or requested revision is unavailable.
        // Both reads use the single executor, so the counts and returned revision are atomic to clients.
        const auto stats=memory_->stats();
        out.coverage="query_unavailable";
        out.counter_scope="whole_map_session";
        out.point_pool_limit=capacity_;
        out.bucket_cap=bucket_limit_;
        out.stored_points=stats.points;
        out.coverage_reserve_slots=stats.coverage_reserve_slots;
        out.pool_rejected=stats.pool_rejected;
        out.coverage_reserve_rejected=stats.coverage_reserve_rejected;
        out.local_detail_replaced=stats.local_detail_replaced;
        out.new_bucket_replaced=stats.new_bucket_replaced;
        out.neighbourhood_probes=stats.neighbourhood_probes;
        out.neighbourhood_replaced=stats.neighbourhood_replaced;
        out.weak_detail_requests=stats.weak_detail_requests;
        out.weak_detail_replaced=stats.weak_detail_replaced;
        out.measurement_renewed=stats.measurement_renewed;
        out.replacement_budget_skipped=stats.replacement_budget_skipped;
        out.bucket_rejected=stats.bucket_rejected;
        out.index_rejected=stats.index_rejected;
        out.input_budget_skipped=clipped_points_-clipped_at_session_start_;
        auto tf=prepare(out,req.expected_session,req.expected_revision,req.frame);
        if(!tf) return;
        const Vec3 c=xyz(req.center), h=xyz(req.half_extent);
        if(!finite(c)||!finite(h)||h.x<=0||h.y<=0||h.z<=0||h.x>12||h.y>12||h.z>12||req.limit>4096){
            out.status="invalid_request";return;
        }
        const auto inv=tf->inverse();
        const auto mc=coords(inv*tfvec(c));
        const auto mh=coords(inv.getBasis().absolute()*tfvec(h));
        const auto limit=req.limit?req.limit:256;
        // For rotated ROIs, crop the enclosing map AABB, then test the oriented box exactly.
        const auto candidates=memory_->region(mc,mh,out.frame==world_?limit:4096);
        out.truncated=candidates.truncated;
        for(const auto& p:candidates.points){
            const auto q=(*tf)*tfvec(p.position);
            if(std::abs(q.x()-c.x)>h.x||std::abs(q.y()-c.y)>h.y||std::abs(q.z()-c.z)>h.z)continue;
            if(out.points.size()==limit){out.truncated=true;break;}
            out.points.push_back(describe(p,q,out.fresh));
            if(out.points.size()<=16) {depth_->prioritize(p.id);lidar_->prioritize(p.id);}
        }
        if(out.truncated) out.coverage="retained_samples_only_truncated";
        else if(out.points.empty()) out.coverage="no_retained_samples";
        else out.coverage="retained_samples_only";
    }

    std::uint64_t handle_session(std::uint64_t session,std::uint64_t id) const {
        const auto slot=static_cast<std::uint32_t>(id);
        if(session && session==previous_handle_session_ && slot<inherited_generations_.size() &&
           inherited_generations_[slot]==(id>>32)) return memory_->stats().session;
        return session;
    }

    void locate_query(const srv::Locate::Request& req,srv::Locate::Response& out) const {
        const auto session=handle_session(req.session,req.id);
        auto tf=prepare(out,session,req.expected_revision,req.frame);
        if(!tf) return;
        if(!req.session || !req.id){out.status="invalid_request";return;}
        const PointId id{session,req.id};
        const auto point=memory_->locate(id);
        if(point){
            out.point=describe(*point,(*tf)*tfvec(point->position),out.fresh);
            depth_->prioritize(id);lidar_->prioritize(id);
            return;
        }
        auto events=memory_->history(id,1);
        out.status=events.empty()?"expired_or_unknown_id":reason(events.front().reason);
    }

    void history_query(const srv::GetHistory::Request& req,srv::GetHistory::Response& out) const {
        const auto s=memory_->stats();
        out.session=s.session;out.revision=s.revision;
        if(!req.session || !req.id || req.limit>256){out.status="invalid_request";return;}
        const auto session=handle_session(req.session,req.id);
        if(s.session!=session){out.status="session_mismatch";return;}
        const PointId id{session,req.id};
        if(auto p=memory_->locate(id)){
            out.point_available=true;out.first_ns=p->first_ns;out.last_direct_ns=p->last_direct_ns;
        }
        for(const auto &event:memory_->history(id,req.limit?req.limit:32)){
            msg::MemoryEvent e;e.id=event.id.value;e.stamp_ns=event.stamp_ns;e.reason=reason(event.reason);
            out.events.push_back(std::move(e));
        }
        out.status=out.point_available||!out.events.empty()?"ok":"expired_or_unknown_id";
    }

    void publish_status() {
        diagnostic_msgs::msg::DiagnosticArray msg;
        msg.header.stamp=now();
        Status status;status.name="spatial_memory";status.hardware_id="g1";
        const auto state=map_state();
        const bool healthy=std::strcmp(state,"ok")==0;
        status.level=healthy?Status::OK:Status::WARN;
        status.message=healthy?"tracking":state;
        auto field=[&status](const char* key,auto value){
            diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=std::to_string(value);status.values.push_back(std::move(kv));};
        auto text_field=[&status](const char* key,const std::string& value) {
            diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=value;status.values.push_back(std::move(kv));};
        text_field("source_kind",source_kind_);text_field("cloud_topic",cloud_topic_);
        field("inherited_centroid_cutoff_ns",inherited_centroid_cutoff_);
        field("lagged_native_frames",lagged_native_);
        field("lio_surface_support_enabled",bool(support_));
        if(support_) {
            const auto f=support_->stats();
            field("support_stable_tests",f.stable_tests); field("support_withheld",f.suppressed);
            field("support_feature_kept",f.sparse_feature_kept); field("support_unfiltered_frames",f.complete_frames);
            field("support_native_frames",f.native_frames); field("support_resets",f.resets);
            field("support_tiles",f.tiles); field("support_stable_tiles",f.stable_tiles);
            field("support_tile_limit_hits",f.unsupported_tiles); field("support_fit_budget_skipped",f.fit_budget_skipped);
        }
        const auto s=memory_->stats();
        field("session",s.session);field("revision",s.revision);field("pose_ns",s.pose_ns);
        field("dropped_service_replies",dropped_replies_);
        field("session_start_ns",source_first_);field("accepted_poses",accepted_poses_);
        diagnostic_msgs::msg::KeyValue map;map.key="map_frame";map.value=world_;
        status.values.push_back(std::move(map));
        field("frame_ns",s.frame_ns);field("points",s.points);field("buckets",s.buckets);field("blocks",s.blocks);
        field("point_pool_limit",capacity_);field("bucket_cap",bucket_limit_);field("fixed_bytes",s.fixed_bytes);
        field("horizontal_radius_m",radius_m_);field("height_m",height_m_);
        field("sole_available",sole_z_.has_value());if(sole_z_) field("sole_z_m",*sole_z_);
        field("missing_sole_frames",missing_sole_);field("height_clipped",s.height_clipped);
        field("far_replaced",s.far_replaced);field("stale_cell_replaced",s.stale_cell_replaced);
        field("merged",s.merged);field("bucket_rejected",s.bucket_rejected);field("pool_rejected",s.pool_rejected);
        field("index_rejected",s.index_rejected);field("range_rejected",s.range_rejected);
        field("coverage_reserve_slots",s.coverage_reserve_slots);field("coverage_reserve_rejected",s.coverage_reserve_rejected);
        field("capacity_replaced",s.capacity_replaced);field("cleared",s.cleared);field("forgotten",s.forgotten);
        field("local_detail_replaced",s.local_detail_replaced);field("new_bucket_replaced",s.new_bucket_replaced);
        field("measurement_renewed",s.measurement_renewed);
        field("neighbourhood_probes",s.neighbourhood_probes);
        field("neighbourhood_replaced",s.neighbourhood_replaced);
        field("weak_detail_requests",s.weak_detail_requests);field("weak_detail_replaced",s.weak_detail_replaced);
        field("replacement_budget_skipped",s.replacement_budget_skipped);
        field("pose_gaps",s.pose_gaps);field("paired_frames",paired_);field("unpaired_evictions",unpaired_);
        field("pending_stamps",pending_.size());field("late_pairs",late_);field("session_resets",resets_);
        field("invalid_tracking",invalid_tracking_);field("bad_input",bad_input_);field("nonfinite_points",nonfinite_);
        field("input_budget_skipped",clipped_points_);field("self_filter_configured",mask_configured_);
        field("self_filter_valid",mask_valid_);field("self_points_rejected",self_removed_);field("self_unavailable_frames",masked_frames_);
        const auto ls=lidar_->counters();
        field("lidar_visibility_enabled",lidar_->enabled());field("lidar_frames",ls.frames);
        field("lidar_processed",ls.processed);field("lidar_input_rejected",ls.input_rejected+ray_input_rejected_);
        field("lidar_tf_rejected",ls.tf_rejected);field("lidar_body_rejected",ls.body_rejected);
        field("lidar_motion_rejected",ls.motion_rejected);field("lidar_unknown",ls.unknown);
        field("lidar_occluded",ls.occluded);field("lidar_passes",ls.passed);field("lidar_cleared",ls.cleared);
        field("lidar_ray_cells",ls.ray_cells);field("lidar_covered_cells",ls.covered_cells);
        field("lidar_cell_queries",ls.cell_queries);field("lidar_cell_points",ls.cell_points);
        field("lidar_body_rays",ls.body_rays);
        field("retention_wall_us",retention_us_);field("admission_wall_us",admission_us_);
        const auto ds=depth_->counters();
        field("depth_images",ds.images);field("depth_processed",ds.processed);field("depth_rejected",ds.rejected);
        field("depth_hits",ds.matched);field("depth_occluded",ds.shadowed);field("depth_passes",ds.passed);
        field("depth_unknown",ds.unknown);
        msg.status.push_back(std::move(status));diagnostics_->publish(msg);
    }

    rclcpp::Clock::SharedPtr clock_;
    // Cumulative elapsed time in spatial clipping and measured endpoint admission.
    // Difference two diagnostic samples to measure either cost under live pool pressure.
    std::uint64_t retention_us_{},admission_us_{};
    tf2_ros::Buffer tf_;
    tf2_ros::TransformListener listener_;
    std::unique_ptr<Memory> memory_;
    std::unique_ptr<DepthAdapter> depth_;
    std::unique_ptr<LidarAdapter> lidar_;
    rclcpp::Subscription<Cloud>::SharedPtr rays_;
    std::map<Stamp,Cloud::ConstSharedPtr> pending_rays_;
    std::optional<Gid> ray_owner_;
    bool primary_confirmed_{};
    Stamp pose_gap_{};
    rclcpp::Subscription<Cloud>::SharedPtr cloud_;
    rclcpp::Subscription<Odom>::SharedPtr odom_;
    rclcpp::Subscription<Info>::SharedPtr info_;
    rclcpp::Service<srv::GetRegion>::SharedPtr region_srv_;
    rclcpp::Service<srv::Locate>::SharedPtr locate_srv_;
    rclcpp::Service<srv::GetHistory>::SharedPtr history_srv_;
    rclcpp::Service<srv::GetScene>::SharedPtr scene_srv_;
    rclcpp::Service<srv::GetSceneChunk>::SharedPtr scene_chunk_srv_;
    rclcpp::Service<srv::GetSceneDelta>::SharedPtr delta_srv_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
    rclcpp::Publisher<msg::MemoryPose>::SharedPtr source_pose_;
    struct WaitingOrigin {Vec3 base;Cloud::ConstSharedPtr cloud;Clock::time_point received;};
    std::map<Stamp,WaitingOrigin> waiting_origins_;
    std::map<Stamp,Vec3> resolved_origins_;
    std::optional<double> sole_z_;
    uint64_t missing_sole_{};
    double radius_m_{},height_m_{};
    rclcpp::TimerBase::SharedPtr timer_,height_timer_;
    tf2::Transform pose_{tf2::Transform::getIdentity()};
    std::map<Stamp,Partial> pending_;
    Source cloud_source_,odom_source_,info_source_;
    std::unique_ptr<LioSurfaceSupport> support_;
    std::optional<Gid> native_owner_;
    rclcpp::Subscription<Cloud>::SharedPtr native_;
    std::map<Stamp,Cloud::ConstSharedPtr> pending_native_;
    std::deque<Stamp> recent_stamps_;
    Clock::time_point last_receive_{},last_cloud_receive_{};
    int64_t last_stamp_{},last_cloud_stamp_{},last_backwards_{},blocked_pose_ns_{},source_first_{},fresh_ns_{},reset_gap_{};
    double speed_{},jump_margin_{},angular_speed_{},angle_margin_{};
    uint32_t capacity_{},bucket_limit_{};
    uint64_t dropped_replies_{};
    std::string world_,base_,cloud_topic_,source_kind_;
    std::string handoff_path_;
    Stamp inherited_centroid_cutoff_{};
    std::uint64_t previous_handle_session_{};
    std::vector<std::uint32_t> inherited_generations_;
    bool native_mode_{};
    std::uint64_t lagged_native_{};
    uint64_t accepted_poses_{},paired_{},bad_input_{},nonfinite_{},unpaired_{},late_{},resets_{},invalid_tracking_{},
             ray_input_rejected_{},clipped_points_{},clipped_at_session_start_{},self_removed_{},masked_frames_{};
    bool mask_configured_{},mask_valid_{};
};

} // namespace g1_spatial_memory

int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    try {
        // All callbacks that access Memory share this single-threaded executor.
        auto node=std::make_shared<g1_spatial_memory::SpatialNode>();
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        g1_spatial_memory::spin_readonly(executor,
            [&node](const auto& error){ node->dropped_reply(error); });
    } catch(const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("spatial_memory"),"%s",e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
