#include "g1_spatial_memory/lidar_adapter.hpp"
#include "g1_spatial_memory/lidar_visibility.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <sstream>

namespace g1_spatial_memory {
namespace {
using Tree=boost::property_tree::ptree;
using Stamp=std::int64_t;
double distance(Vec3 a, Vec3 b){return std::hypot(std::hypot(a.x-b.x,a.y-b.y),a.z-b.z);}
Vec3 vector3(const Tree& a){
    if(a.size()!=3)throw std::runtime_error("invalid body vector");
    Vec3 v;auto i=a.begin();v.x=(i++)->second.get_value<double>();v.y=(i++)->second.get_value<double>();v.z=i->second.get_value<double>();
    if(!std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z))throw std::runtime_error("invalid body coordinate");
    return v;
}
struct Body {Stamp t; std::vector<LidarCapsule> caps;std::optional<double> sole;};
struct Scan {Stamp t,start;std::vector<Vec3> points;};
}

struct LidarAdapter::Impl{
    rclcpp::Node& node;tf2_ros::Buffer& tf;Memory& mem;std::string map,lidar;
    bool enabled;std::uint32_t work;Stamp last{},block_pass_through{};
    std::uint64_t session{};LidarCounters counts;std::deque<Body> bodies;std::deque<Scan> pending;
    std::deque<PointId> focus;
    LidarSearch search;
    RecentLidarReturns recent;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr body_sub;
    Impl(rclcpp::Node& n,tf2_ros::Buffer& b,Memory& m,const std::string& frame):node(n),tf(b),mem(m),map(frame){
        enabled=n.declare_parameter<bool>("lidar_visibility_enabled",true);
        const auto budget=n.declare_parameter<int>("lidar_visibility_work",1024);
        if(budget<32||budget>4096)throw std::invalid_argument("lidar_visibility_work must be in [32,4096]");
        work=static_cast<unsigned>(budget);
        lidar=n.declare_parameter<std::string>("visibility_lidar_frame","livox_frame");
        if(lidar.empty()||lidar==map)throw std::invalid_argument("invalid visibility_lidar_frame");
        body_sub=n.create_subscription<std_msgs::msg::String>("/spatial_memory/body",rclcpp::SensorDataQoS().keep_last(3),
            [this](std_msgs::msg::String::ConstSharedPtr msg){body(msg->data);});
    }
    void clear(){
        pending.clear();bodies.clear();focus.clear();search.reset();recent={};last=0;session=mem.stats().session;
        block_pass_through=mem.stats().pose_ns+500000001;
    }
    void body(const std::string& text){
        if(session!=mem.stats().session)clear();
        try{
            if(text.size()>131072 || body_sub->get_publisher_count()!=1){bodies.clear();return;}
            std::istringstream in(text);Tree row;boost::property_tree::read_json(in,row);
            if(row.get<int>("schema_version")!=1){bodies.clear();return;}
            // A delayed heartbeat cannot invalidate already measured source-time
            // FK. It contributes no sample. nearest() still enforces timestamp
            // matching separately for both ends of every registered scan.
            const auto status=row.get<std::string>("status");
            if(status=="stale_pose" || status=="stale_joints" || status=="joint_pose_unaligned")return;
            if(status!="ok" || !row.get<bool>("fresh") || row.get<std::string>("frame")!=map ||
               row.get<std::string>("session")!=std::to_string(session)){bodies.clear();return;}
            const auto stamp=row.get<Stamp>("pose_ns"),jt=row.get<Stamp>("joint_ns");
            if(stamp<=0 || jt<=0 || std::llabs(stamp-jt)>80000000)return;
            const auto& segs=row.get_child("segments");
            if(segs.size()<16 || segs.size()>64)return;
            Body v{stamp,{},{}};
            const auto sole=row.get_optional<double>("sole_z_m");
            if(sole && std::isfinite(*sole))v.sole=*sole;
            int hands=0,heads=0,trunks=0;
            for(const auto& item:segs){
                const auto& s=item.second;const auto kind=s.get<std::string>("kind");
                const bool housing=kind=="head";
                hands+=kind=="hand";heads+=housing;trunks+=kind=="trunk";
                // Display capsules describe link centres. Inflate for housing, timing and unmeasured fingers.
                // The mounted LiDAR is 0.18 m from the measured trunk axis.
                // A 15 cm trunk margin enclosed the emitter and vetoed every ray.
                const double extra=kind=="hand"?.22:kind=="trunk"?.035:.10;
                const double radius=s.get<double>("radius_m");
                if(!std::isfinite(radius)||radius<=0||radius>.4)return;
                v.caps.push_back({vector3(s.get_child("a")),vector3(s.get_child("b")),radius+extra,housing,(housing || kind=="trunk")?radius+extra:0.});
            }
            if(hands!=2||heads!=1||trunks!=1){bodies.clear();return;}
            if(!bodies.empty()&&stamp<=bodies.back().t)return;
            bodies.push_back(std::move(v));
            while(bodies.size()>10)bodies.pop_front();
            drain();
        }catch(const std::exception&){bodies.clear();}
    }
    const Body* nearest(Stamp t) const{
        const Body* out=nullptr;
        for(const auto& b:bodies)if(!out||std::llabs(b.t-t)<std::llabs(out->t-t))out=&b;
        return out&&std::llabs(out->t-t)<=65000000?out:nullptr;
    }
    std::optional<ScanPose> pose(Stamp t) const{
        try{
            const auto h=tf.lookupTransform(map,lidar,rclcpp::Time(t,node.get_clock()->get_clock_type())).transform;
            return ScanPose{{h.translation.x,h.translation.y,h.translation.z},
                            {h.rotation.x,h.rotation.y,h.rotation.z,h.rotation.w}};
        }catch(const tf2::TransformException&){return {};}
    }
    void classify(const Scan& s,Vec3 origin,const std::vector<LidarCapsule>& mask){
        LidarVisibility view(origin,s.points,!focus.empty());
        recent.update(s.t,origin,s.points);
        focus.erase(std::remove_if(focus.begin(),focus.end(),[&](PointId id){return !mem.locate(id);}),focus.end());
        search.scan(mem,view,recent,origin,mask,focus,s.t,s.t>block_pass_through,work);
        const auto& result=search.counts();
        counts.unknown=result.unknown;counts.passed=result.passed;
        counts.occluded=result.occluded;counts.cleared=result.cleared;
        counts.ray_cells=result.ray_cells;counts.covered_cells=result.covered_cells;
        counts.cell_queries=result.cell_queries;counts.cell_points=result.cell_points;
        counts.body_rays=result.body_rays;
        ++counts.processed;
    }
    void drain(){
        if(!enabled)return;
        const auto state=mem.stats();
        if(state.session!=session){clear();return;}
        while(!pending.empty()){
            const auto& s=pending.front();
            if(s.t>state.pose_ns)return;
            const auto a=pose(s.start),mid=pose(s.start+(s.t-s.start)/2),z=pose(s.t);
            const auto *before=nearest(s.start),*after=nearest(s.t);
            if(!a||!mid||!z||!before||!after||before==after){
                if(state.pose_ns-s.t<300000000)return;
                block_pass_through=s.t+500000001;
                if(!a||!mid||!z)++counts.tf_rejected;else ++counts.body_rejected;
            }else if(!slow_scan({*a,*mid,*z})){++counts.motion_rejected;block_pass_through=s.t+500000001;}
            else{
                bool matched=before->caps.size()==after->caps.size();
                auto mask=before->caps;
                for(size_t i=0;matched&&i<before->caps.size();++i){
                    const auto& u=before->caps[i];const auto& v=after->caps[i];
                    const double movement=std::max(distance(u.a,v.a),distance(u.b,v.b));
                    matched=u.radius==v.radius && u.sensor_housing==v.sensor_housing &&
                            u.rigid_guard_radius==v.rigid_guard_radius && movement<=.25;
                    // Inflating one capsule by its maximum measured endpoint
                    // travel encloses linear interpolation of both endpoints.
                    mask[i].radius+=movement+.02;
                    // The rigid inner envelope includes the full measured sweep and
                    // 5 mm origin tolerance enforced by slow_scan. The outer
                    // 15 mm band needs independent angular return evidence.
                    if(mask[i].rigid_guard_radius>0)mask[i].rigid_guard_radius+=movement+.005;
                }
                if(!matched){++counts.motion_rejected;block_pass_through=s.t+500000001;}
                else {
                    classify(s,mid->xyz,mask);
                }
            }
            pending.pop_front();
        }
    }
};

LidarAdapter::LidarAdapter(rclcpp::Node& n,tf2_ros::Buffer& b,Memory& m,const std::string& f):
    impl_(std::make_unique<Impl>(n,b,m,f)){}
LidarAdapter::~LidarAdapter()=default;
bool LidarAdapter::enabled() const{return impl_->enabled;}
std::optional<double> LidarAdapter::sole_height(std::int64_t t) const{
    const auto& a=*impl_;
    if(t<=0 || a.session!=a.mem.stats().session || a.body_sub->get_publisher_count()!=1)return {};
    const Body* sample=nullptr;
    // A delayed registered scan can use either neighbour. A newer scan can lag the
    // 10 Hz FK publisher by a frame; cap extrapolation of the height at 150 ms.
    for(const auto& b:a.bodies)if(b.sole && (!sample || std::llabs(b.t-t)<std::llabs(sample->t-t)))sample=&b;
    return sample && std::llabs(sample->t-t)<=150000000 ? sample->sole : std::optional<double>{};
}
void LidarAdapter::on_pose(){impl_->drain();}
void LidarAdapter::reset(){impl_->clear();}
LidarCounters LidarAdapter::counters() const{return impl_->counts;}
void LidarAdapter::registered_scan(Stamp t,const std::vector<Vec3>& p){
    auto& a=*impl_;if(!a.enabled)return;
    if(a.session!=a.mem.stats().session)a.clear();
    ++a.counts.frames;
    if(t<=a.last||p.empty()||p.size()>24576){++a.counts.input_rejected;return;}
    const auto previous=a.last;a.last=t;
    if(!previous||!accepted_lidar_interval(t-previous)){
        ++a.counts.input_rejected;a.block_pass_through=t+500000001;return;
    }
    if(a.pending.size()>=5){
        ++a.counts.input_rejected;a.block_pass_through=a.pending.front().t+500000001;a.pending.pop_front();
    }
    a.pending.push_back({t,std::min(previous,t-105000000),p});
    a.drain();
}
void LidarAdapter::prioritize(PointId id){
    auto& a=*impl_;if(!a.enabled||!id.value||id.session!=a.mem.stats().session)return;
    const auto it=std::find_if(a.focus.begin(),a.focus.end(),[&](PointId p){return p.value==id.value;});
    if(it!=a.focus.end())return;
    const auto budget=std::min<std::size_t>(128,a.work/4);
    if(a.focus.size()>=budget)a.focus.pop_front();
    a.focus.push_back(id);
}
}
