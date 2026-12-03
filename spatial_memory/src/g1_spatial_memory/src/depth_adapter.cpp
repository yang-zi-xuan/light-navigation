#include "g1_spatial_memory/depth_adapter.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>

namespace g1_spatial_memory {
namespace {
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Joints = sensor_msgs::msg::JointState;
using I64 = std::int64_t;
constexpr I64 max_lag_ns = 200000000;
constexpr I64 cohort_ns = 600000000;
constexpr std::size_t max_images = 3;
using Writer = std::array<std::uint8_t,RMW_GID_STORAGE_SIZE>;

// A topic and identical frame names can be shared by unrelated publishers. Pin each qualified
// stream to its original DDS writer until restart. Requalify the profile after a device restart.
bool accept_writer(std::optional<Writer> &qualified, const rclcpp::MessageInfo &source,
                   std::size_t publishers) {
    if (publishers!=1) return false;
    Writer id;
    std::memcpy(id.data(),source.get_rmw_message_info().publisher_gid.data,id.size());
    if (!qualified) qualified=id;
    return id==*qualified;
}

I64 stamp(const builtin_interfaces::msg::Time &t) {
    if (t.sec < 0 || t.nanosec >= 1000000000u) return 0;
    return static_cast<I64>(t.sec)*1000000000 + t.nanosec;
}

struct Rigid {
    double x{}, y{}, z{}, w{1.0};
    Vec3 translation;
    Vec3 apply(Vec3 p) const {
        const Vec3 cross{2*(y*p.z-z*p.y),2*(z*p.x-x*p.z),2*(x*p.y-y*p.x)};
        return {p.x+w*cross.x+y*cross.z-z*cross.y+translation.x,
                p.y+w*cross.y+z*cross.x-x*cross.z+translation.y,
                p.z+w*cross.z+x*cross.y-y*cross.x+translation.z};
    }
};

std::optional<DepthView> depth_view(const Image &image, const Info &info,
                                    double scale, bool rectified) {
    if (info.header.frame_id != image.header.frame_id || info.width != image.width ||
        info.height != image.height || info.binning_x > 1 || info.binning_y > 1 ||
        info.roi.x_offset || info.roi.y_offset || info.roi.do_rectify ||
        (info.roi.width && info.roi.width != image.width) ||
        (info.roi.height && info.roi.height != image.height) || image.is_bigendian > 1)
        return {};
    DepthView v;
    if (image.encoding == "16UC1") { v.format = DepthFormat::U16; v.scale_m = scale; }
    else if (image.encoding == "32FC1") { v.format = DepthFormat::Float32; v.scale_m = 1.0; }
    else return {};
    if (rectified) {
        // R rotates the ray relative to the optical TF. Only the identity case is implemented.
        const std::array<double,9> identity{1,0,0,0,1,0,0,0,1};
        const auto &p = info.p;
        if (info.r != identity || p[1]!=0 || p[3]!=0 || p[4]!=0 || p[7]!=0 ||
            p[8]!=0 || p[9]!=0 || p[10]!=1 || p[11]!=0) return {};
        v.fx=p[0]; v.fy=p[5]; v.cx=p[2]; v.cy=p[6];
    } else {
        // Missing D in the shared image publisher is an unknown distortion model.
        if (info.distortion_model!="plumb_bob" || info.d.size()!=5 ||
            !std::all_of(info.d.begin(),info.d.end(),[](double d){ return d==0; })) return {};
        const auto &k = info.k;
        if (k[1]!=0 || k[3]!=0 || k[6]!=0 || k[7]!=0 || k[8]!=1) return {};
        v.fx=k[0]; v.fy=k[4]; v.cx=k[2]; v.cy=k[5];
    }
    v.bytes=image.data.data(); v.size=image.data.size(); v.width=image.width; v.height=image.height;
    v.stride=image.step; v.big_endian=image.is_bigendian!=0;
    return v.valid() ? std::optional<DepthView>{v} : std::nullopt;
}
}  // namespace

struct DepthAdapter::Impl {
    rclcpp::Node &node;
    tf2_ros::Buffer &tf;
    Memory &memory;
    std::function<bool(I64)> trusted;
    std::string map_frame, optical;
    std::vector<std::string> links, required;
    std::vector<double> xyzr;
    double padding{}, scale{};
    I64 joint_slop{};
    bool body_configured{}, rectified{};
    DepthLimits limits;
    std::uint32_t work{}, cursor{}, next_cursor{};
    I64 last_processed{}, cohort_start{};
    std::uint64_t session{};
    DepthCounters totals;
    std::optional<Writer> joint_writer, image_writer, info_writer;
    std::optional<std::array<double,7>> qualified_camera;
    std::deque<I64> joint_samples;
    std::deque<PointId> focus;
    std::map<I64,Image::ConstSharedPtr> images;
    std::map<I64,Info::ConstSharedPtr> infos;
    rclcpp::Subscription<Joints>::SharedPtr joint_sub;
    rclcpp::Subscription<Image>::SharedPtr image_sub;
    rclcpp::Subscription<Info>::SharedPtr info_sub;

    Impl(rclcpp::Node &n, tf2_ros::Buffer &b, Memory &m, std::function<bool(I64)> trust,
         const std::string &map) : node(n),tf(b),memory(m),trusted(std::move(trust)),map_frame(map) {
        const bool enabled = n.declare_parameter<bool>("depth_enabled",false);
        const bool verified = n.declare_parameter<bool>("depth_geometry_verified",false);
        optical = n.declare_parameter<std::string>("depth_optical_frame","");
        scale = n.declare_parameter<double>("depth_unit_m",0.0);
        rectified = n.declare_parameter<bool>("depth_rectified",false);
        limits.near_m = n.declare_parameter<double>("depth_near_m",limits.near_m);
        limits.far_m = n.declare_parameter<double>("depth_far_m",limits.far_m);
        limits.axial_tolerance_m = n.declare_parameter<double>("depth_axial_tolerance_m",limits.axial_tolerance_m);
        limits.max_patch_span_m = n.declare_parameter<double>("depth_max_patch_span_m",limits.max_patch_span_m);
        limits.lateral_error_m = n.declare_parameter<double>("depth_lateral_error_m",limits.lateral_error_m);
        limits.coverage_m = n.declare_parameter<double>("depth_coverage_m",limits.coverage_m);
        const auto count = n.declare_parameter<int>("depth_sample_budget",1024);
        const bool body_verified = n.declare_parameter<bool>("body_model_verified",false);
        links = n.declare_parameter<std::vector<std::string>>("body_sphere_links",std::vector<std::string>{});
        xyzr = n.declare_parameter<std::vector<double>>("body_spheres_xyzr",std::vector<double>{});
        required = n.declare_parameter<std::vector<std::string>>("body_required_joints",std::vector<std::string>{});
        padding = n.declare_parameter<double>("body_sweep_padding_m",0.0);
        const auto slop = n.declare_parameter<int>("body_joint_slop_ms",60);
        body_configured = body_verified || !links.empty() || !xyzr.empty() || !required.empty();
        if (body_configured) {
            const std::set<std::string> unique(required.begin(),required.end());
            if (!body_verified || links.empty() || links.size()>128 || xyzr.size()!=4*links.size() ||
                required.empty() || required.size()>128 || unique.size()!=required.size() ||
                unique.count("") || std::find(links.begin(),links.end(),"")!=links.end() ||
                !std::isfinite(padding) || padding<0 || slop<=0 || slop>200 ||
                !std::all_of(xyzr.begin(),xyzr.end(),[](double d){return std::isfinite(d);}))
                throw std::invalid_argument("incomplete or unverified body sphere envelope");
            for (std::size_t i=0;i<links.size();++i)
                if (!(xyzr[4*i+3]>0)) throw std::invalid_argument("body sphere radius must be positive");
            joint_slop=static_cast<I64>(slop)*1000000;
            joint_sub=n.create_subscription<Joints>("/sensors/g1/joint_states",rclcpp::SensorDataQoS(),
                [this](Joints::ConstSharedPtr j,const rclcpp::MessageInfo &source){
                    if (accept_writer(joint_writer,source,joint_sub->get_publisher_count())) joint_input(*j);
                    else joint_samples.clear();
                });
        }
        if (!enabled) return;
        if (!body_configured || !verified || optical.empty() || !limits.valid() ||
            !std::isfinite(scale) || scale<0 || count<1 || count>8192)
            throw std::invalid_argument("depth requires qualified optical model, bounds and complete body envelope");
        work=static_cast<std::uint32_t>(count);
        image_sub=n.create_subscription<Image>("/sensors/depth/image_raw",rclcpp::SensorDataQoS(),
            [this](Image::ConstSharedPtr msg,const rclcpp::MessageInfo &source){
                ++totals.images;
                const auto t=stamp(msg->header.stamp);
                if (!accept_writer(image_writer,source,image_sub->get_publisher_count()) ||
                    t<=last_processed || msg->header.frame_id!=optical ||
                    msg->data.size()>16u*1024u*1024u) {++totals.rejected;return;}
                if (!images.emplace(t,msg).second) {++totals.rejected;return;}
                while (images.size()>max_images) {images.erase(images.begin());++totals.rejected;}
                drain();
            });
        info_sub=n.create_subscription<Info>("/sensors/depth/camera_info",rclcpp::SensorDataQoS(),
            [this](Info::ConstSharedPtr msg,const rclcpp::MessageInfo &source){
                const auto t=stamp(msg->header.stamp);
                if (!accept_writer(info_writer,source,info_sub->get_publisher_count()) ||
                    t<=last_processed || msg->header.frame_id!=optical || msg->d.size()>16) return;
                infos.emplace(t,msg);
                while (infos.size()>8) infos.erase(infos.begin());
                drain();
            });
    }

    void joint_input(const Joints &j) {
        const auto t=stamp(j.header.stamp);
        if (!t || j.name.size()!=j.position.size() || j.name.size()>256 ||
            (!joint_samples.empty() && t<=joint_samples.back())) return;
        for (const auto &name : required) {
            const auto pos=std::find(j.name.begin(),j.name.end(),name);
            if (pos==j.name.end() || !std::isfinite(j.position[pos-j.name.begin()]) ||
                std::find(pos+1,j.name.end(),name)!=j.name.end()) return;
        }
        joint_samples.push_back(t);
        while (joint_samples.size()>256 || t-joint_samples.front()>2000000000)
            joint_samples.pop_front();
        drain();
    }

    std::optional<Rigid> transform(const std::string &target, const std::string &source,I64 t) const {
        if (target==source) return Rigid{};
        try {
            const auto h=tf.lookupTransform(target,source,rclcpp::Time(t,node.get_clock()->get_clock_type()));
            const auto &p=h.transform.translation; const auto &q=h.transform.rotation;
            const double norm=std::hypot(std::hypot(q.x,q.y),std::hypot(q.z,q.w));
            if (std::abs(norm-1.0)>1e-4 || !std::isfinite(norm) || !std::isfinite(p.x) ||
                !std::isfinite(p.y) || !std::isfinite(p.z)) return {};
            return Rigid{q.x/norm,q.y/norm,q.z/norm,q.w/norm,{p.x,p.y,p.z}};
        } catch (const tf2::TransformException &) { return {}; }
    }

    RegisteredBodyMask mask(I64 t,const std::string &target) const {
        RegisteredBodyMask result{body_configured,false,{}};
        if (!body_configured || t<=0 || !trusted(t) || joint_sub->get_publisher_count()!=1 ||
            (session && session!=memory.stats().session)) return result;
        // A sample at t or two complete named observations bracketing t are required.
        const auto upper=std::lower_bound(joint_samples.begin(),joint_samples.end(),t);
        if (upper==joint_samples.end() || (*upper!=t &&
            (upper==joint_samples.begin() || *upper-t>joint_slop || t-*(upper-1)>joint_slop))) return result;
        result.spheres.reserve(links.size());
        std::map<std::string,Rigid> transforms;
        for (std::size_t i=0;i<links.size();++i) {
            auto found=transforms.find(links[i]);
            if (found==transforms.end()) {
                auto h=transform(target,links[i],t);
                if (!h) return result;
                found=transforms.emplace(links[i],*h).first;
            }
            const double *s=xyzr.data()+4*i;
            result.spheres.push_back({found->second.apply({s[0],s[1],s[2]}),s[3]+padding});
        }
        result.valid=true;
        return result;
    }

    // Return false only for transient missing time support. Retain the pair until the bounded
    // time window expires or its TF and joint observations arrive.
    bool process(const Image &image,const Info &info,I64 t) {
        const auto view=depth_view(image,info,scale,rectified);
        if (!view) {++totals.rejected;return true;}
        const std::array<double,7> camera{double(view->width),double(view->height),view->fx,view->fy,
                                         view->cx,view->cy,view->scale_m};
        if ((qualified_camera && camera!=*qualified_camera) || image_sub->get_publisher_count()!=1 ||
            info_sub->get_publisher_count()!=1) {++totals.rejected;return true;}
        if (!trusted(t)) return false;
        auto body=mask(t,optical);
        const auto h=transform(optical,map_frame,t);
        if (!body.valid || !h) return false;
        DepthVisibility checker(*view,limits,std::move(body));
        if (!checker.ready()) {++totals.rejected;return true;}
        qualified_camera=camera;
        // Revisit a bounded cohort for more than the core's independent-frame confirmation
        // interval, then advance across slots even when many views fall outside the field of view.
        if (!cohort_start || t-cohort_start>cohort_ns) {
            cursor=next_cursor; cohort_start=t;
        }
        auto check=[&](const PointView &point) {
            if (point.last_direct_ns>=t) return;
            const auto evidence=checker.classify(h->apply(point.position));
            if (evidence==Evidence::Unknown) {++totals.unknown;return;}
            if (!memory.observe(point.id,t,evidence)) return;
            if (evidence==Evidence::Hit) ++totals.matched;
            else if (evidence==Evidence::Occluded) ++totals.shadowed;
            else ++totals.passed;
        };
        std::set<std::uint64_t> checked;
        for (auto it=focus.begin();it!=focus.end();) {
            const auto point=memory.locate(*it);
            if (!point) {it=focus.erase(it);continue;}
            checked.insert(it->value);
            check(*point);
            ++it;
        }
        next_cursor=cursor;
        for (const auto &point : memory.sample(next_cursor,work-checked.size()))
            if (!checked.count(point.id.value)) check(point);
        ++totals.processed;
        return true;
    }

    void drain() {
        const auto now=memory.stats();
        if (session!=now.session) {
            if (session) {
                totals.rejected+=images.size(); images.clear(); infos.clear(); joint_samples.clear();
                focus.clear(); cursor=next_cursor=0; cohort_start=last_processed=0;
            }
            session=now.session;
        }
        while (!images.empty()) {
            const auto frame=images.begin();
            const auto t=frame->first;
            // Strictly wait past t so a same-source-time registered cloud gets first chance to hit.
            if (now.pose_ns<=t) break;
            if (now.pose_ns-t>max_lag_ns) {++totals.rejected;}
            else {
                const auto calibration=infos.find(t);
                if (calibration==infos.end() || !process(*frame->second,*calibration->second,t)) break;
            }
            last_processed=t;
            images.erase(frame);
            infos.erase(infos.begin(),infos.upper_bound(t));
        }
    }
};

DepthAdapter::DepthAdapter(rclcpp::Node &node,tf2_ros::Buffer &tf,Memory &memory,
                           std::function<bool(I64)> trust,const std::string &map_frame)
: impl_(std::make_unique<Impl>(node,tf,memory,std::move(trust),map_frame)) {}
DepthAdapter::~DepthAdapter() = default;
void DepthAdapter::on_pose(){ impl_->drain(); }
void DepthAdapter::prioritize(PointId id) {
    auto &q=impl_->focus;
    if (!impl_->work) return;
    const auto same=[id](const PointId &p){return p.value==id.value && p.session==id.session;};
    q.erase(std::remove_if(q.begin(),q.end(),same),q.end());
    q.push_back(id);
    const auto max_focus=std::clamp(impl_->work/2u,1u,128u);
    if (q.size()>max_focus) q.pop_front();
}
RegisteredBodyMask DepthAdapter::body_mask(I64 t) const { return impl_->mask(t,impl_->map_frame); }
DepthCounters DepthAdapter::counters() const { return impl_->totals; }
}  // namespace g1_spatial_memory
