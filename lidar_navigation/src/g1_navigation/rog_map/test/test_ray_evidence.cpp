#include <rog_map/rog_map.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cstring>
#include <iostream>
#include <set>
#include <stdexcept>
#include <thread>

namespace rog_map {
class ROGMapInputTestPeer {
public:
    static void odom(ROGMap &m) {
        auto o=std::make_shared<nav_msgs::msg::Odometry>();
        o->header.frame_id="map";o->header.stamp=rclcpp::Time(1000000000LL);o->pose.pose.orientation.w=1;
        m.odomCallback(o);m.odom_lidarCallback(o);
    }
    static void cloud(ROGMap &m,const PointCloud &p,int64_t stamp) {
        auto msg=std::make_shared<sensor_msgs::msg::PointCloud2>();
        pcl::toROSMsg(p,*msg);msg->header.frame_id="map";msg->header.stamp=rclcpp::Time(stamp);
        m.cloudCallback(msg);m.updateCallback();
    }
    static size_t subscribers(ROGMap &m) {return m.ray_evidence_pub_->get_subscription_count();}
    static void allowNext(ROGMap &m) {m.ray_evidence_last_sent_={};}
    static float miss(ROGMap &m) {return m.cfg_.l_miss;}
    static size_t captured(ROGMap &m) {return m.frame_hit_centers_.size()+m.frame_ray_hashes_.size();}
    static int64_t evidenceStamp(ROGMap &m) {return m.ray_evidence_last_stamp_ns_;}
    static void lidar(ROGMap &m,double y,int64_t stamp) {
        auto o=std::make_shared<nav_msgs::msg::Odometry>();o->header.frame_id="map";
        o->header.stamp=rclcpp::Time(stamp);o->pose.pose.position.y=y;o->pose.pose.orientation.w=1;
        m.odom_lidarCallback(o);
    }
};
}
void require(bool condition,const char *message) {if(!condition) throw std::runtime_error(message);}
rog_map::PointCloud cloud(std::initializer_list<rog_map::Vec3f> points) {
    rog_map::PointCloud result;
    for(const auto &v:points) {pcl::PointXYZI p;p.x=v.x();p.y=v.y();p.z=v.z();p.intensity=1;result.push_back(p);}
    return result;
}
using Cell=std::tuple<int,int,int,int>;
std::set<Cell> decode(const sensor_msgs::msg::PointCloud2 &m) {
    require(m.header.frame_id=="map" && m.point_step==16 && m.fields.size()==4,"Evidence geometry/fields invalid");
    require(m.fields[3].name=="evidence" && m.fields[3].offset==12 && m.fields[3].datatype==2,"Evidence UINT8 field invalid");
    std::set<Cell> out;
    for(size_t i=0;i<m.width;++i) {
        float xyz[3];std::memcpy(xyz,m.data.data()+16*i,12);
        const auto kind=m.data[16*i+12]; require(kind<2,"Invalid evidence kind");
        require(out.emplace(std::lround(xyz[0]*4),std::lround(xyz[1]*4),std::lround(xyz[2]*4),kind).second,
            "Duplicate evidence cell in one scan");
    }
    return out;
}
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);int result=0;
    try {
        if (argc>1 && std::string(argv[1])=="--invalid") {
            const std::vector<rclcpp::Parameter> invalid={
                rclcpp::Parameter("rog_map.ray_evidence.max_rate_hz",std::numeric_limits<double>::quiet_NaN()),
                rclcpp::Parameter("rog_map.ray_evidence.max_rate_hz",std::numeric_limits<double>::infinity()),
                rclcpp::Parameter("rog_map.ray_evidence.max_rate_hz",0.0),
                rclcpp::Parameter("rog_map.ray_evidence.max_free_voxels",std::numeric_limits<int>::max()),
                rclcpp::Parameter("rog_map.ray_evidence.max_hit_voxels",std::numeric_limits<int>::max()),
                rclcpp::Parameter("rog_map.ray_evidence.max_free_voxels",-1)};
            for(const auto &parameter:invalid) {
                rclcpp::NodeOptions option;option.parameter_overrides({parameter});
                auto node=std::make_shared<rclcpp::Node>("invalid_evidence_config",option);
                bool rejected=false;
                try {rog_map::Config config(node);} catch(const std::invalid_argument &) {rejected=true;}
                require(rejected,"Invalid evidence configuration was accepted");
            }
            std::cout<<"ROG evidence parameter limits passed\n";rclcpp::shutdown();return 0;
        }
        const bool scan=argc>1 && std::string(argv[1])=="--scan";
        const bool counts=argc>1 && std::string(argv[1])=="--counts";
        const bool caps=argc>1 && std::string(argv[1])=="--caps";
        const bool memory=argc>1 && std::string(argv[1])=="--memory";
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("rog_map.resolution",memory?.1:.25),
            rclcpp::Parameter("rog_map.inflation_resolution",memory?.2:.25),
            rclcpp::Parameter("rog_map.map_size",memory?std::vector<double>{50.6,50.6,1.25}:std::vector<double>{4,4,4}),
            rclcpp::Parameter("rog_map.map_sliding.enable",false),
            rclcpp::Parameter("rog_map.visualization.enable",false),
            rclcpp::Parameter("rog_map.ros_callback.enable",true),
            rclcpp::Parameter("rog_map.ros_callback.odom_timeout",2.0),
            rclcpp::Parameter("rog_map.raycasting.enable",true),
            rclcpp::Parameter("rog_map.raycasting.use_dirty_indices",!scan),
            rclcpp::Parameter("rog_map.raycasting.p_hit",.99),
            rclcpp::Parameter("rog_map.raycasting.p_max",.99),
            rclcpp::Parameter("rog_map.raycasting.p_miss",counts?.499999:.1),
            rclcpp::Parameter("rog_map.raycasting.p_free",.4999999),
            rclcpp::Parameter("rog_map.raycasting.ray_range",std::vector<double>{0,memory?30.0:2.0}),
            rclcpp::Parameter("rog_map.raycasting.local_update_box",memory?std::vector<double>{50,50,4}:std::vector<double>{4,4,4}),
            rclcpp::Parameter("rog_map.raycasting.batch_update_size",1),
            rclcpp::Parameter("rog_map.point_filt_num",1),
            rclcpp::Parameter("rog_map.virtual_ceil_height",1.0),
            rclcpp::Parameter("rog_map.ray_evidence.max_hit_voxels",caps?1:40000),
            rclcpp::Parameter("rog_map.ray_evidence.max_free_voxels",caps?2:20000),
        });
        auto n=std::make_shared<rclcpp::Node>("ray_evidence_test",options);
        rog_map::ROGMap m(n);using Peer=rog_map::ROGMapInputTestPeer;
        if(memory) require((m.getLocalMapSize()-rog_map::Vec3f(50.5,50.5,1.3)).norm()<1e-8,
            "Production map allocation is not 505x505x13");
        Peer::odom(m);
        Peer::cloud(m,cloud({{1.5,0,0}}),1000000000LL);
        require(Peer::captured(m)==0,"Unsubscribed evidence created payload buffers");
        auto listener=std::make_shared<rclcpp::Node>("ray_evidence_listener");
        std::vector<sensor_msgs::msg::PointCloud2> received;
        auto subscription=listener->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/rog_map/ray_evidence",rclcpp::SensorDataQoS().keep_last(1),
            [&](sensor_msgs::msg::PointCloud2::SharedPtr msg){received.push_back(*msg);});
        const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
        while(!Peer::subscribers(m) && std::chrono::steady_clock::now()<end)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        require(Peer::subscribers(m)>0,"Evidence subscriber not discovered");
        auto receive=[&] {
            const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
            while(received.empty() && std::chrono::steady_clock::now()<deadline) {
                rclcpp::spin_some(listener);std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            require(!received.empty(),"No evidence from processed subscribed scan");
        };
        if(memory) {
            rog_map::PointCloud points;
            for(int i=0;i<20000;++i) {
                const double angle=i*.017453292519943295;
                const double radius=5+(i%150)*.1;
                pcl::PointXYZI p;p.x=radius*std::cos(angle);p.y=radius*std::sin(angle);
                p.z=((i%11)-5)*.1;p.intensity=1;points.push_back(p);
            }
            for(int scan_index=0;scan_index<20;++scan_index) {
                Peer::odom(m);Peer::allowNext(m);received.clear();
                Peer::cloud(m,points,1000000001LL+scan_index);
                require(Peer::evidenceStamp(m)==1000000001LL+scan_index,
                    "Production-size scan did not generate source-stamped evidence");
                std::cout<<"Production scan "<<scan_index<<" captured "<<Peer::captured(m)<<" cells\n";
                receive();
                require(received.back().width<=60000,"Production-size evidence exceeded fixed output cap");
            }
            std::cout<<"Production 505x505x13 map, 20 processed 20000-point scans completed\n";
        } else if(counts) {
            auto p=cloud({{1.5,0,0}});p.points.assign(10000,p.front());p.width=10000;p.height=1;
            const double before=m.getMapValue(rog_map::Vec3f(.5,0,0));
            Peer::cloud(m,p,1000000001LL);receive();
            const double delta=m.getMapValue(rog_map::Vec3f(.5,0,0))-before;
            require(std::abs(delta-10000*Peer::miss(m))<1e-4,"Parallel ray counts lost duplicate-ray misses");
        } else {
            // Far return shares the nearer hit cell. Traversal must stop at the
            // nearer endpoint; a second height is an independent real ray.
            Peer::cloud(m,cloud({{1,0,0},{1.5,0,0},{1.5,0,.5}}),1000000001LL);receive();
            const auto cells=decode(received.back());
            require(rclcpp::Time(received.back().header.stamp).nanoseconds()==1000000001LL,"Evidence lost original cloud stamp");
            require(cells.count({4,0,0,1}),"Real endpoint not hit evidence");
            require(!cells.count({4,0,0,0}) && !cells.count({6,0,0,0}),"Endpoint incorrectly free");
            require(!cells.count({5,0,0,0}) && !cells.count({7,0,0,0}),"Free evidence behind occluding hit");
            require(!cells.count({0,4,0,0}),"Unobserved FOV direction incorrectly free");
            require(!cells.count({2,0,4,0}),"Untraversed obstacle height incorrectly free");
            if(caps) require(received.back().width<=3,"Evidence cap exceeded");
            else require(cells.count({2,0,0,0}),"Actual known-free ray cell missing");
            received.clear();
            Peer::cloud(m,cloud({{1,0,0}}),1000000002LL);
            rclcpp::spin_some(listener);
            require(received.empty(),"Evidence exceeded 10Hz limit");
            Peer::allowNext(m);
            Peer::cloud(m,rog_map::PointCloud{},1000000003LL);receive();
            require(received.back().width==0,"Absent rays created free evidence");
            if (!caps) {
                received.clear();Peer::allowNext(m);Peer::lidar(m,.5,1000000001LL);
                Peer::cloud(m,cloud({{4,.5,0}}),1000000004LL);receive();
                for(const auto &c:decode(received.back())) {
                    require(std::get<3>(c)==0,"Clipped max-range endpoint reported as actual hit");
                    require(std::get<1>(c)==2 && std::get<0>(c)<8,
                        "Max-range ray deviated from actual lidar line or crossed its endpoint");
                }
                require(received.back().width>0,"Max-range real ray did not produce traversed cells");
                received.clear();Peer::allowNext(m);
                Peer::cloud(m,cloud({{1.5,.5,2}}),1000000005LL);receive();
                for(const auto &c:decode(received.back()))
                    require(std::get<3>(c)==0 && std::get<1>(c)==2 && std::get<2>(c)<4,
                        "Virtual-plane clipping produced non-ray evidence");
                received.clear();Peer::allowNext(m);
                Peer::cloud(m,cloud({{1,.5,0}}),4000000001LL);
                rclcpp::spin_some(listener);
                require(received.empty(),"Stale lidar origin generated fresh ray evidence");
            }
        }
        std::cout<<"ROG real-ray evidence checks passed\n";
    } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';result=1;}
    rclcpp::shutdown();return result;
}
