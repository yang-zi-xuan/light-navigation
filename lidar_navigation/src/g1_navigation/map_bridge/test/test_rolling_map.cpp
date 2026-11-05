#include "bridge_node.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <iostream>
#include <stdexcept>
#include <thread>

class MapBridgeRollingTestPeer {
public:
    static void odom(Component_Map_Bridge &n, double x, double y) {
        auto msg = std::make_shared<nav_msgs::msg::Odometry>();
        msg->header.frame_id = "map"; msg->child_frame_id = "g1_lidar_base";
        msg->header.stamp = n.now(); msg->pose.pose.position.x = x; msg->pose.pose.position.y = y;
        n.odometryCallback(msg);
    }
    static bool pending(Component_Map_Bridge &n) {
        std::lock_guard<std::mutex> lock(n.rolling_mutex_); return bool(n.rolling_pending_);
    }
    static void cloud(Component_Map_Bridge &n, const std::vector<Eigen::Vector2d> &points) {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        for(const auto &p : points) cloud.push_back(pcl::PointXYZ(p.x(),p.y(),0.2));
        auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>(); pcl::toROSMsg(cloud,*msg);
        msg->header.frame_id = "map"; msg->header.stamp = n.now(); n.dynamicPointCloudCallback(msg);
    }
    static void cloud(Component_Map_Bridge &n, double x, double y) {
        cloud(n,std::vector<Eigen::Vector2d>{{x,y}});
    }
    static double distance(Component_Map_Bridge &n, double x, double y) {
        return n.sdfMap.getDistance(n.worldToGrid(Eigen::Vector2d(x,y)));
    }
    static double pendingDistance(Component_Map_Bridge &n, double x, double y) {
        std::lock_guard<std::mutex> lock(n.rolling_mutex_);
        auto &s=*n.rolling_pending_;
        const Eigen::Vector2i cell=((Eigen::Vector2d(x,y)-s.origin)/n.map_resolution).array().floor().matrix().cast<int>();
        return s.sdf.getDistance(cell);
    }
    static bool occupied(Component_Map_Bridge &n, double x, double y) {
        return n.sdfMap.isObstacle(n.worldToGrid(Eigen::Vector2d(x,y)));
    }
    static Eigen::Vector2d origin(Component_Map_Bridge &n) { return n.map_origin; }
    static uint64_t revision(Component_Map_Bridge &n) { return n.sdf_revision_; }
    static int64_t sourceStamp(Component_Map_Bridge &n) { return rclcpp::Time(n.obstacle_source_stamp_).nanoseconds(); }
    static bool reference(Component_Map_Bridge &n) { double z; return n.currentHeightReference(z); }
};
void require(bool value, const char *reason) { if (!value) throw std::runtime_error(reason); }
int main(int argc, char **argv) {
    rclcpp::init(argc,argv);
    int result=0;
    try {
        rclcpp::Node parameter_node("rolling_default_parameter_test");
        Config defaults(&parameter_node);
        require(defaults.rolling_size_m_==200.0 && defaults.rolling_update_period_s_==10.0,
            "Default rolling size/period changed from200m/10s");
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("cloud_bridge.rolling_enabled",true),
            rclcpp::Parameter("cloud_bridge.rolling_update_period_s",0.5),
            rclcpp::Parameter("cloud_bridge.map_resolution_m_per_cell",0.1),
            rclcpp::Parameter("cloud_bridge.obstacle_height_reference","ground_z"),
            rclcpp::Parameter("cloud_bridge.map_bounds_m",std::vector<double>{-300,300,-300,300,-2,2}),
            rclcpp::Parameter("sdf_map.max_cell_count",4000000),
            rclcpp::Parameter("cloud_bridge.image_path","/unread/blank600m.png")});
        auto n = std::make_shared<Component_Map_Bridge>(options);
        using Peer = MapBridgeRollingTestPeer;
        require(n->get_parameter("cloud_bridge.rolling_size_m").as_double()==200.0,"Default rolling size is not 200m");
        require(!Peer::pending(*n),"Window created without fresh odometry");
        require(!Peer::reference(*n),"Ground-z rolling mode accepted missing XY odometry");
        auto awaitPending=[&](double x,double y) {
            const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(4);
            while (!Peer::pending(*n) && std::chrono::steady_clock::now()<end) {
                Peer::odom(*n,x,y);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            require(Peer::pending(*n),"Background window not prepared");
        };
        Peer::odom(*n,0,0); awaitPending(0,0); Peer::cloud(*n,0.25,0.25);
        require(Peer::origin(*n)==Eigen::Vector2d(-100,-100),"Initial world origin changed");
        require(Peer::occupied(*n,0.25,0.25),"Initial obstacle lost at window adoption");
        const auto firstRevision=Peer::revision(*n);
        const double originalDistance=Peer::distance(*n,1.25,0.25);
        Peer::odom(*n,10,2);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        require(!Peer::pending(*n),"Window rebuilt before configured minimum interval");
        awaitPending(10,2);
        require(std::abs(Peer::pendingDistance(*n,1.25,0.25)-originalDistance)<1e-8,
            "Prepared window did not preserve world obstacle distance");
        require(Peer::origin(*n)==Eigen::Vector2d(-100,-100),"Worker modified live geometry");
        require(Peer::occupied(*n,0.25,0.25),"Old snapshot changed before new observation");
        Peer::cloud(*n,std::vector<Eigen::Vector2d>{{0.25,0.25},{10.25,2.25}});
        require(Peer::origin(*n)==Eigen::Vector2d(-90,-98),"Recenter did not preserve map coordinates");
        require(Peer::occupied(*n,10.25,2.25),"Current obstacle missing after recenter");
        require(Peer::occupied(*n,0.25,0.25),"Overlapping obstacle was reset at window adoption");
        require(std::abs(Peer::distance(*n,1.25,0.25)-originalDistance)<1e-8,
            "World ESDF changed at recenter despite unchanged nearby obstacle");
        require(Peer::revision(*n)>firstRevision,"Geometry revision did not advance");
        Peer::odom(*n,11,2); awaitPending(11,2);
        const auto beforeJumpStamp=Peer::sourceStamp(*n);
        const auto beforeJumpRevision=Peer::revision(*n);
        Peer::odom(*n,90,2); Peer::cloud(*n,90.25,2.25);
        require(Peer::origin(*n)==Eigen::Vector2d(-90,-98),"Outdated prepared window adopted after odometry jump");
        require(Peer::sourceStamp(*n)==beforeJumpStamp && Peer::revision(*n)==beforeJumpRevision,
            "Clipped old window advanced source freshness after odometry jump");
        Peer::odom(*n,11,2); awaitPending(11,2);
        Peer::cloud(*n,std::vector<Eigen::Vector2d>{{0.25,0.25},{10.25,2.25}});
        require(Peer::origin(*n)==Eigen::Vector2d(-89,-98),
            "Rejected candidate origin was never rebuilt after returning to it");
        Peer::odom(*n,90,2);
        awaitPending(90,2); Peer::cloud(*n,90.25,2.25);
        require(Peer::origin(*n)==Eigen::Vector2d(-10,-98),"Current center was not adopted after discarded window");
        require(Peer::occupied(*n,90.25,2.25),"Recenter lost latest obstacle after odometry jump");
        require(!Peer::occupied(*n,0.25,0.25) && !Peer::occupied(*n,10.25,2.25),
            "Prepared old obstacles were not removed by latest observation delta");
        require(std::abs(Peer::distance(*n,91.25,2.25)-1.0)<1e-8,
            "New obstacle distance is incorrect after prepared-obstacle removal");
        Peer::odom(*n,std::numeric_limits<double>::quiet_NaN(),2);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        require(!Peer::pending(*n),"Invalid XY produced a window");
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        require(!Peer::reference(*n),"Ground-z rolling mode accepted expired XY odometry");
        n.reset();
        std::cout<<"Rolling map default 200m geometry, background handover, latest obstacles and exit passed\n";
    } catch(const std::exception &e) { std::cerr<<e.what()<<'\n'; result=1; }
    rclcpp::shutdown(); return result;
}
