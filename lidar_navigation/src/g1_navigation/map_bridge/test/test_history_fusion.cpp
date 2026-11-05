#include "bridge_node.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>

class MapBridgeHistoryTestPeer
{
  public:
    static void odom(Component_Map_Bridge &node, double x, double z = 0)
    {
        auto msg = std::make_shared<nav_msgs::msg::Odometry>();
        msg->header.frame_id = "map"; msg->child_frame_id = "g1_lidar_base";
        msg->header.stamp = node.now(); msg->pose.pose.position.x = x;
        msg->pose.pose.position.z = z;
        node.odometryCallback(msg);
    }
    static bool pending(Component_Map_Bridge &node)
    { std::lock_guard<std::mutex> lock(node.rolling_mutex_); return bool(node.rolling_pending_); }
    static void evidence(Component_Map_Bridge &node, const std::vector<g1_navigation::HistoryRayEvidence> &points,
                         bool malformed = false, bool negative_stamp = false)
    {
        auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
        msg->header.frame_id = "map"; msg->header.stamp = node.now();
        if (negative_stamp) msg->header.stamp.sec=-1;
        msg->height = 1; msg->width = points.size(); msg->point_step = 16;
        msg->row_step = msg->width * 16; msg->data.resize(msg->row_step);
        const char *names[] = {"x", "y", "z", "evidence"};
        for (int i = 0; i < 4; ++i)
        {
            sensor_msgs::msg::PointField field;
            field.name = names[i]; field.offset = i * 4; field.count = 1;
            field.datatype = i == 3 ? sensor_msgs::msg::PointField::UINT8 : sensor_msgs::msg::PointField::FLOAT32;
            msg->fields.push_back(field);
        }
        for (std::size_t i = 0; i < points.size(); ++i)
        {
            const float xyz[] = {static_cast<float>(points[i].x), static_cast<float>(points[i].y), static_cast<float>(points[i].z)};
            std::memcpy(msg->data.data() + i * 16, xyz, 12);
            msg->data[i * 16 + 12] = malformed ? 3 : (points[i].hit ? 1 : 0);
        }
        node.historyEvidenceCallback(msg);
    }
    static void cloud(Component_Map_Bridge &node, bool hit = false, double x = 0.2)
    {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        if (hit) cloud.push_back(pcl::PointXYZ(x, 0.2, 0.2));
        auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>(); pcl::toROSMsg(cloud, *msg);
        msg->header.frame_id = "map"; msg->header.stamp = node.now();
        node.dynamicPointCloudCallback(msg);
    }
    static bool occupied(Component_Map_Bridge &node, double x)
    { return node.sdfMap.isObstacle(node.worldToGrid(Eigen::Vector2d(static_cast<float>(x), static_cast<float>(0.2)))); }
    static std::size_t confirmed(Component_Map_Bridge &node) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::lock_guard<std::mutex> lock(node.history_mutex_);return node.history_stats_.confirmed;
    }
    static std::size_t dynamicCount(Component_Map_Bridge &node) { return node.curr_detected_obstacles_.size(); }
    static std::size_t frames(Component_Map_Bridge &node) { std::lock_guard<std::mutex> lock(node.history_mutex_);return node.history_stats_.frames; }
    static void status(Component_Map_Bridge &node) { node.publishHistoryStatus(); }
    static bool observed(Component_Map_Bridge &node) { return node.history_publisher_->get_subscription_count() > 0; }
    static void staleReference(Component_Map_Bridge &node) {
        std::lock_guard<std::mutex> lock(node.odom_mutex_);
        node.odom_stamp_ns_=node.now().nanoseconds()-2000000000LL;
    }
    static bool handoverRegressions(Component_Map_Bridge &node) {
        // Stop both owned threads for deterministic publication-order fixtures.
        {std::lock_guard<std::mutex> lock(node.rolling_mutex_);node.rolling_stop_=true;}
        node.rolling_wake_.notify_all();node.rolling_worker_.join();
        {std::lock_guard<std::mutex> lock(node.history_mutex_);node.history_stop_=true;}
        node.history_wake_.notify_all();node.history_worker_.join();
        node.rolling_retired_.reset();node.rolling_pending_.reset();
        node.history_projection_world_={Eigen::Vector2d(.2,.2)};
        node.history_projection_revision_=100;node.history_stats_.revision=100;
        node.history_stats_.clear_revision=0;
        auto makePending=[&](double center) {
            auto next=std::make_shared<Component_Map_Bridge::RollingSnapshot>();
            next->origin=Eigen::Vector2d(center-50,-50);
            next->sdf=sdf_map::SDFMap(Eigen::Vector2i(1000,1000),next->origin,.1,.1,50);
            next->obstacle.assign(1000000,0);node.rolling_pending_=next;
            auto snapshot=std::make_shared<Component_Map_Bridge::HistoryProjection>();
            snapshot->request=node.historyWindow(next->origin,Eigen::Vector2i(1000,1000));
            snapshot->revision=100;snapshot->points={Eigen::Vector2d(center+.2,.2)};
            node.history_snapshots_[1]=snapshot;
            node.rolling_last_adopted_at_=std::chrono::steady_clock::now()-std::chrono::seconds(1);
        };
        odom(node,0);makePending(80);
        if(node.adoptRollingSnapshot()||node.history_projection_world_[0].x()!=.2)return false;
        node.rolling_retired_.reset();makePending(0);
        // Slot0 already reflects a clear; slot1 and the old status are stale.
        node.history_stats_.clear_revision=101;node.history_stats_.revision=101;
        node.history_projection_world_.clear();node.history_projection_revision_=101;
        if(node.adoptRollingSnapshot()||!node.history_projection_world_.empty())return false;
        // New promotions alone cannot starve a usable prepared window.
        node.history_stats_.clear_revision=100;node.history_stats_.revision=1000;
        if(!node.adoptRollingSnapshot())return false;
        // A busy/stopped history worker and sub-voxel Z drift leave every fresh
        // dynamic observation free to advance its established source timestamp.
        int64_t previous=0;
        for(int i=0;i<10;++i) {
            odom(node,0,.001*i);cloud(node);
            const auto stamp=rclcpp::Time(node.obstacle_source_stamp_).nanoseconds();
            if(stamp<=previous)return false;
            previous=stamp;
        }
        return true;
    }
};
static void require(bool value, const char *message) { if (!value) throw std::runtime_error(message); }
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("cloud_bridge.rolling_enabled", true),
            // This fixture uses a 100m/1000x1000 window; its 80m move leaves
            // that window before revisiting, matching the handover snapshots.
            rclcpp::Parameter("cloud_bridge.rolling_size_m", 100.0),
            rclcpp::Parameter("cloud_bridge.rolling_update_period_s", 0.1),
            rclcpp::Parameter("cloud_bridge.map_resolution_m_per_cell", 0.1),
            rclcpp::Parameter("cloud_bridge.obstacle_height_reference", "relative_to_odometry"),
            rclcpp::Parameter("cloud_bridge.history.enabled", true),
            rclcpp::Parameter("cloud_bridge.history.promote_frames", 2),
            rclcpp::Parameter("cloud_bridge.history.promote_span_s", 0.02),
            rclcpp::Parameter("cloud_bridge.history.clear_frames", 2),
            rclcpp::Parameter("cloud_bridge.history.clear_span_s", 0.02),
            rclcpp::Parameter("sdf_map.max_cell_count", 1000000)});
        auto node = std::make_shared<Component_Map_Bridge>(options);
        using Peer = MapBridgeHistoryTestPeer;
        auto awaitWindow = [&](double x) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(4);
            while (!Peer::pending(*node) && std::chrono::steady_clock::now() < end)
            { Peer::odom(*node, x); std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
            require(Peer::pending(*node), "Background window was not prepared");
        };
        auto scans = [&](const std::vector<g1_navigation::HistoryRayEvidence> &evidence) {
            Peer::evidence(*node, evidence); std::this_thread::sleep_for(std::chrono::milliseconds(25));
            Peer::evidence(*node, evidence);
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        };
        // Local history refresh is asynchronous at <=1Hz. Keep real source
        // odometry/occ advancing while waiting; this does not replay cached input.
        auto fuse = [&](double x=0.0,double z=0.0) {
            const auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(1300);
            do {Peer::odom(*node,x,z);Peer::cloud(*node);std::this_thread::sleep_for(std::chrono::milliseconds(30));}
            while(std::chrono::steady_clock::now()<end);
        };
        Peer::odom(*node, 0); awaitWindow(0);
        scans({{0.2, 0.2, 0.2, true}, {0.2, 0.2, 0.4, true}});
        require(Peer::confirmed(*node) == 2, "Real evidence callback did not confirm wall supports");
        fuse();
        require(Peer::occupied(*node, 0.2), "History missing from SDF union");
        require(Peer::dynamicCount(*node) == 0, "History leaked into pure dynamic debug layer");
        Peer::cloud(*node);
        require(Peer::occupied(*node, 0.2), "ROG absence cleared static history");
        auto observer = std::make_shared<rclcpp::Node>("history_fusion_observer");
        std::vector<std::size_t> cloud_widths;
        std::vector<std::string> statuses;
        auto cloud_sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/static_history_obstacles", rclcpp::QoS(1).reliable().transient_local(),
            [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloud_widths.push_back(msg->width); });
        auto status_sub = observer->create_subscription<std_msgs::msg::String>(
            "/g1/static_history/status", rclcpp::QoS(1).reliable().transient_local(),
            [&](std_msgs::msg::String::SharedPtr msg) { statuses.push_back(msg->data); });
        rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(observer);
        auto until = [&](auto ready) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (!ready() && std::chrono::steady_clock::now() < end)
            { executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
            require(ready(), "History diagnostic/display delivery timed out");
        };
        until([&] { return Peer::observed(*node); });
        Peer::status(*node);
        until([&] { return !cloud_widths.empty() && !statuses.empty(); });
        require(cloud_widths.back() == 1 && statuses.back().find("\"confirmed_voxels\":2") != std::string::npos,
                "Late subscriber did not obtain current history snapshot and status");
        const auto before_stale=cloud_widths.size();Peer::staleReference(*node);Peer::status(*node);
        until([&]{return cloud_widths.size()>before_stale;});
        require(cloud_widths.back()==1,"Short odometry outage cleared frozen history display");
        Peer::odom(*node,0);
        Peer::odom(*node, 80); awaitWindow(80); fuse(80);Peer::cloud(*node, true, 80.2);
        require(Peer::occupied(*node, 80.2) && Peer::confirmed(*node) == 2,
                "Leaving local/work window lost history or current dynamic union");
        fuse(80);
        require(!Peer::occupied(*node, 80.2), "Pure dynamic obstacle did not disappear");
        Peer::odom(*node, 0); awaitWindow(0);
        // The prepared snapshot contains the old wall. Clear its supports while
        // preparation is complete; adoption must apply the latest union delta.
        scans({{0.2, 0.2, 0.2, false}});
        require(Peer::confirmed(*node) == 1, "Single-Z free cleared entire wall");
        scans({{0.2, 0.2, 0.4, false}});
        require(Peer::confirmed(*node) == 0, "Persistent matching-height free did not clear wall");
        fuse();
        require(!Peer::occupied(*node, 0.2), "Adoption resurrected cleared history from prepared snapshot");
        const auto previous_messages = cloud_widths.size();
        Peer::status(*node);
        until([&] { return cloud_widths.size() > previous_messages; });
        require(cloud_widths.back() == 0, "Cleared history did not publish empty display snapshot");
        scans({{0.2, 0.2, 0.2, true}}); fuse();
        Peer::odom(*node, 80); awaitWindow(80); fuse(80);
        Peer::odom(*node, 0,5); awaitWindow(0); fuse(0,5);
        require(Peer::occupied(*node, 0.2), "Distant revisit with 5m Z drift did not restore frozen history");
        Peer::odom(*node, 0, 2); fuse(0,2);
        require(Peer::occupied(*node, 0.2) && Peer::confirmed(*node) == 1,
                "Current odometry Z reclassified capture-qualified history support");
        Peer::odom(*node, 0, 0); fuse();
        require(Peer::occupied(*node, 0.2), "Original-height wall did not reappear after height-band return");
        const auto accepted = Peer::frames(*node);
        Peer::evidence(*node, {{0.2, 0.2, 0.2, true}}, true);
        Peer::evidence(*node, {{0.2, 0.2, 0.2, true}}, false, true);
        require(Peer::frames(*node) == accepted, "Malformed evidence mutated history");
        Peer::status(*node);
        require(Peer::handoverRegressions(*node),"History handover/clear/promotion/asynchronous callback regression");
        node.reset();
        auto restarted = std::make_shared<Component_Map_Bridge>(options);
        require(Peer::confirmed(*restarted) == 0, "Node restart retained historical state");
        restarted.reset();
        node=std::make_shared<Component_Map_Bridge>(options);
        Peer::odom(*node,0);awaitWindow(0);
        scans({{.2,.2,-2,true}});
        require(Peer::confirmed(*node)==0,"Capture admitted an initially out-of-band hit");
        scans({{.2,.2,.2,true}});fuse();
        require(Peer::confirmed(*node)==1,"Fresh original-band hit failed to confirm");
        fuse(0,3);require(Peer::occupied(*node,.2),"3m Z drift lost acquired history");
        fuse(0,5);require(Peer::occupied(*node,.2),"5m Z drift lost acquired history");
        fuse(0,-5);require(Peer::occupied(*node,.2),"Negative 5m Z drift lost acquired history");
        scans({{.2,.2,-5,false}});
        require(Peer::confirmed(*node)==1,"Different absolute-Z free cleared tolerant history");
        scans({{.2,.2,.2,false}});fuse(0,-5);
        require(Peer::confirmed(*node)==0&&!Peer::occupied(*node,.2),"Frozen history filtered real same-XYZ free");
        Peer::odom(*node,0,0);Peer::staleReference(*node);
        scans({{.2,.2,.2,true}});
        require(Peer::confirmed(*node)==0,"Stale paired reference admitted new history");
        std::cout << "History fusion, pure dynamic layer, 80m revisit, prepared snapshot reconciliation and restart passed\n";
    }
    catch (const std::exception &error) { std::cerr << error.what() << '\n'; result = 1; }
    rclcpp::shutdown(); return result;
}
