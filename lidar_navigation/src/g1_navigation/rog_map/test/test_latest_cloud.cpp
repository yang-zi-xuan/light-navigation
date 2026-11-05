// 直接覆盖生产回调的突发输入交接，避免只测试计数器的独立复制品。
#include <rog_map/rog_map.h>
#include <pcl_conversions/pcl_conversions.h>
#include <iostream>
#include <stdexcept>
#include <atomic>
#include <chrono>
#include <thread>

namespace rog_map
{
class ROGMapInputTestPeer
{
  public:
    static void odometry(ROGMap &map, const nav_msgs::msg::Odometry::SharedPtr &msg)
    {
        map.odomCallback(msg);
        map.odom_lidarCallback(msg);
    }
    static void cloud(ROGMap &map, float x, int64_t stamp = 1000000000LL)
    {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        pcl::PointXYZI point;
        point.x = x;
        point.y = 0.5f;
        point.z = 0.0f;
        point.intensity = 1.0f;
        cloud.push_back(point);
        auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
        pcl::toROSMsg(cloud, *msg);
        msg->header.frame_id = "map";
        msg->header.stamp = rclcpp::Time(stamp);
        map.cloudCallback(msg);
    }
    static void overlappingRays(ROGMap &map, int64_t stamp) {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        for (int i = 0; i < 20000; ++i) {
            pcl::PointXYZI point;
            point.x=1.5f; point.y=0.5f+0.01f*(i%5); point.z=0.01f*(i%3); point.intensity=1;
            cloud.push_back(point);
        }
        auto msg=std::make_shared<sensor_msgs::msg::PointCloud2>();
        pcl::toROSMsg(cloud,*msg); msg->header.frame_id="map"; msg->header.stamp=rclcpp::Time(stamp);
        map.cloudCallback(msg);
    }
    static void update(ROGMap &map) { map.updateCallback(); }
    static int pending(const ROGMap &map) { return map.rc_.unfinished_frame_cnt.load(); }
    static uint32_t updates(const ROGMap &map) { return map.time_cnt_; }
    static int64_t sourceStamp(const ROGMap &map) { return map.occupancy_source_stamp_ns_; }
    static int batchPending(const ROGMap &map) { return map.raycast_data_.batch_update_counter; }
    static std::mutex &snapshotMutex(ROGMap &map) { return map.update_timer_lock; }
    static void visualize(ROGMap &map) { map.vizCallback(); }
    static size_t subscribers(const ROGMap &map) { return map.vm_.occ_pub->get_subscription_count(); }
};
}

void require(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

rclcpp::NodeOptions testOptions(int batch_size=1, bool visualization=false, bool rays=false, bool dirty=true)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("rog_map.resolution", 0.25),
        rclcpp::Parameter("rog_map.inflation_resolution", 0.25),
        rclcpp::Parameter("rog_map.map_size", std::vector<double>{4.0, 4.0, 4.0}),
        rclcpp::Parameter("rog_map.map_sliding.enable", false),
        rclcpp::Parameter("rog_map.visualization.enable", visualization),
        rclcpp::Parameter("rog_map.visualization.time_rate", 0.0),
        rclcpp::Parameter("rog_map.visualization.range", std::vector<double>{2.0, 2.0, 2.0}),
        rclcpp::Parameter("rog_map.ros_callback.enable", true),
        rclcpp::Parameter("rog_map.ros_callback.odom_timeout", 2.0),
        rclcpp::Parameter("rog_map.raycasting.enable", rays),
        rclcpp::Parameter("rog_map.raycasting.use_dirty_indices", dirty),
        rclcpp::Parameter("rog_map.raycasting.p_miss", 0.49),
        rclcpp::Parameter("rog_map.raycasting.p_free", 0.499),
        rclcpp::Parameter("rog_map.raycasting.p_occ", 0.85),
        rclcpp::Parameter("rog_map.raycasting.p_min", 0.12),
        rclcpp::Parameter("rog_map.tbb_max_thread_global", 4),
        rclcpp::Parameter("rog_map.raycasting.p_hit", 0.99),
        rclcpp::Parameter("rog_map.raycasting.p_max", 0.99),
        rclcpp::Parameter("rog_map.raycasting.batch_update_size", batch_size),
        rclcpp::Parameter("rog_map.virtual_ground_height", -10.0),
        rclcpp::Parameter("rog_map.virtual_ceil_height", 10.0),
        rclcpp::Parameter("rog_map.point_filt_num", 1),
    });
    return options;
}

void checkContendedExport()
{
    using Peer = rog_map::ROGMapInputTestPeer;
    auto node = std::make_shared<rclcpp::Node>("rog_contended_export_test", testOptions(1, true));
    rog_map::ROGMap map(node);
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->header.stamp = node->now();
    odom->pose.pose.orientation.w = 1.0;
    Peer::odometry(map, odom);
    Peer::cloud(map, 0.5f, 3000000001LL);
    Peer::update(map);
    require(Peer::sourceStamp(map) == 3000000001LL, "Map did not commit before export");

    auto listener = std::make_shared<rclcpp::Node>("rog_contended_export_listener");
    std::vector<sensor_msgs::msg::PointCloud2> received;
    auto subscription = listener->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/rog_map/occ", rclcpp::SensorDataQoS(),
        [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) { received.push_back(*msg); });
    const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (Peer::subscribers(map) == 0 && std::chrono::steady_clock::now() < discovery_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    require(Peer::subscribers(map) > 0, "Occupancy subscriber was not discovered");

    std::unique_lock<std::mutex> hold(Peer::snapshotMutex(map));
    std::atomic<bool> entered{false}, completed{false};
    std::thread exporter([&] {
        entered = true;
        Peer::visualize(map);
        completed = true;
    });
    while (!entered.load())
        std::this_thread::yield();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const bool waited_for_commit = !completed.load();
    hold.unlock();
    exporter.join();
    require(waited_for_commit, "Contended visualization tick was discarded");

    const auto receive_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (received.empty() && std::chrono::steady_clock::now() < receive_deadline)
    {
        rclcpp::spin_some(listener);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    require(received.size() == 1, "Contended visualization did not publish occupancy");
    require(rclcpp::Time(received.front().header.stamp).nanoseconds() == 3000000001LL,
            "Contended visualization published an uncommitted source time");
}

void checkLatestCloud()
{
    const auto options=testOptions();
    auto node = std::make_shared<rclcpp::Node>("rog_latest_cloud_test", options);
    rog_map::ROGMap map(node);
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->header.stamp = node->now();
    odom->pose.pose.orientation.w = 1.0;
    using Peer = rog_map::ROGMapInputTestPeer;
    Peer::odometry(map, odom);
    require(Peer::sourceStamp(map) == 0, "Uncommitted map exposed a source observation time");

    const auto before = Peer::updates(map);
    for (int i = 0; i < 7; ++i)
        Peer::cloud(map, -1.25f + 0.4f * i, 1000000000LL+i);
    require(Peer::pending(map) == 7, "Burst input was not received");

    Peer::update(map);
    require(Peer::pending(map) == 0, "Latest snapshot was not consumed in one update");
    require(Peer::updates(map) == before + 1, "First callback deferred the actual map update");
    require(Peer::sourceStamp(map) == 1000000006LL, "Occupancy lost latest observation stamp");
    require(map.isOccupied(rog_map::Vec3f(1.15f, 0.5f, 0.0f)), "Newest cloud was not inserted");
    require(!map.isOccupied(rog_map::Vec3f(-1.25f, 0.5f, 0.0f)), "Replaced cloud was inserted");

    Peer::update(map);
    require(Peer::updates(map) == before + 1, "Empty pending slot repeated a map update");
    require(Peer::sourceStamp(map) == 1000000006LL, "Cached map refreshed observation time");
    Peer::cloud(map, 0.25f, 1000000007LL);
    Peer::update(map);
    require(Peer::updates(map) == before + 2, "Next input was lost after snapshot consumption");
    require(map.isOccupied(rog_map::Vec3f(0.25f, 0.5f, 0.0f)), "Next cloud was not inserted");
    require(Peer::sourceStamp(map)==1000000007LL,"Next committed cloud time was not propagated");
}

void checkRejectedAndBatchedObservationTimes()
{
    using Peer=rog_map::ROGMapInputTestPeer;
    auto node=std::make_shared<rclcpp::Node>("rog_commit_time_test",testOptions(2));
    rog_map::ROGMap map(node);
    auto odom=std::make_shared<nav_msgs::msg::Odometry>();
    odom->header.stamp=node->now();odom->pose.pose.orientation.w=1.0;
    Peer::odometry(map,odom);
    require(Peer::sourceStamp(map)==0,"Batched map started with a nonzero source time");
    Peer::cloud(map,.5f,2000000001LL);Peer::update(map);
    require(Peer::batchPending(map)==1,"First batch input did not remain pending");
    require(Peer::sourceStamp(map)==0,"Uncommitted first batch advanced occupancy source time");
    Peer::cloud(map,.75f,2000000002LL);Peer::update(map);
    require(Peer::batchPending(map)==0,"Full batch was not committed");
    require(Peer::sourceStamp(map)==2000000002LL,"Committed batch did not use final input time");
    require(map.isOccupied(rog_map::Vec3f(.75f,.5f,0)),"Committed batch occupancy missing");

    // Run the actual updateCallback -> updateProbMap early rejection path after
    // a valid commit. Merely checking updateProbMap's bool would miss stamp wiring.
    odom->pose.pose.position.z=11.0;Peer::odometry(map,odom);
    Peer::cloud(map,1.0f,2000000003LL);Peer::update(map);
    require(Peer::sourceStamp(map)==2000000002LL,"Ceiling rejection advanced occupancy source time");
    require(Peer::batchPending(map)==0,"Rejected pose entered the batch");
    odom->pose.pose.position.z=-11.0;Peer::odometry(map,odom);
    Peer::cloud(map,1.0f,2000000004LL);Peer::update(map);
    require(Peer::sourceStamp(map)==2000000002LL,"Ground rejection advanced occupancy source time");

    odom->pose.pose.position.z=0;Peer::odometry(map,odom);
    Peer::cloud(map,1.0f,2000000005LL);Peer::update(map);
    require(Peer::batchPending(map)==1,"New valid input did not start the next batch");
    require(Peer::sourceStamp(map)==2000000002LL,"Partial later batch advanced previous committed time");
    Peer::update(map);
    require(Peer::sourceStamp(map)==2000000002LL,"Empty update slot advanced previous commit");
    Peer::cloud(map,1.25f,2000000006LL);Peer::update(map);
    require(Peer::sourceStamp(map)==2000000006LL,"Second committed batch failed to advance time");
}


void checkParallelOverlappingRays(bool dirty=true)
{
    using Peer=rog_map::ROGMapInputTestPeer;
    auto node=std::make_shared<rclcpp::Node>("rog_parallel_rays_test",testOptions(1,false,true,dirty));
    rog_map::ROGMap map(node);
    auto odom=std::make_shared<nav_msgs::msg::Odometry>();
    odom->header.stamp=node->now();odom->pose.pose.orientation.w=1;
    Peer::odometry(map,odom);
    for(int i=0;i<12;++i){
        Peer::overlappingRays(map,4000000000LL+i);Peer::update(map);
        require(Peer::sourceStamp(map)==4000000000LL+i,"Parallel ray frame not committed");
        require(map.isKnownFree(rog_map::Vec3f(.5f,.15f,0)),"Overlapping rays lost the observed free corridor");
        require(map.isOccupied(rog_map::Vec3f(1.5f,.5f,0)),"Parallel rays erased hit endpoint");
    }
}

void checkFading(int threshold)
{
    auto options=testOptions();
    options.append_parameter_override("rog_map.fading_time_cnt",threshold);
    auto node=std::make_shared<rclcpp::Node>("rog_fading_test",options);
    rog_map::ROGMap map(node);
    rog_map::PointCloud hit,empty;
    pcl::PointXYZI point; point.x=.5f; point.y=.5f; point.z=0; point.intensity=1;
    hit.push_back(point);
    const rog_map::Pose pose{rog_map::Vec3f::Zero(),rog_map::Quatf::Identity()};
    require(map.updateProbMap(hit,pose,pose),"Initial fading hit not committed");
    require(map.isOccupied(rog_map::Vec3f(.5,.5,0)),"Initial fading hit not occupied");
    for(int age=1;age<=threshold;++age) {
        map.updateProbMap(empty,pose,pose);
        require(map.isOccupied(rog_map::Vec3f(.5,.5,0)),"Fading removed hit before strict threshold");
    }
    map.updateProbMap(empty,pose,pose);
    require(map.isUnknown(rog_map::Vec3f(.5,.5,0)),"Expired fading cell was not reset to unknown");
    require(!map.isKnownFree(rog_map::Vec3f(.5,.5,0)),"Time expiration was incorrectly free evidence");
    std::cout<<"Fading threshold "<<threshold<<" expires after "<<threshold+1<<" processed updates\n";
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try
    {
        // ProbMap owns process-wide map buffers and permits one initialization.
        // CTest launches the two scenarios in separate processes.
        if (argc > 1 && std::string(argv[1]) == "--rays-full")
            checkParallelOverlappingRays(false);
        else if (argc > 1 && std::string(argv[1]) == "--rays")
            checkParallelOverlappingRays();
        else if (argc > 1 && std::string(argv[1]) == "--fading-old")
            checkFading(100);
        else if (argc > 1 && std::string(argv[1]) == "--fading")
            checkFading(10);
        else if (argc > 1 && std::string(argv[1]) == "--viz")
            checkContendedExport();
        else if (argc > 1 && std::string(argv[1]) == "--batch")
            checkRejectedAndBatchedObservationTimes();
        else
            checkLatestCloud();
        std::cout << "ROG source observation time checks passed\n";
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
