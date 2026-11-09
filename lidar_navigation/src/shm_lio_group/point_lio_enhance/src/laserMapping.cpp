// 单雷达 LIO 入口。ROS executor 接收并同步传感器数据，独立线程按点时间批次推进滤波与地图。
#include "point_lio_enhance/laserMapping.h"
#include "point_lio_enhance/ros_output.h"
#include "point_lio_enhance/pointcloud_input.h"
#include "point_lio_enhance/sensor_input.h"
#include <csignal>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include "point_lio_enhance/lifecycle_watchdog.h"

using namespace std;

string root_dir = ROOT_DIR;

bool init_map = false, flg_first_scan = true;
bool initial_pose_ready = false;


// Time Log Variables
bool flg_reset = false;
std::atomic<bool> flg_exit{false};
bool thread_exit = false;
static_assert(std::atomic<bool>::is_always_lock_free, "signal flag must be lock-free");
std::atomic<bool> shutdown_signal_received{false};
rclcpp::Executor *shutdown_executor = nullptr;

// thread for lio main process
std::thread lio_thread;
std::mutex lio_mtx;

std::condition_variable lio_sig;

std::mutex pcl_wait_mtx;

// surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_curve_rate(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
PointCloudXYZI::Ptr discarded_points(new PointCloudXYZI());

std::deque<PointCloudXYZI::Ptr> depth_feats_world;
pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;
pcl::RandomSample<PointType> downSizeFilter_Random_Surf;
pcl::UniformSampling<PointType> downSizeFilter_Uniform_Surf;
pcl::UniformSampling<PointType> downSizeFilter_Uniform_Map;

nav_msgs::msg::Odometry odomIMU;

auto logger = rclcpp::get_logger("point_lio_enhance");

Eigen::Matrix<double, 24, 24> P_init;        // = MD(18, 18)::Identity() * 0.1;
Eigen::Matrix<double, 30, 30> P_init_output; // = MD(24, 24)::Identity() * 0.01;
Eigen::Matrix<double, 30, 30> Q_output;

rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_vel;

// RosOutput 实例
RosOutput ros_output;
auto LioState = point_lio_enhance::msg::LioState();

// This observer owns no filter state, covariance or map. Its only action is
// process exit; the launch owner then replaces the complete navigation session.
g1_lio::LifecycleWatchdog lifecycle_watchdog;
std::atomic<bool> lifecycle_cleanup_complete{false};
std::atomic<int> lifecycle_exit_code{0};

std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
std::unique_ptr<tf2_ros::Buffer> tf_buffer;
std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
rclcpp::TimerBase::SharedPtr timer_global_localization_callback;
rclcpp::TimerBase::SharedPtr timer_main_loop_callback;
rclcpp::TimerBase::SharedPtr timer_accumulated_map_pub_callback;

int frame_num = 0;
double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0,
       aver_time_solve = 0, aver_time_propag = 0;

double last_timestamp = 0.0;

MeasureGroup Measures_Thread;

// 标记退出并唤醒等待传感器数据的 LIO 线程。
void requestExit()
{
    flg_exit = true;
    lio_sig.notify_all();
}

// 信号处理函数仅记录退出标记，由同步定时器执行 executor 取消与线程通知。
void SigHandle(int sig)
{
    (void)sig;
    shutdown_signal_received = 1;
}

// 释放定时器、订阅和 ROS 输出接口，结束回调侧的数据输入与发布。
void shutdownRosResources()
{
    timer_main_loop_callback.reset();
    timer_accumulated_map_pub_callback.reset();
    sub_vel.reset();
    transform_listener_.reset();
    tf_buffer.reset();
    ros_output.shutdownRosInterfaces();
    tf_broadcaster.reset();
}

// 将当前批次已变换到世界系的点加入 OctVoxMap，供后续点面匹配检索。
inline void MapIncremental()
{
    int cur_pts = feats_down_world->size();

    if (cur_pts > 0)
    {
        OctVoxMapType::Points eigen_points;
        eigen_points.reserve(cur_pts);
        for (size_t i = 0; i < cur_pts; i++)
        {
            PointType &point_world = feats_down_world->points[i];
            eigen_points.emplace_back(point_world.x, point_world.y, point_world.z);
        }
        octvox_->insert(eigen_points);
    }
}

PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());

// 读取预建 PCD 地图，失败时记录文件路径并返回空指针。
PointCloudXYZI::Ptr loadPointcloudFromPcd(const std::string &file_path)
{
    auto pcd_ptr = PointCloudXYZI::Ptr(new PointCloudXYZI());

    if (pcl::io::loadPCDFile(file_path, *pcd_ptr) == -1)
    {
        RCLCPP_ERROR(logger, "Couldn't read pcd file %s", file_path.c_str());
        return nullptr;
    }

    RCLCPP_INFO(logger, "Loaded %zu points from %s", pcd_ptr->size(), file_path.c_str());
    return pcd_ptr;
}

// 将滤波状态中的世界系位置和 IMU 姿态写入 ROS pose 字段。
template <typename T> inline void set_posestamp(T &out)
{
    out.position.x = kf_output.x_.pos(0);
    out.position.y = kf_output.x_.pos(1);
    out.position.z = kf_output.x_.pos(2);
    Eigen::Quaterniond q(kf_output.x_.rot);
    out.orientation.x = q.coeffs()[0];
    out.orientation.y = q.coeffs()[1];
    out.orientation.z = q.coeffs()[2];
    out.orientation.w = q.coeffs()[3];
}

// 将滤波状态的速度和角速度复制到 twist，坐标处理由 RosOutput 完成。
template <typename T> inline void set_velstamp(T &out)
{
    out.linear.x = kf_output.x_.vel(0);
    out.linear.y = kf_output.x_.vel(1);
    out.linear.z = kf_output.x_.vel(2);
    out.angular.x = kf_output.x_.omg(0);
    out.angular.y = kf_output.x_.omg(1);
    out.angular.z = kf_output.x_.omg(2);
}

// 同步传感器队列；取得 lio_mtx 后交接完整数据组，工作线程忙时保留 Measures 待下次交接。
void sync_timer_callback()
{
    if (!rclcpp::ok() || shutdown_signal_received || flg_exit.load())
    {
        requestExit();
        if (shutdown_executor != nullptr)
        {
            shutdown_executor->cancel();
        }
        return;
    }

    // if (!rclcpp::ok() || flg_exit)
    // {
    //   lio_sig.notify_all();
    //   // if (lio_thread.joinable()) {
    //   //   lio_thread.join();
    //   //   thread_exit = true;
    //   // }
    //   return;
    // }

    if (sync_packages(Measures))
    {
        std::unique_lock<std::mutex> lock(lio_mtx, std::try_to_lock);
        if (lock.owns_lock())
        {
            const auto status = handoffMeasurements(Measures, Measures_Thread);
            lock.unlock();
            if (status == MeasurementHandoff::Ready)
                lio_sig.notify_one();
            else if (status == MeasurementHandoff::Overflow)
            {
                RCLCPP_ERROR(logger, "Pending inertial samples exceeded 4096; stopping localization to preserve input continuity. Restart required.");
                requestExit();
                if (shutdown_executor != nullptr)
                    shutdown_executor->cancel();
            }
        }
    }
}

// 重力只确定地图的水平朝向。参考点 XYZ 由配置给出，后续完整六维位姿继续由 LIO 更新。
// 此初始化不要求地面可见，也不从 IMU 重力推断地面绝对高度。
bool initializeG1Pose()
{
    if (p_imu->imu_need_init_)
        return false;
    M3D rotation;
    const double initial_yaw = use_pre_build_map ? pre_build_map_yaw * M_PI / 180.0 : 0.0;
    p_imu->Set_init(p_imu->mean_acc, rotation, initial_yaw);
    V3D requested_position = V3D::Zero();
    if (initial_base_link_T.size() == 3)
        requested_position << initial_base_link_T[0], initial_base_link_T[1], initial_base_link_T[2];
    kf_output.x_.rot = rotation;
    kf_output.x_.pos = requested_position - rotation * Vehicle_T_wrt_IMU;
    if (use_pre_build_map && initial_base_link_T.empty())
    {
        // 无 reference 初值的历史配置将 pre_build_map_T 解释为 IMU 原点。
        kf_output.x_.pos << pre_build_map_T[0], pre_build_map_T[1], pre_build_map_T[2];
        requested_position = kf_output.x_.pos + rotation * Vehicle_T_wrt_IMU;
    }
    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);
    kf_output.x_.ba = p_imu->mean_acc * G_m_s2 / acc_norm + rotation.transpose() * kf_output.x_.gravity;
    kf_output.x_.bg = p_imu->mean_gyr;
    kf_output.x_.vel.setZero();
    kf_output.x_.acc.setZero();
    kf_output.x_.omg.setZero();
    if (p_imu->movingStart())
    {
        // 窗口平均值包含真实转动和加速度：平均角速度不是陀螺零偏，平均比力模长偏差不是加速度计零偏，
        // 初速度和姿态也不可信。零偏取零，并放宽这几项的初始协方差（状态序：vel 12，rot 3，bg 24，ba 27），
        // 让后续点面观测在数秒内修正。静止启动不进入此分支，状态和协方差与此前逐位一致。
        // 协方差随观测更新自行收敛，不改变滤波模型、噪声参数和观测处理。
        const double velocity_var = init_moving_velocity_std_m_s * init_moving_velocity_std_m_s;
        const double attitude_var = init_moving_attitude_std_rad * init_moving_attitude_std_rad;
        const double gyro_bias_var = init_moving_gyro_bias_std_rad_s * init_moving_gyro_bias_std_rad_s;
        const double accel_bias_var = init_moving_accel_bias_std_m_s2 * init_moving_accel_bias_std_m_s2;
        RCLCPP_WARN(logger,
                    "Moving start: window mean_gyro=%.3f rad/s, mean_acc_norm=%.3f m/s^2; zero IMU bias priors, "
                    "std vel=%.2f m/s att=%.3f rad bg=%.3f rad/s ba=%.3f m/s^2",
                    p_imu->mean_gyr.norm(), p_imu->mean_acc.norm(), init_moving_velocity_std_m_s,
                    init_moving_attitude_std_rad, init_moving_gyro_bias_std_rad_s, init_moving_accel_bias_std_m_s2);
        kf_output.x_.bg.setZero();
        kf_output.x_.ba.setZero();
        kf_output.P_.block<3, 3>(12, 12) = Eigen::Matrix3d::Identity() * velocity_var;
        kf_output.P_.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * attitude_var;
        kf_output.P_.block<3, 3>(24, 24) = Eigen::Matrix3d::Identity() * gyro_bias_var;
        kf_output.P_.block<3, 3>(27, 27) = Eigen::Matrix3d::Identity() * accel_bias_var;
    }
    RCLCPP_INFO(logger, "Gravity-aligned G1 reference initialized at [%.3f, %.3f, %.3f], frame=%s; no ground observation required",
                requested_position.x(), requested_position.y(), requested_position.z(), reference_frame.c_str());
    return true;
}
// 消费同步数据组，依次完成初始化、空间采样、按时序滤波、世界系转换和地图增量更新。
// lio_mtx 在本轮处理期间保持占用，回调线程通过 try_lock 避免等待该计算过程。
void main_loop()
{
    auto time_last = std::chrono::high_resolution_clock::now();
    while (true)
    {
        std::unique_lock<std::mutex> lock(lio_mtx);
        lio_sig.wait(lock,
                     []
                     {
                         return flg_exit || (Measures_Thread.lidar_update);
                     });

        if (flg_exit) break;
        lifecycle_watchdog.onScan(g1_lio::LifecycleWatchdog::Clock::now());
        auto LioInfo = point_lio_enhance::msg::LioInfo();

        LioInfo.imu_size = Measures_Thread.imu.size();
        LioInfo.vel_size = Measures_Thread.vel.size();
        LioInfo.lidar_size = Measures_Thread.lidar->points.size();

        if (flg_exit)
        {
            break;
        }
        // RCLCPP_INFO(logger, "Start LIDAR point cloud processing");
        if (flg_reset)
        {
            RCLCPP_WARN(logger, "reset when rosbag play back");
            p_imu->Reset();
            feats_undistort.reset(new PointCloudXYZI());
            discarded_points.reset(new PointCloudXYZI());

            // state_out = kf_output.get_x();
            state_out = state_output();
            kf_output.change_P(P_init_output);

            flg_first_scan = true;
            is_first_frame = true;
            flg_reset = false;
            init_map = false;
            initial_pose_ready = false;


            octvox_.reset(new OctVoxMapType(octVoxMap_options_));
        }

        auto time_start = std::chrono::high_resolution_clock::now();

        if (flg_first_scan)
        {
            first_lidar_time = Measures_Thread.lidar_beg_time;
            flg_first_scan = false;
            time_current = 0.0;

            kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);

            G_m_s2 = std::sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] +
                               gravity[2] * gravity[2]);
        }

        // ImuProcess 在初始化期累积静止样本，初始化完成后输出原始点云；时间补偿在后续逐批执行。
        discarded_points.reset(new PointCloudXYZI());

        // IMU初始化和地图初始化检查
        p_imu->Process(Measures_Thread, feats_undistort);
        if (!initial_pose_ready)
        {
            initial_pose_ready = initializeG1Pose();
            if (!initial_pose_ready)
            {
                Measures_Thread.clear();
                continue;
            }
        }

        // 相邻扫描可覆盖同一时间段。采样前统一裁剪，保证特征点和补充点都属于当前时标之后。
        if (!is_first_frame)
        {
            const auto removed = trimPointsBeforeTime(
                *feats_undistort, Measures_Thread.lidar_beg_time, time_predict_last_const);
            if (removed > 0)
                RCLCPP_DEBUG(logger, "Trimmed %zu overlapping cloud points", removed);
            if (feats_undistort->empty())
            {
                finishMeasurementGroup(Measures_Thread);
                continue;
            }
        }

        auto time_start_downsample = std::chrono::high_resolution_clock::now();

        if (space_down_sample) // 检查是否启用了空间降采样
        {
            int number_before = feats_undistort->points.size(); // 记录去畸变点云的大小
            int number_curve_rate_down, number_space_down; // 记录曲率和空间降采样后的点云大小

            number_curve_rate_down = feats_undistort->points.size(); // 记录曲率降采样后的点云大小

            downSizeFilter_Uniform_Surf.setInputCloud(feats_undistort);
            downSizeFilter_Uniform_Surf.filter(*feats_down_body);

            number_space_down = feats_down_body->points.size(); // 记录空间降采样后的点云大小

            sort(feats_down_body->points.begin(), feats_down_body->points.end(),
                 time_list); // 根据时间列表对降采样后的点云进行排序。
            sort(feats_undistort->points.begin(), feats_undistort->points.end(),
                 time_list); // 根据时间列表对原始的点云进行排序。

            // 将在feats_undistort但不在feats_down_body中的点放入discarded_points中
            std::set_difference(feats_undistort->points.begin(), feats_undistort->points.end(),
                                feats_down_body->points.begin(), feats_down_body->points.end(),
                                std::back_inserter(discarded_points->points), time_list);
        }
        else
        {
            feats_down_body = Measures_Thread.lidar;
        }

        if (feats_down_body->empty())
        {
            finishMeasurementGroup(Measures_Thread);
            continue;
        }

        int discarded_points_process_cnt_ = 0;

        // 重力初始姿态与配置的参考点位置确定后才插入地图点。
        if (!init_map)
        {
            PointCloudXYZI::Ptr initial_cloud;
            if (use_pre_build_map)
            {
                initial_cloud = loadPointcloudFromPcd(pre_build_map_path);
                if (!initial_cloud || initial_cloud->empty())
                {
                    RCLCPP_ERROR(logger, "Prebuilt map is empty or unreadable: %s", pre_build_map_path.c_str());
                    Measures_Thread.clear();
                    continue;
                }
                downSizeFilter_Uniform_Map.setInputCloud(initial_cloud);
                downSizeFilter_Uniform_Map.filter(*initial_cloud);
            }
            else
            {
                initial_cloud.reset(new PointCloudXYZI(*feats_undistort));
                for (auto &point : initial_cloud->points)
                    pointBodyToWorld(&point, &point);
            }
            OctVoxMapType::Points initial_points;
            initial_points.reserve(initial_cloud->size());
            for (const auto &point : initial_cloud->points)
                initial_points.emplace_back(point.x, point.y, point.z);
            octvox_->insert(initial_points);
            init_map = octvox_->NumValidGrids() >= init_map_size;
            if (init_map)
            {
                lifecycle_watchdog.onInitialized(g1_lio::LifecycleWatchdog::Clock::now());
                RCLCPP_INFO(logger, "G1 map initialized with %zu valid grids", octvox_->NumValidGrids());
            }
            Measures_Thread.clear();
            continue;
        }
        // 按点时间组成批次，time_seq 保存每批点数，idx 跟踪上一批末点下标。
        time_seq = time_compressing<int>(feats_down_body);
        feats_down_size = feats_down_body->points.size();

        auto time_start_update = std::chrono::high_resolution_clock::now();

        /*** ICP and Kalman filter update ***/
        normvec->resize(feats_down_size);
        feats_down_world->resize(feats_down_size);

        Nearest_Points.resize(feats_down_size);

        /*** iterated state estimation ***/
        LioInfo.downsample_lidar_size = feats_down_body->size();
        LioInfo.time_seq_size = time_seq.size();
        // 仅有预测的整帧不能作为已定位结果发布或反向更新地图。
        // 有效点数按帧重新计数，同时保存在诊断和 CSV 中供失配分析。
        effct_feat_num = 0;
        int valid_lidar_batches = 0;
        /**** point by point update ****/
        if (time_seq.size() > 0)
        {
            double pcl_beg_time = Measures_Thread.lidar_beg_time;
            idx = -1;
            bool frame_time_valid = true;

            for (k = 0; k < time_seq.size(); k++)
            {
                PointType &point_body = feats_down_body->points[idx + time_seq[k]];

                // curvature 保存相对帧首的毫秒偏移，换算为秒后与 IMU、轮速时间比较。
                time_current = pcl_beg_time + double(point_body.curvature) / 1000.0;

                if (is_first_frame)
                {
                    while (!Measures_Thread.imu.empty() &&
                           time_current >= get_time_sec(Measures_Thread.imu.front()->header.stamp))
                    {
                        Measures_Thread.imu.pop_front();
                    }
                    while (!Measures_Thread.vel.empty() &&
                           time_current >= get_time_sec(Measures_Thread.vel.front()->header.stamp))
                    {
                        Measures_Thread.vel.pop_front();
                    }
                    is_first_frame = false;
                    time_update_last = time_current;
                    time_predict_last_const = time_current;
                }

                // 同步IMU数据
                while (!Measures_Thread.imu.empty() &&
                       get_time_sec(Measures_Thread.imu.front()->header.stamp) <
                           time_predict_last_const)
                {
                    std::cout << "Drop imu data: " << "time_diff imu - last_predict = "
                              << get_time_sec(Measures_Thread.imu.front()->header.stamp) -
                                     time_predict_last_const
                              << std::endl;
                    Measures_Thread.imu.pop_front();
                }

                // 同步轮速数据
                while (!Measures_Thread.vel.empty() &&
                       get_time_sec(Measures_Thread.vel.front()->header.stamp) <
                           time_predict_last_const)
                {
                    Measures_Thread.vel.pop_front();
                }

                bool imu_comes =
                    !Measures_Thread.imu.empty() &&
                    (time_current > get_time_sec(Measures_Thread.imu.front()->header.stamp));
                bool vel_comes =
                    !Measures_Thread.vel.empty() &&
                    (time_current > get_time_sec(Measures_Thread.vel.front()->header.stamp));

                // 在本批激光时刻之前按时间顺序消耗 IMU 与轮速，每次先预测到样本时刻。
                // IMU 分支更新惯性观测，轮速分支缓存速度；轮速约束在激光更新成功后应用。
                while (imu_comes || vel_comes)
                {
                    bool is_update_from_imu = true;
                    if (vel_comes)
                    {
                        is_update_from_imu =
                            imu_comes && (get_time_sec(Measures_Thread.imu.front()->header.stamp) <
                                          get_time_sec(Measures_Thread.vel.front()->header.stamp));
                    }
                    else
                    {
                        is_update_from_imu = true;
                    }

                    if (is_update_from_imu)
                    {
                        angvel_avr << Measures_Thread.imu.front()->angular_velocity.x,
                            Measures_Thread.imu.front()->angular_velocity.y,
                            Measures_Thread.imu.front()->angular_velocity.z;
                        acc_avr << Measures_Thread.imu.front()->linear_acceleration.x,
                            Measures_Thread.imu.front()->linear_acceleration.y,
                            Measures_Thread.imu.front()->linear_acceleration.z;

                        V3D acc_avr_m_s2 = acc_avr * G_m_s2 / acc_norm;
                        std::copy(acc_avr_m_s2.data(), acc_avr_m_s2.data() + 3,
                                  LioState.imu_accel.begin());
                        std::copy(angvel_avr.data(), angvel_avr.data() + 3,
                                  LioState.imu_gyro.begin());

                        /*** covariance update ***/
                        double dt = get_time_sec(Measures_Thread.imu.front()->header.stamp) -
                                    time_predict_last_const;
                        kf_output.predict(dt, input_in, true, true);
                        kf_output.update_iterated_dyn_share_IMU();
                        // if (vel_en)
                        //   kf_output.update_iterated_dyn_share_VEL(); // 这里加一个0z轴轮速约束

                        time_predict_last_const =
                            get_time_sec(Measures_Thread.imu.front()->header.stamp);
                        time_update_last = get_time_sec(Measures_Thread.imu.front()->header.stamp);

                        Measures_Thread.imu.pop_front();
                        if (Measures_Thread.imu.empty())
                        {
                            imu_comes = false;
                            continue;
                        }

                        imu_comes =
                            time_current > get_time_sec(Measures_Thread.imu.front()->header.stamp);
                    }
                    else
                    {
                        chassis_vel_avr << Measures_Thread.vel.front()->twist.linear.x,
                            Measures_Thread.vel.front()->twist.linear.y,
                            Measures_Thread.vel.front()->twist.linear.z;
                        chassis_angvel_avr << Measures_Thread.vel.front()->twist.angular.x,
                            Measures_Thread.vel.front()->twist.angular.y,
                            Measures_Thread.vel.front()->twist.angular.z;

                        double dt = get_time_sec(Measures_Thread.vel.front()->header.stamp) -
                                    time_predict_last_const;
                        kf_output.predict(dt, input_in, true, true);

                        time_predict_last_const =
                            get_time_sec(Measures_Thread.vel.front()->header.stamp); // big problem
                        time_update_last = get_time_sec(Measures_Thread.vel.front()->header.stamp);

                        Measures_Thread.vel.pop_front();
                        if (Measures_Thread.vel.empty())
                        {
                            vel_comes = false;
                            continue;
                        }
                        vel_comes = !Measures_Thread.vel.empty() &&
                                    (time_current >
                                     get_time_sec(Measures_Thread.vel.front()->header.stamp));
                    }
                }

                if (feats_down_size < 1)
                {
                    RCLCPP_WARN(logger, "No point, skip this scan!\n");
                    idx += time_seq[k];
                    continue;
                }

                double dt = time_current - time_predict_last_const;

                if (dt < 0)
                {
                    RCLCPP_ERROR(logger, "Negative lidar predict dt %.9f s; dropping frame output", dt);
                    frame_time_valid = false;
                    break;
                }

                kf_output.predict(dt, input_in, true, true);

                lidar_end_time = time_current;
                time_predict_last_const = time_current;
                time_update_last = time_current;

                batch_TimeBase_ms = point_body.curvature;

                // 无有效点面约束时保留本轮预测状态，后续仍转换整批点；轮速更新依赖匹配成功。
                const bool lidar_update_valid = kf_output.update_iterated_dyn_share_modified();
                if (lidar_update_valid)
                    ++valid_lidar_batches;
                if (lidar_update_valid && vel_en)
                    kf_output.update_iterated_dyn_share_VEL(); // 这里加一个0z轴轮速约束

                lidar_end_time = time_current;

                // 将discarded_points中曲率在point之前的点转换到world之中(曲率代表时间)
                while (discarded_points_process_cnt_ < discarded_points->points.size() &&
                       discarded_points->points[discarded_points_process_cnt_].curvature <
                           point_body.curvature)
                {
                    PointType &point_discarded =
                        discarded_points->points[discarded_points_process_cnt_];
                    pointBodyToWorld_TimeTransform(&point_discarded, &point_discarded,
                                                   point_discarded.curvature / 1000.0,
                                                   point_body.curvature / 1000.0);
                    discarded_points_process_cnt_++;
                }

                // 将body系下的点转换到world之中
                for (int i = idx + 1; i <= idx + time_seq[k]; i++)
                {
                    PointType &point_body_curr = feats_down_body->points[i];
                    PointType &point_world_curr = feats_down_world->points[i];

                    pointBodyToWorld_TimeTransform(&point_body_curr, &point_world_curr,
                                                   point_body_curr.curvature / 1000.0,
                                                   point_body.curvature / 1000.0);
                }

                idx += time_seq[k];
            }

            // 任一批次未按当前状态转换时，整帧停止输出，避免复用 feats_down_world 的旧槽位。
            if (!frame_time_valid)
            {
                feats_down_world->clear();
                discarded_points->clear();
                Measures_Thread.clear();
                continue;
            }

            // 将剩下的discarded_points转换到world之中
            while (discarded_points_process_cnt_ < discarded_points->points.size())
            {
                PointType &point_discarded =
                    discarded_points->points[discarded_points_process_cnt_];
                pointBodyToWorld_TimeTransform(&point_discarded, &point_discarded,
                                               point_discarded.curvature / 1000.0,
                                               feats_down_body->points.back().curvature / 1000.0);
                discarded_points_process_cnt_++;
            }
        }

        auto time_start_publish = std::chrono::high_resolution_clock::now();

        finishMeasurementGroup(Measures_Thread);

        // Observe the completed state independently of matching acceptance.
        // A latched restart stops this frame before odometry/cloud/map output.
        lifecycle_watchdog.onState(lidar_end_time,
            {kf_output.x_.pos.x(), kf_output.x_.pos.y(), kf_output.x_.pos.z()},
            {kf_output.x_.vel.x(), kf_output.x_.vel.y(), kf_output.x_.vel.z()},
            kf_output.x_.rot.matrix().allFinite() && kf_output.x_.acc.allFinite() &&
            kf_output.x_.bg.allFinite() && kf_output.x_.ba.allFinite() &&
            kf_output.x_.omg.allFinite() && kf_output.x_.gravity.allFinite());
        if (lifecycle_watchdog.poll()) break;

        const bool tracking_valid = valid_lidar_batches > 0;
        if (tracking_valid)
            lifecycle_watchdog.onTracking(g1_lio::LifecycleWatchdog::Clock::now());
        if (!tracking_valid)
        {
            RCLCPP_WARN(logger,
                        "No valid lidar constraints at %.6f; odometry/cloud publication and map insertion skipped",
                        lidar_end_time);
        }

        /******* Publish odometry downsample *******/
        if (tracking_valid && !publish_odometry_without_downsample)
        {
            set_posestamp(odomIMU.pose.pose);
            set_velstamp(odomIMU.twist.twist);
            ros_output.publishPrimaryOdom(odomIMU, lidar_end_time);
            ros_output.publishVehicleOdom(odomIMU, lidar_end_time);
        }

        /******* Publish points *******/
        if (tracking_valid && path_en)
        {
            ros_output.publishPath(odomIMU.pose.pose, lidar_end_time);
        }
        if (tracking_valid && (scan_pub_en || pcd_save_en))
            ros_output.publishPrimaryPointcloud(feats_down_world, discarded_points, lidar_end_time);

        auto time_start_map_increament = std::chrono::high_resolution_clock::now();

        /*** add the feature points to map ***/
        static int map_add_cnt = 0;
        map_add_cnt++;
        if (tracking_valid && feats_down_size > 4 &&
            (!use_pre_build_map ||
             (frames_skip_before_mapping >= 0 && map_add_cnt > frames_skip_before_mapping)))
        {
            MapIncremental();
        }

        auto time_end = std::chrono::high_resolution_clock::now();

        auto time_diff_now_and_last = (time_start - time_last).count();
        time_last = time_start;

        LioInfo.header.stamp = get_ros_time(lidar_end_time);
        LioInfo.header.frame_id = world_frame;
        LioInfo.time_diff_now_and_last = time_diff_now_and_last * 1e-6;
        LioInfo.time_process = (time_end - time_start).count() * 1e-6;
        LioInfo.time_downsample = (time_start_update - time_start_downsample).count() * 1e-6;
        LioInfo.time_update = (time_start_publish - time_start_update).count() * 1e-6;
        LioInfo.time_pub = (time_start_map_increament - time_start_publish).count() * 1e-6;
        LioInfo.time_map_increament = (time_end - time_start_map_increament).count() * 1e-6;
        LioInfo.ivox_map_size = octvox_->NumValidGrids();
        LioInfo.lidar_valid_points = effct_feat_num;
        LioInfo.lidar_update_batches = valid_lidar_batches;
        LioInfo.tracking_valid = tracking_valid;
        // Kept for existing consumers. This baseline never reseeds in process.
        LioInfo.recovery_count = 0;

        ros_output.publishLioInfo(LioInfo);

        LioState.header.stamp = get_ros_time(lidar_end_time);
        LioState.header.frame_id = world_frame;
        LioState.cnt++;

        // vel_world vel_body acc_world acc_body
        V3D vel_in_imu = kf_output.x_.rot.transpose() * kf_output.x_.vel;
        V3D acc_in_imu = kf_output.x_.rot.transpose() * (kf_output.x_.acc - kf_output.x_.gravity);

        std::copy(vel_in_imu.data(), vel_in_imu.data() + 3, LioState.vel_body.begin());
        std::copy(acc_in_imu.data(), acc_in_imu.data() + 3, LioState.acc_body.begin());
        std::copy(kf_output.x_.omg.data(), kf_output.x_.omg.data() + 3,
                  LioState.omega_body.begin());
        std::copy(kf_output.x_.vel.data(), kf_output.x_.vel.data() + 3, LioState.vel_world.begin());
        std::copy(kf_output.x_.acc.data(), kf_output.x_.acc.data() + 3, LioState.acc_world.begin());
        std::copy(kf_output.x_.ba.data(), kf_output.x_.ba.data() + 3, LioState.accel_bias.begin());
        std::copy(kf_output.x_.bg.data(), kf_output.x_.bg.data() + 3, LioState.gyro_bias.begin());
        std::copy(kf_output.x_.pos.data(), kf_output.x_.pos.data() + 3, LioState.pos_world.begin());
        std::copy(kf_output.x_.gravity.data(), kf_output.x_.gravity.data() + 3,
                  LioState.gravity.begin());
        LioState.acc_body_norm = acc_in_imu.norm();
        LioState.imu_accel_norm = acc_avr.norm() * G_m_s2 / acc_norm;

        ros_output.publishLioState(LioState);
    }
}

// 加载参数和外参，建立滤波与 ROS 接口；退出时等待工作线程，再按配置保存地图。
int main(int argc, char **argv)
{
    rclcpp::InitOptions init_options;
#ifdef G1_ROS_FOXY
    init_options.shutdown_on_sigint = false;
    rclcpp::init(argc, argv, init_options);
#else
    init_options.shutdown_on_signal = false;
    rclcpp::init(argc, argv, init_options, rclcpp::SignalHandlerOptions::None);
#endif
    auto nh = std::make_shared<rclcpp::Node>("point_lio_enhance");
    // rclcpp::AsyncSpinner spinner(0);
    // spinner.start();
    readParameters(nh);
    g1_lio::LifecycleWatchdog::Config restart_config;
    restart_config.startup_timeout_s = nh->declare_parameter<double>("restart.startup_timeout_s", 20.0);
    restart_config.scan_timeout_s = nh->declare_parameter<double>("restart.scan_timeout_s", 2.0);
    restart_config.tracking_timeout_s = nh->declare_parameter<double>("restart.tracking_timeout_s", 2.0);
    restart_config.speed_window_s = nh->declare_parameter<double>("restart.speed_window_s", 1.0);
    restart_config.max_mean_speed_m_s = nh->declare_parameter<double>("restart.max_mean_speed_m_s", 3.0);
    restart_config.max_state_gap_s = nh->declare_parameter<double>("restart.max_state_gap_s", 0.5);
    restart_config.state_timeout_s = nh->declare_parameter<double>("restart.state_timeout_s", 2.0);
    restart_config.window_timeout_s = nh->declare_parameter<double>("restart.window_timeout_s", 3.0);
    restart_config.max_position_jump_m = nh->declare_parameter<double>("restart.max_position_jump_m", 2.0);
    restart_config.position_jump_max_dt_s = nh->declare_parameter<double>("restart.position_jump_max_dt_s", 0.25);
    lifecycle_watchdog.configure(restart_config);
    RCLCPP_INFO(logger, "Restart observer: mean speed >= %.3f m/s over %.3f s; scan %.3f s; no match %.3f s",
        restart_config.max_mean_speed_m_s, restart_config.speed_window_s,
        restart_config.scan_timeout_s, restart_config.tracking_timeout_s);

    cout << "lidar_type: " << lidar_type << endl;
    octvox_.reset(new OctVoxMapType(octVoxMap_options_));

    /*** Tbb Global Control ***/
    tbb::global_control tbb_gc(tbb::global_control::max_allowed_parallelism, tbb_max_thread_global);

    /*** variables definition for counting ***/
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min,
                                   filter_size_surf_min);
    downSizeFilter_Uniform_Surf.setRadiusSearch(filter_size_surf_min);

    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    downSizeFilter_Uniform_Map.setRadiusSearch(filter_size_map_min);

    // 配置给出 LiDAR 到 IMU 和车体的刚体变换，求逆并组合得到车体与 IMU 间的外参。
    Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT_pl_wrt_imu);
    Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR_pl_wrt_imu);
    IMU_R_wrt_Lidar = Lidar_R_wrt_IMU.transpose();
    IMU_T_wrt_Lidar = -IMU_R_wrt_Lidar * Lidar_T_wrt_IMU;
    Lidar_T_wrt_Vehicle << VEC_FROM_ARRAY(extrinT_pl_wrt_base_link);
    Lidar_R_wrt_Vehicle << MAT_FROM_ARRAY(extrinR_pl_wrt_base_link);

    IMU_R_wrt_Vehicle = Lidar_R_wrt_Vehicle * IMU_R_wrt_Lidar;
    IMU_T_wrt_Vehicle = Lidar_R_wrt_Vehicle * IMU_T_wrt_Lidar + Lidar_T_wrt_Vehicle;
    Vehicle_R_wrt_IMU = IMU_R_wrt_Vehicle.transpose();
    Vehicle_T_wrt_IMU = -Vehicle_R_wrt_IMU * IMU_T_wrt_Vehicle;

    if (extrinsic_log_en)
    {
        RCLCPP_INFO_STREAM(logger, "Lidar_T_wrt_IMU: " << Lidar_T_wrt_IMU.transpose());
        RCLCPP_INFO_STREAM(logger, "Lidar_R_wrt_IMU:\n" << Lidar_R_wrt_IMU);
        RCLCPP_INFO_STREAM(logger, "Lidar_T_wrt_Vehicle: " << Lidar_T_wrt_Vehicle.transpose());
        RCLCPP_INFO_STREAM(logger, "Lidar_R_wrt_Vehicle:\n" << Lidar_R_wrt_Vehicle);
        RCLCPP_INFO_STREAM(logger, "IMU_T_wrt_Vehicle: " << IMU_T_wrt_Vehicle.transpose());
        RCLCPP_INFO_STREAM(logger, "IMU_R_wrt_Vehicle:\n" << IMU_R_wrt_Vehicle);
    }

    kf_output.x_.offset_R_V_to_I = Vehicle_R_wrt_IMU;
    kf_output.x_.offset_t_V_to_I = Vehicle_T_wrt_IMU;

    p_imu->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu->imu_en = imu_en;

    kf_output.init_dyn_share_modified_3h(get_f_output, df_dx_output, process_noise_cov_output,
                                         retract_P, h_model_output, h_model_IMU_output,
                                         h_model_Vel_output);

    reset_cov(P_init);
    reset_cov_output(P_init_output);
    kf_output.change_P(P_init_output);

    /*** ROS subscribe initialization ***/
    // 原始雷达输入在本进程中统一时间与单位，再直接进入同步器。
    auto sensor_input = std::make_unique<point_lio_enhance::SensorInput>(
        nh, livox_pcl_cbk, imu_cbk);

    if (vel_en)
    {
        sub_vel = nh->create_subscription<geometry_msgs::msg::TwistStamped>(
            vel_topic, rclcpp::SensorDataQoS(), vel_cbk);
    }

    // 先初始化 TF broadcaster
    tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(nh);

    tf_buffer = std::make_unique<tf2_ros::Buffer>(nh->get_clock());
    transform_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    // 初始化 RosOutput，传入 tf_broadcaster 以便发布 TF
    ros_output.init(nh, &tf_broadcaster);

    timer_main_loop_callback =
        nh->create_wall_timer(std::chrono::milliseconds(1), sync_timer_callback);
    // 累计点云的降采样和序列化不占用传感器回调组；缓存交换已有短锁保护。
    auto accumulated_pub_group = nh->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    if (accumulate_publish_en)
    {
        timer_accumulated_map_pub_callback = nh->create_wall_timer(
            std::chrono::milliseconds(100),
            []()
            {
                ros_output.publishAccumulatedMap(filter_size_map_min);
            }, accumulated_pub_group);
    }

    // Run independently of ROS callbacks and lio_mtx: a stalled filter must
    // still reach a lifecycle deadline. No periodic reset of the estimator.
    std::thread lifecycle_thread([]() {
        using Clock = g1_lio::LifecycleWatchdog::Clock;
        bool exiting = false;
        Clock::time_point exit_started;
        while (!lifecycle_cleanup_complete.load())
        {
            const auto now = Clock::now();
            // Handle signals even when the executor cannot run sync callbacks.
            if (shutdown_signal_received.load()) requestExit();
            if (!exiting)
            {
                const char *reason = lifecycle_watchdog.poll(now);
                if (reason)
                {
                    lifecycle_exit_code = EXIT_FAILURE;
                    requestExit();
                    const auto evidence = lifecycle_watchdog.evidence();
                    std::fprintf(stderr, "LIO lifecycle deadline: %s; whole-stack restart required; "
                        "last_accepted_source=%.9f mean_speed=%.6f path_speed=%.6f window_covered=%d\n",
                        reason, evidence.source_stamp_s, evidence.mean_speed_m_s,
                        evidence.path_speed_m_s, evidence.window_covered ? 1 : 0);
                }
                if (flg_exit.load())
                {
                    exiting = true;
                    exit_started = now;
                }
            }
            // A blocked worker/executor cannot prevent the process owner from
            // recovering. Only this abnormal fallback skips buffered CSV/PCD.
            if (exiting && now - exit_started >= std::chrono::seconds(5))
            {
                std::fprintf(stderr, "LIO cleanup exceeded 5 s; forcing process exit\n");
                std::_Exit(EXIT_FAILURE);
            }
            // 20 ms keeps deadline detection and the post-cleanup join prompt at negligible cost.
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });

    // 默认互斥组串行接收和同步传感器，第二线程可独立发布累计点云。
    lio_thread = std::thread(main_loop);

    rclcpp::Rate rate(500);
    auto executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
    shutdown_executor = executor.get();
    signal(SIGINT, SigHandle);
    signal(SIGTERM, SigHandle);
    rclcpp::on_shutdown(
        []()
        {
            requestExit();
            if (shutdown_executor != nullptr)
            {
                shutdown_executor->cancel();
            }
        });
    executor->add_node(nh);

    // executor.spin_some();  // 处理当前可用的回调
    executor->spin();
    shutdown_executor = nullptr;
    requestExit();
    sensor_input.reset();
    if (lio_thread.joinable())
    {
        lio_thread.join();
    }
    // 工作线程停止后才释放发布器和 TF，避免退出时与最后一帧输出交错访问。
    shutdownRosResources();

    // 工作线程退出后，按自动保存开关写出已累积的地图点云。
    /* 1. make sure you have enough memories
     2. noted that pcd save will influence the real-time performences **/
    if (ros_output.getPclWaitSaveSize() > 0 && pcd_auto_save)
    {
        std::cout << "Saving map to " << map_file_path << "..." << std::endl;
        ros_output.saveToPcd(map_file_path);
    }

    executor->remove_node(nh);
    executor.reset();
    accumulated_pub_group.reset();

    nh.reset();

    fout_out.close();
    fout_imu_pbp.close();
    rclcpp::shutdown();
    lifecycle_cleanup_complete = true;
    lifecycle_thread.join();
    return lifecycle_exit_code.load();
}
