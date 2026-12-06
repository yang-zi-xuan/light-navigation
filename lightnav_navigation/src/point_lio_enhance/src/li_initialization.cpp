// li_initialization.cpp: 激光、IMU、轮速计的订阅回调与数据同步。
// 回调运行在 executor 默认互斥组，负责时间戳校正、回退检测和入队。sync_packages 由 1 ms 的
// 定时器在同一互斥组调用，按激光帧的时间范围截取 IMU 与轮速计样本，组装为 MeasureGroup。
#include "point_lio_enhance/li_initialization.h"
#include "point_lio_enhance/parameters.h"
#include <utility>
// 沿用 Point-LIO 的在线标定与时间同步变量，当前源码没有引用，保留以维持头文件接口。
// time_lag_IMU_wtr_lidar、timediff_imu_to_lidar、timediff_imu_to_vel 初值为 0，
// 只在回调中作为时间戳校正的减数。
bool data_accum_finished = false, data_accum_start = false, online_calib_finish = false,
     refine_print = false;
int frame_num_init = 0;
double time_lag_IMU_wtr_lidar = 0.0, move_start_time = 0.0,
       online_calib_starts_time = 0.0;
double imu_first_time = 0.0;
double timediff_imu_to_lidar = 0.0;
double timediff_imu_to_vel = 0.0;
bool timediff_set_flg = false;
V3D gravity_lio = V3D::Zero();

// int scan_count = 0;
int frame_ct = 0, wait_num = 0;
std::mutex m_time;
bool lidar_pushed = false, imu_pushed = false;
// 输入缓存，只在 executor 默认互斥组内访问，因此不加锁。含义见头文件。
std::deque<PointCloudXYZI::Ptr> lidar_buffer;
std::deque<double> time_buffer;
std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_deque;
std::deque<geometry_msgs::msg::TwistStamped::ConstSharedPtr> vel_deque;
std::deque<V3D> vel_var_deque;

// 到达等待使用单调时钟，ROS 采样时刻仍只用于传感器关联和滤波积分。
static std::chrono::steady_clock::time_point imu_wait_begin;
static constexpr std::size_t max_inertial_samples = 4096;

MeasurementHandoff handoffMeasurements(MeasureGroup &pending, MeasureGroup &consumer)
{
    if (!pending.lidar_update || consumer.lidar_update)
        return MeasurementHandoff::Waiting;
    if (consumer.imu.size() + pending.imu.size() > max_inertial_samples ||
        consumer.vel.size() + pending.vel.size() > max_inertial_samples)
        return MeasurementHandoff::Overflow;

    consumer.lidar = std::move(pending.lidar);
    consumer.lidar_beg_time = pending.lidar_beg_time;
    consumer.lidar_last_time = pending.lidar_last_time;
    consumer.imu.insert(consumer.imu.end(), pending.imu.begin(), pending.imu.end());
    consumer.vel.insert(consumer.vel.end(), pending.vel.begin(), pending.vel.end());
    if (pending.vel_var.size() == pending.vel.size()) {
        if (consumer.vel_var.size() + pending.vel_var.size() == consumer.vel.size()) {
            consumer.vel_var.insert(consumer.vel_var.end(), pending.vel_var.begin(), pending.vel_var.end());
        } else {
            consumer.vel_var.assign(consumer.vel.size(), V3D::Zero());
            const size_t base = consumer.vel_var.size() - pending.vel_var.size();
            for (size_t i = 0; i < pending.vel_var.size(); ++i) consumer.vel_var[base + i] = pending.vel_var[i];
        }
    } else if (!consumer.vel_var.empty()) {
        consumer.vel_var.resize(consumer.vel.size(), V3D::Zero());
    }
    consumer.lidar_update = true;
    pending.clear();
    return MeasurementHandoff::Ready;
}

void finishMeasurementGroup(MeasureGroup &meas)
{
    meas.lidar_update = false;
    meas.lidar_beg_time = 0.0;
    meas.lidar_last_time = 0.0;
    meas.lidar.reset(new PointCloudXYZI());
}

// G1 PointCloud2 点云回调。
// 1. 与上一帧时间戳比较，回退则清空 lidar_buffer 与 time_buffer 并丢弃本帧。
// 2. 调用 Preprocess::process 校验字段后得到过滤、按点时间排序的点云，
//    帧起始时刻取 header.stamp。
// 3. 输入槽只保留时间终点最晚的非空点云，跳过点云观测时仍保留全部惯性样本。
void livox_pcl_cbk(sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    // scan_count ++;
    if (rclcpp::Time(msg->header.stamp).seconds() < last_timestamp_lidar)
    {
        RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "lidar loop back, clear buffer");
        lidar_buffer.clear();
        time_buffer.clear();
        last_timestamp_lidar = 0.0;
        return;
    }

    last_timestamp_lidar = rclcpp::Time(msg->header.stamp).seconds();

    PointCloudXYZI::Ptr pcl_ptr;
    double timestamp_lidar;
    // time_buffer 中存储的是点云的起始时间
    std::string reason;
    if (msg->header.frame_id != lidar_frame)
    {
        RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "Unexpected cloud frame: %s, expected %s",
                     msg->header.frame_id.c_str(), lidar_frame.c_str());
        return;
    }
    if (!p_pre->process(*msg, pcl_ptr, timestamp_lidar, reason))
    {
        static unsigned rejected = 0;
        if (rejected++ % 20 == 0)
            RCLCPP_WARN(rclcpp::get_logger("li_initialization"), "Point cloud rejected: %s", reason.c_str());
        return;
    }

    if (pcl_ptr->points.size() > 0)
    {
        const double end_time = timestamp_lidar + pcl_ptr->points.back().curvature / 1000.0;
        if (!lidar_buffer.empty())
        {
            const double buffered_end = time_buffer.back() +
                lidar_buffer.back()->points.back().curvature / 1000.0;
            if (end_time <= buffered_end)
                return;
            lidar_buffer.clear();
            time_buffer.clear();
        }
        lidar_buffer.push_back(std::move(pcl_ptr));
        time_buffer.push_back(timestamp_lidar);
    }
}

// IMU 回调。拷贝消息后把时间戳减去 timediff_imu_to_lidar、time_lag_IMU_wtr_lidar 与
// 参数 common.time_diff_lidar_to_imu，使 IMU 时间对齐到激光时间。时间戳回退时清空
// imu_deque 并丢弃本条，否则入队并更新 last_timestamp_imu。
void imu_cbk(sensor_msgs::msg::Imu::ConstSharedPtr msg_in)
{
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));

    double time_stamp = get_time_sec(msg_in->header.stamp) - timediff_imu_to_lidar -
                        time_lag_IMU_wtr_lidar - time_diff_lidar_to_imu;
    if (time_stamp <= 0)
    {
        std::cout << "imu time stamp is less than 0" << std::endl;
    }
    msg->header.stamp = get_ros_time(time_stamp);

    double timestamp = get_time_sec(msg->header.stamp);

    if (timestamp < last_timestamp_imu)
    {
        RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "imu loop back, clear deque");
        imu_deque.clear();
        last_timestamp_imu = 0.0;
        return;
    }
    // 点云缺失时也必须有界；超过容量明确停止，保留已有样本供错误诊断。
    if (imu_deque.size() >= max_inertial_samples)
    {
        RCLCPP_FATAL(rclcpp::get_logger("li_initialization"),
                     "IMU input queue reached %zu samples; stopping localization before input continuity is lost",
                     max_inertial_samples);
        rclcpp::shutdown();
        return;
    }
    imu_deque.emplace_back(msg);
    last_timestamp_imu = timestamp;
}

// 轮速计回调。时间戳校正量为 timediff_imu_to_vel，回退检测与入队方式同 imu_cbk。
void vel_cbk(geometry_msgs::msg::TwistStamped::ConstSharedPtr msg_in)
{
    geometry_msgs::msg::TwistStamped::SharedPtr msg(new geometry_msgs::msg::TwistStamped(*msg_in));

    double time_stamp = get_time_sec(msg_in->header.stamp) - timediff_imu_to_vel;
    if (time_stamp <= 0)
    {
        std::cout << "vel time stamp is less than 0" << std::endl;
    }
    msg->header.stamp = get_ros_time(time_stamp);

    double timestamp = get_time_sec(msg->header.stamp);

    if (timestamp < last_timestamp_vel)
    {
        RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "vel loop back, clear deque");
        vel_deque.clear();
        vel_var_deque.clear();
        last_timestamp_vel = 0.0;
        return;
    }
    if (vel_deque.size() >= max_inertial_samples)
    {
        RCLCPP_FATAL(rclcpp::get_logger("li_initialization"),
                     "Velocity input queue reached %zu samples; stopping localization before input continuity is lost",
                     max_inertial_samples);
        rclcpp::shutdown();
        return;
    }
    vel_deque.emplace_back(msg);
    vel_var_deque.emplace_back(V3D::Zero());
    last_timestamp_vel = timestamp;
}

void odom_vel_cbk(nav_msgs::msg::Odometry::ConstSharedPtr msg_in)
{
    if (!msg_in) return;
    const V3D lin(msg_in->twist.twist.linear.x, msg_in->twist.twist.linear.y, msg_in->twist.twist.linear.z);
    const V3D ang(msg_in->twist.twist.angular.x, msg_in->twist.twist.angular.y, msg_in->twist.twist.angular.z);
    const V3D var(msg_in->twist.covariance[0], msg_in->twist.covariance[7], msg_in->twist.covariance[14]);
    if (!lin.allFinite() || !ang.allFinite() || !var.allFinite()) return;
    if (vel_max_speed > 0.0 && lin.norm() > vel_max_speed) return;
    for (int i = 0; i < 3; ++i) {
        if (var(i) < 0.0 || (vel_max_input_var > 0.0 && var(i) > vel_max_input_var)) return;
    }
    double time_stamp = get_time_sec(msg_in->header.stamp) - timediff_imu_to_vel;
    if (time_stamp <= 0.0) return;
    if (time_stamp < last_timestamp_vel) {
        RCLCPP_WARN(rclcpp::get_logger("li_initialization"), "odom vel loop back, clear deque");
        vel_deque.clear();
        vel_var_deque.clear();
        last_timestamp_vel = 0.0;
        return;
    }
    // 辅传感器队列满时仅丢弃最旧样本并告警，绝不终止主 LIO。
    while (vel_deque.size() >= max_inertial_samples) {
        vel_deque.pop_front();
        if (!vel_var_deque.empty()) vel_var_deque.pop_front();
    }
    auto msg = std::make_shared<geometry_msgs::msg::TwistStamped>();
    msg->header = msg_in->header;
    msg->header.stamp = get_ros_time(time_stamp);
    msg->twist = msg_in->twist.twist;
    if (vel_var_deque.size() != vel_deque.size()) vel_var_deque.assign(vel_deque.size(), V3D::Zero());
    vel_deque.emplace_back(std::move(msg));
    vel_var_deque.emplace_back(var);
    last_timestamp_vel = time_stamp;
}

// 组装一个 MeasureGroup，由 sync_timer_callback 周期性调用。
// meas 仅由 executor 访问。工作线程忙时，终点更晚的点云替换尚未交接的激光观测，
// 已聚合的 IMU/轮速保留，并追加到新终点前；工作线程持有的 MeasureGroup 不在此处访问。
// 终点按帧首时间加最后一个点的 curvature(ms)计算，不能仅按较新的 header 判断。
// 未覆盖的等待期间继续换帧不延长截止时间，超时只清点云，惯性样本留给下一帧。
// 返回 true 表示 IMU 已覆盖所选点云终点，可以尝试交接。
bool sync_packages(MeasureGroup &meas, std::chrono::steady_clock::time_point now)
{
    // 工作线程长期持锁时不能依赖 handoff 的容量检查；聚合前保留两个输入队列的总上限。
    if (meas.imu.size() + imu_deque.size() > max_inertial_samples ||
        meas.vel.size() + vel_deque.size() > max_inertial_samples)
    {
        RCLCPP_FATAL(rclcpp::get_logger("li_initialization"),
                     "Pending inertial input exceeded %zu samples; stopping localization without discarding buffered samples",
                     max_inertial_samples);
        rclcpp::shutdown();
        return false;
    }
    while (!lidar_buffer.empty())
    {
        auto cloud = std::move(lidar_buffer.front());
        const double begin_time = time_buffer.front();
        lidar_buffer.pop_front();
        time_buffer.pop_front();
        if (!cloud || cloud->empty())
        {
            cout << "SyncPackages lidar frame empty" << endl;
            continue;
        }
        const double end_time = begin_time + cloud->points.back().curvature / 1000.0;
        if (meas.lidar_update && end_time <= meas.lidar_last_time)
            continue;

        // 已覆盖旧终点后，才为新的覆盖等待开启期限；持续缺 IMU 时保留原期限。
        if (!meas.lidar_update ||
            (!imu_deque.empty() && get_time_sec(imu_deque.back()->header.stamp) >= meas.lidar_last_time))
            imu_wait_begin = now;
        meas.lidar = std::move(cloud);
        meas.lidar_beg_time = begin_time;
        meas.lidar_last_time = end_time;
        meas.lidar_update = true;
    }
    if (!meas.lidar_update)
        return false;

    // 等待 IMU 数据覆盖到 lidar_last_time，容忍 DDS 传输带来的到达延迟
    if (imu_deque.empty() || get_time_sec(imu_deque.back()->header.stamp) < meas.lidar_last_time)
    {
        const double waited_s = std::chrono::duration<double>(now - imu_wait_begin).count();
        if (waited_s >= imu_wait_timeout_s)
        {
            RCLCPP_WARN(rclcpp::get_logger("li_initialization"),
                        "IMU coverage timeout after %.3f s, dropping uncovered cloud. "
                        "imu_deque.size=%zu, imu_back=%.6f, lidar_last=%.6f, diff=%.3fms",
                        waited_s, imu_deque.size(),
                        imu_deque.empty() ? 0.0 : get_time_sec(imu_deque.back()->header.stamp),
                        meas.lidar_last_time,
                        (meas.lidar_last_time -
                         (imu_deque.empty() ? 0.0 : get_time_sec(imu_deque.back()->header.stamp))) *
                            1000);
            finishMeasurementGroup(meas);
            return false;
        }
        else
        {
            return false;
        }
    }
    // 激光帧已确定后，把帧内时间范围的 IMU 样本移入 meas
    while (!imu_deque.empty())
    {
        double imu_time = get_time_sec(imu_deque.front()->header.stamp);
        if (imu_time < meas.lidar_last_time)
        {
            meas.imu.emplace_back(imu_deque.front());
            imu_deque.pop_front();
        }
        else
        {
            break;
        }
    }
    // 同样移入帧内时间范围的轮速计样本。
    while (!vel_deque.empty())
    {
        double vel_time = get_time_sec(vel_deque.front()->header.stamp);
        if (vel_time < meas.lidar_last_time)
        {
            const bool has_var = (vel_var_deque.size() == vel_deque.size());
            const V3D var = has_var ? vel_var_deque.front() : V3D::Zero();
            meas.vel.emplace_back(vel_deque.front());
            vel_deque.pop_front();
            if (has_var) vel_var_deque.pop_front();
            if (meas.vel_var.size() + 1 == meas.vel.size()) meas.vel_var.emplace_back(var);
            else if (has_var) {
                meas.vel_var.resize(meas.vel.size() - 1, V3D::Zero());
                meas.vel_var.emplace_back(var);
            }
        }
        else
        {
            break;
        }
    }
    return true;
}
