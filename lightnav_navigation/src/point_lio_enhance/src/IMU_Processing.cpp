// G1 IMU 初始化。以一段时间内的 IMU 平均值建立重力和零偏初值，姿态不限定为直立。
// 窗口内不逐样本拒绝：步态抖动和短时扰动在平均值中抵消，只有窗口平均角速度或平均比力
// 模长偏离静止值时才丢弃整个窗口重新累积。IMU 时间戳与有限值检查属于数据有效性，保持逐样本检查。
#include "point_lio_enhance/IMU_Processing.h"
#include <stdexcept>

const bool time_list(PointType &x, PointType &y) { return x.curvature < y.curvature; }
void ImuProcess::set_gyr_cov(const V3D &scaler) { cov_gyr_scale = scaler; }
void ImuProcess::set_acc_cov(const V3D &scaler) { cov_vel_scale = scaler; }
ImuProcess::ImuProcess() : logger(rclcpp::get_logger("ImuProcess")) { Reset(); }
ImuProcess::~ImuProcess() {}

void ImuProcess::Reset()
{
    mean_acc.setZero();
    mean_gyr.setZero();
    imu_need_init_ = true;
    after_imu_init_ = false;
    b_first_frame_ = true;
    init_iter_num = 0;
    first_static_stamp_ = -1.0;
    last_static_stamp_ = -1.0;
    time_last_scan = 0.0;
}

void ImuProcess::Set_init(const Eigen::Vector3d &acc, Eigen::Matrix3d &rot, double yaw)
{
    if (!acc.allFinite() || acc.norm() < 1e-8 || !gravity_.allFinite() || gravity_.norm() < 1e-8)
        throw std::invalid_argument("nonfinite or zero gravity initialization input");
    const Eigen::Vector3d g = acc.normalized();
    const double roll = std::atan2(g.y(), g.z());
    const double pitch = std::atan2(-g.x(), std::hypot(g.y(), g.z()));
    const Eigen::Quaterniond map_from_gravity =
        Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), -gravity_.normalized());
    rot = map_from_gravity * Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

const char *ImuProcess::windowRejection() const
{
    // 平均角速度向量的模长：持续转动不会被抵消，往复摆动会被抵消。
    if (mean_gyr.norm() > stationary_gyro_rad_s) return "mean_angular_rate";
    // 平均比力的模长应接近重力，自由落体、持续加速或传感器异常时偏离。
    if (std::abs(mean_acc.norm() - expected_acc_norm) > expected_acc_norm * stationary_accel_ratio)
        return "mean_acceleration_magnitude";
    return nullptr;
}

void ImuProcess::IMU_init(const MeasureGroup &meas, int &count)
{
    if (meas.imu.empty())
    {
        init_wait_reason_ = "no_imu_samples";
        return;
    }
    for (const auto &imu : meas.imu)
    {
        const auto &a = imu->linear_acceleration;
        const auto &w = imu->angular_velocity;
        const V3D acc(a.x, a.y, a.z), gyro(w.x, w.y, w.z);
        if (!acc.allFinite() || !gyro.allFinite())
        {
            Reset();
            init_wait_reason_ = "non_finite_imu";
            return;
        }
        const double stamp = get_time_sec(imu->header.stamp);
        // 跨越时间回退或间断的样本不能组成一段连续窗口的平均值。
        if (last_static_stamp_ >= 0.0 && (stamp <= last_static_stamp_ || stamp - last_static_stamp_ > 0.1))
        {
            const bool regressed = stamp <= last_static_stamp_;
            Reset();
            init_wait_reason_ = regressed ? "imu_stamp_not_increasing" : "imu_gap_over_0.1s";
            return;
        }
        if (first_static_stamp_ < 0.0)
            first_static_stamp_ = stamp;
        last_static_stamp_ = stamp;
        ++count;
        mean_acc += (acc - mean_acc) / count;
        mean_gyr += (gyro - mean_gyr) / count;
    }
    init_wait_reason_ = "collecting_window";
    b_first_frame_ = false;
}

void ImuProcess::Process(const MeasureGroup &meas, PointCloudXYZI::Ptr &cloud)
{
    if (imu_need_init_)
    {
        IMU_init(meas, init_iter_num);
        // 窗口需同时满足最少样本数和连续时长，之后才对窗口平均值判断一次。
        bool accepted = init_iter_num >= MAX_INI_COUNT &&
                        last_static_stamp_ - first_static_stamp_ >= stationary_duration_s;
        if (accepted)
        {
            if (const char *reason = windowRejection())
            {
                RCLCPP_WARN_THROTTLE(logger, init_status_clock_, 2000,
                    "LIO initialization window rejected: %s; mean_gyro=%.3f/%.3f rad/s; "
                    "mean_acc_norm=%.3f (expected %.3f, ratio limit %.3f)",
                    reason, mean_gyr.norm(), stationary_gyro_rad_s, mean_acc.norm(),
                    expected_acc_norm, stationary_accel_ratio);
                Reset();
                init_wait_reason_ = reason;
                accepted = false;
            }
        }
        if (!accepted)
        {
            RCLCPP_WARN_THROTTLE(logger, init_status_clock_, 2000,
                "LIO initialization waiting: %s; samples=%d/%d; window=%.3f/%.3f s",
                init_wait_reason_, init_iter_num, MAX_INI_COUNT,
                std::max(0.0, last_static_stamp_ - first_static_stamp_), stationary_duration_s);
            cloud->clear();
            return;
        }
        imu_need_init_ = false;
        after_imu_init_ = true;
        RCLCPP_INFO(logger,
                    "G1 IMU window initialization accepted: %d samples, %.3f s, mean_gyro=%.3f rad/s, mean_acc_norm=%.3f",
                    init_iter_num, last_static_stamp_ - first_static_stamp_, mean_gyr.norm(), mean_acc.norm());
    }
    cloud = meas.lidar;
}
