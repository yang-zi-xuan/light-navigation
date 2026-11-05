// G1 静态 IMU 初始化。以连续静止时间建立重力和零偏初值，姿态不限定为直立。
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

bool ImuProcess::stationary(const MeasureGroup &meas) const
{
    if (meas.imu.empty())
        return false;
    const auto &first_acc = meas.imu.front()->linear_acceleration;
    const V3D reference_acc = init_iter_num > 0 ? mean_acc : V3D(first_acc.x, first_acc.y, first_acc.z);
    // 首批缓存同样检查方向变化，防止长窗口中的运动读数直接完成初始化。
    for (const auto &imu : meas.imu)
    {
        const auto &a = imu->linear_acceleration;
        const auto &w = imu->angular_velocity;
        const V3D acc(a.x, a.y, a.z), gyro(w.x, w.y, w.z);
        if (!acc.allFinite() || !gyro.allFinite() || gyro.norm() > stationary_gyro_rad_s ||
            std::abs(acc.norm() - expected_acc_norm) > expected_acc_norm * 0.15 ||
            (acc - reference_acc).norm() > expected_acc_norm * stationary_accel_ratio)
            return false;
    }
    return true;
}

void ImuProcess::IMU_init(const MeasureGroup &meas, int &count)
{
    if (!stationary(meas))
    {
        Reset();
        return;
    }
    for (const auto &imu : meas.imu)
    {
        const double stamp = get_time_sec(imu->header.stamp);
        if (last_static_stamp_ >= 0.0 && (stamp <= last_static_stamp_ || stamp - last_static_stamp_ > 0.1))
        {
            Reset();
            return;
        }
        if (first_static_stamp_ < 0.0)
            first_static_stamp_ = stamp;
        last_static_stamp_ = stamp;
        const auto &a = imu->linear_acceleration;
        const auto &w = imu->angular_velocity;
        ++count;
        mean_acc += (V3D(a.x, a.y, a.z) - mean_acc) / count;
        mean_gyr += (V3D(w.x, w.y, w.z) - mean_gyr) / count;
    }
    b_first_frame_ = false;
}

void ImuProcess::Process(const MeasureGroup &meas, PointCloudXYZI::Ptr &cloud)
{
    if (imu_need_init_)
    {
        IMU_init(meas, init_iter_num);
        if (init_iter_num < MAX_INI_COUNT || last_static_stamp_ - first_static_stamp_ < stationary_duration_s)
        {
            cloud->clear();
            return;
        }
        imu_need_init_ = false;
        after_imu_init_ = true;
        RCLCPP_INFO(logger, "G1 stationary IMU initialization accepted: %d samples, %.3f s",
                    init_iter_num, last_static_stamp_ - first_static_stamp_);
    }
    cloud = meas.lidar;
}
