// IMU 初始化。沿用 BPX batch_lio 参考实现：累积 IMU 样本求均值，样本数超过 MAX_INI_COUNT 后结束，
// 不检查是否静止。姿态不限定为直立。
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

// 与参考实现一致：首个数据组先以第一个样本作为均值、N 记为 1，随后把该组全部样本
// 逐个并入累积均值。meas.imu 必须非空。
void ImuProcess::IMU_init(const MeasureGroup &meas, int &N)
{
    V3D cur_acc, cur_gyr;
    if (b_first_frame_)
    {
        Reset();
        N = 1;
        b_first_frame_ = false;
        const auto &imu_acc = meas.imu.front()->linear_acceleration;
        const auto &gyr_acc = meas.imu.front()->angular_velocity;
        mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
        mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    }
    for (const auto &imu : meas.imu)
    {
        const auto &imu_acc = imu->linear_acceleration;
        const auto &gyr_acc = imu->angular_velocity;
        cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
        cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
        mean_acc = (mean_acc * N + cur_acc) / (N + 1);
        mean_gyr = (mean_gyr * N + cur_gyr) / (N + 1);
        N++;
    }
    RCLCPP_INFO(logger, "IMU Initializing: %.1f%%", double(N) / MAX_INI_COUNT * 100);
}

void ImuProcess::Process(const MeasureGroup &meas, PointCloudXYZI::Ptr &cloud)
{
    // 初始化只在启动阶段运行；样本数超过 MAX_INI_COUNT 的那个数据组即完成，
    // 完成前不输出点云。
    if (imu_need_init_)
    {
        if (meas.imu.empty())
        {
            cloud->clear();
            return;
        }
        IMU_init(meas, init_iter_num);
        if (init_iter_num <= MAX_INI_COUNT)
        {
            cloud->clear();
            return;
        }
        imu_need_init_ = false;
        after_imu_init_ = true;
        RCLCPP_INFO(logger, "IMU initialization accepted: %d samples, no stationarity check",
                    init_iter_num);
    }
    cloud = meas.lidar;
}
