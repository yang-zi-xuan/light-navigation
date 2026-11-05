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
    stationary_window_.clear();
    last_init_warning_ = std::chrono::steady_clock::time_point{};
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

void ImuProcess::AddInitialBiasUncertainty(Eigen::Matrix<double, 30, 30> &covariance,
                                           const Eigen::Matrix3d &rotation) const
{
    if (!rotation.allFinite() || !covariance.allFinite() || !gravity_.allFinite() ||
        gravity_.squaredNorm() < 1e-12 || !std::isfinite(initial_accel_bias_std_m_s2) ||
        initial_accel_bias_std_m_s2 <= 0.0)
        throw std::invalid_argument("invalid initial bias covariance input");
    const Eigen::Vector3d gravity_body = rotation.transpose() * (-gravity_);
    Eigen::Matrix3d skew;
    skew << SKEW_SYM_MATRX(gravity_body);
    Eigen::Matrix<double, 30, 3> shared_error = Eigen::Matrix<double, 30, 3>::Zero();
    // [g_body]x*dtheta + dba = 0 for transverse bias errors. The same
    // latent error supplies both blocks, retaining this static ambiguity.
    shared_error.block<3, 3>(3, 0) =
        initial_accel_bias_std_m_s2 * skew / gravity_body.squaredNorm();
    shared_error.block<3, 3>(27, 0) =
        initial_accel_bias_std_m_s2 * Eigen::Matrix3d::Identity();
    const Eigen::Matrix<double, 30, 30> candidate =
        covariance + shared_error * shared_error.transpose();
    if (!candidate.allFinite())
        throw std::invalid_argument("initial bias covariance overflow");
    covariance = candidate;
}

bool ImuProcess::stationary(const MeasureGroup &meas) const
{
    g1_lio::StationaryImuWindow window;
    double stamp = -1.0;
    for (const auto &imu : meas.imu)
    {
        const auto &a = imu->linear_acceleration;
        const auto &w = imu->angular_velocity;
        stamp = get_time_sec(imu->header.stamp);
        window.append(stamp, V3D(a.x, a.y, a.z), V3D(w.x, w.y, w.z), stationary_duration_s);
    }
    const double duration = meas.imu.empty() ? 0.0 :
        std::max(0.0, stamp - get_time_sec(meas.imu.front()->header.stamp));
    return window.summary(stamp, expected_acc_norm, duration, stationary_gyro_rad_s,
                          stationary_accel_ratio, 1).quiet;
}

void ImuProcess::IMU_init(const MeasureGroup &meas, int &count)
{
    // Processing retains the IMU tail beyond its last point. Re-reading that tail
    // is not a clock reversal and must not count it twice in the statistical window.
    if (!meas.imu.empty() && get_time_sec(meas.imu.back()->header.stamp) < last_static_stamp_)
    {
        stationary_window_.clear();
        last_static_stamp_ = -1.0;
    }
    for (const auto &imu : meas.imu)
    {
        const double stamp = get_time_sec(imu->header.stamp);
        if (std::isfinite(stamp) && stamp <= last_static_stamp_) continue;
        const auto &a = imu->linear_acceleration;
        const auto &w = imu->angular_velocity;
        stationary_window_.append(stamp, V3D(a.x, a.y, a.z), V3D(w.x, w.y, w.z),
                                  stationary_duration_s);
        last_static_stamp_ = stamp;
    }
    const auto statistics = stationarySummary();
    count = statistics.samples;
    first_static_stamp_ = statistics.stamp - statistics.duration;
    if (imu_need_init_)
    {
        mean_acc = statistics.mean_acc;
        mean_gyr = statistics.mean_gyro;
    }
    b_first_frame_ = false;
}

g1_lio::StationaryImuSummary ImuProcess::stationarySummary() const
{
    return stationarySummary(last_static_stamp_);
}

g1_lio::StationaryImuSummary ImuProcess::stationarySummary(double end_stamp) const
{
    return stationary_window_.summary(end_stamp, expected_acc_norm, stationary_duration_s,
                                      stationary_gyro_rad_s, stationary_accel_ratio, MAX_INI_COUNT);
}

void ImuProcess::Process(const MeasureGroup &meas, PointCloudXYZI::Ptr &cloud)
{
    // Keep statistics current after initialization too. The worker owns this object.
    IMU_init(meas, init_iter_num);
    if (imu_need_init_)
    {
        const auto statistics = stationarySummary();
        if (!statistics.quiet)
        {
            const auto now = std::chrono::steady_clock::now();
            if (last_init_warning_ == std::chrono::steady_clock::time_point{} ||
                now - last_init_warning_ >= std::chrono::seconds(5))
            {
                RCLCPP_WARN(logger, "Waiting for stationary IMU initialization: reason=%s samples=%d "
                            "duration=%.3f gyro_rms=%.4f accel_rms=%.4f norm_error=%.4f outliers=%.3f",
                            statistics.reason.c_str(), statistics.samples, statistics.duration,
                            statistics.gyro_rms, statistics.accel_rms, statistics.accel_norm_error,
                            statistics.outlier_fraction);
                last_init_warning_ = now;
            }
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
