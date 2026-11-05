// #include <../include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp>
#include "point_lio_enhance/Estimator.h"
#include "point_lio_enhance/lidar_correction.h"
#include <tbb/task_arena.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/combinable.h>

PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
std::vector<int> time_seq;
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI(10000, 1));
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI(10000, 1));
std::vector<PointVector> Nearest_Points;
std::shared_ptr<OctVoxMapType> octvox_ = nullptr; // localmap in octvox
std::vector<float> pointSearchSqDis(NUM_MATCH_POINTS);
int effct_feat_num = 0;
std::uint64_t plane_fit_attempts = 0, plane_fit_accepted = 0;
static_assert(OctVoxMapType::KNNHeapType::capacity >= NUM_MATCH_POINTS,
              "nearest-neighbor capacity must cover minimum plane support");
Eigen::Matrix3d lidar_translation_information = Eigen::Matrix3d::Zero();
Eigen::Matrix<double, 6, 6> lidar_pose_information = Eigen::Matrix<double, 6, 6>::Zero();
bool lidar_degenerate = false;
Eigen::Matrix3d lidar_strong_translation_projection = Eigen::Matrix3d::Identity();
Eigen::Matrix3d lidar_strong_rotation_projection_world = Eigen::Matrix3d::Identity();
double lidar_huber_delta_m = 0.1;
int k = 0;
int idx = -1;
esekfom::esekf<state_output, 30, input_ikfom> kf_output;
input_ikfom input_in;
V3D angvel_avr, acc_avr, acc_avr_norm;
V3D chassis_vel_avr, chassis_angvel_avr;
int feats_down_size = 0;
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);
V3D IMU_T_wrt_Lidar(Zero3d);
M3D IMU_R_wrt_Lidar(Eye3d);
V3D IMU_T_wrt_Vehicle(Zero3d);
M3D IMU_R_wrt_Vehicle(Eye3d);
V3D Vehicle_T_wrt_IMU(Zero3d);
M3D Vehicle_R_wrt_IMU(Eye3d);
V3D Lidar_T_wrt_Vehicle(Zero3d);
M3D Lidar_R_wrt_Vehicle(Eye3d);
// 首帧按 mapping.gravity 模长更新；初始化前采用用户指定的合肥重力，单位 m/s^2。
double G_m_s2 = 9.7947;

double batch_TimeBase_ms = 0.0;

// 构造向量叉乘对应的反对称矩阵，供状态与观测雅可比使用。
Eigen::Matrix3d Vec3ToSkew(const V3D &v)
{
    Eigen::Matrix3d skew;
    skew << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
    return skew;
}

// 为输出模型构造离散过程噪声 Q，dt 单位秒。
// jerk 与加速度噪声共同作用于位置、速度和加速度块，角运动噪声作用于姿态与角速度块。
Eigen::Matrix<double, 30, 30> process_noise_cov_output(const double &dt)
{
    Eigen::Matrix<double, 30, 30> cov;
    cov.setZero();

    double jerk_cov = jerk_cov_output * jerk_cov_output;
    double acc_cov = acc_cov_output * acc_cov_output;
    double gyro_cov = gyr_cov_output * gyr_cov_output;

    M3D Q_jerk;
    Q_jerk << pow(dt, 6) / 36.0, pow(dt, 5) / 12.0, pow(dt, 4) / 6.0, pow(dt, 5) / 12.0,
        pow(dt, 4) / 4.0, pow(dt, 3) / 2.0, pow(dt, 4) / 6.0, pow(dt, 3) / 2.0, pow(dt, 2);
    Q_jerk = Q_jerk * jerk_cov;

    M3D Q_acc;
    Q_acc << pow(dt, 4) / 4.0, pow(dt, 3) / 2.0, 0.0, pow(dt, 3) / 2.0, pow(dt, 2), 0.0, 0.0, 0.0,
        0.0;
    Q_acc = Q_acc * acc_cov;

    // 将两种平移噪声叠加，再填入三轴独立且具有时间积分交叉项的状态块。
    M3D Q_final = Q_jerk + Q_acc;

    Eigen::Matrix2d Q_gyro;
    Q_gyro << pow(dt, 4) / 4.0, pow(dt, 3) / 2.0, pow(dt, 3) / 2.0, pow(dt, 2);
    Q_gyro = Q_gyro * gyro_cov;

    cov.block<3, 3>(0, 0).diagonal() << Q_final(0, 0), Q_final(0, 0), Q_final(0, 0);
    cov.block<3, 3>(0, 12).diagonal() << Q_final(0, 1), Q_final(0, 1), Q_final(0, 1);
    cov.block<3, 3>(12, 0).diagonal() << Q_final(1, 0), Q_final(1, 0), Q_final(1, 0);
    cov.block<3, 3>(0, 18).diagonal() << Q_final(0, 2), Q_final(0, 2), Q_final(0, 2);
    cov.block<3, 3>(18, 0).diagonal() << Q_final(2, 0), Q_final(2, 0), Q_final(2, 0);
    cov.block<3, 3>(12, 12).diagonal() << Q_final(1, 1), Q_final(1, 1), Q_final(1, 1);
    cov.block<3, 3>(12, 18).diagonal() << Q_final(1, 2), Q_final(1, 2), Q_final(1, 2);
    cov.block<3, 3>(18, 12).diagonal() << Q_final(2, 1), Q_final(2, 1), Q_final(2, 1);
    cov.block<3, 3>(18, 18).diagonal() << Q_final(2, 2), Q_final(2, 2), Q_final(2, 2);

    cov.block<3, 3>(3, 3).diagonal() << Q_gyro(0, 0), Q_gyro(0, 0), Q_gyro(0, 0);
    cov.block<3, 3>(3, 15).diagonal() << Q_gyro(0, 1), Q_gyro(0, 1), Q_gyro(0, 1);
    cov.block<3, 3>(15, 3).diagonal() << Q_gyro(1, 0), Q_gyro(1, 0), Q_gyro(1, 0);
    cov.block<3, 3>(15, 15).diagonal() << Q_gyro(1, 1), Q_gyro(1, 1), Q_gyro(1, 1);

    cov.block<3, 3>(21, 21).diagonal() << gravity_cov * dt, gravity_cov * dt, gravity_cov * dt;
    cov.block<3, 3>(24, 24).diagonal() << b_gyr_cov * dt, b_gyr_cov * dt, b_gyr_cov * dt;
    cov.block<3, 3>(27, 27).diagonal() << b_acc_cov * dt, b_acc_cov * dt, b_acc_cov * dt;
    return cov;
}

// 计算 dt 内的状态增量：位置按匀加速度积分，姿态按角速度积分，速度按加速度积分。
Eigen::Matrix<double, 30, 1> get_f_output(state_output &s, const input_ikfom &in, const double &dt)
{
    Eigen::Matrix<double, 30, 1> res = Eigen::Matrix<double, 30, 1>::Zero();
    for (int i = 0; i < 3; i++)
    {
        res(i) = s.vel[i] * dt + 0.5 * (s.acc[i]) * dt * dt;
        res(i + 3) = s.omg[i] * dt;
        res(i + 12) = s.acc[i] * dt;
    }

    return res;
}

// 构造离散状态转移雅可比，包含平移积分耦合与 SO3 姿态扰动传播。
Eigen::Matrix<double, 30, 30> df_dx_output(state_output &s, const input_ikfom &in, const double &dt)
{
    Eigen::Matrix<double, 30, 30> cov = Eigen::Matrix<double, 30, 30>::Identity();

    if (dt < 0.0)
        std::cout << "Warning: negative dt in df_dx_output: " << dt << std::endl;

    cov.template block<3, 3>(0, 12) = dt * Eigen::Matrix3d::Identity();
    cov.template block<3, 3>(0, 18) = 0.5 * dt * dt * Eigen::Matrix3d::Identity();
    cov.template block<3, 3>(12, 18) = dt * Eigen::Matrix3d::Identity();

    MTK::vect<3, double> seg_SO3;
    seg_SO3(0) = -s.omg(0) * dt;
    seg_SO3(1) = -s.omg(1) * dt;
    seg_SO3(2) = -s.omg(2) * dt;

    cov.template block<3, 3>(3, 3) = MTK::SO3<double>::exp(seg_SO3);
    cov.template block<3, 3>(3, 15) = MTK::A_matrix(seg_SO3) * dt;

    return cov;
}

struct LinearSystemAccumulator
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Matrix<double, 21, 21> HTRH;
    Eigen::Matrix<double, 21, 1> HTRz;
    int count;
    std::uint64_t plane_attempts = 0, plane_accepted = 0;

    LinearSystemAccumulator()
    {
        HTRH.setZero();
        HTRz.setZero();
        count = 0;
    }

    // 累加函数
    void join(const LinearSystemAccumulator &other)
    {
        HTRH += other.HTRH;
        HTRz += other.HTRz;
        count += other.count;
        plane_attempts += other.plane_attempts;
        plane_accepted += other.plane_accepted;
    }
};

void h_model_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
    normvec->resize(time_seq[k]);

    // 初始化输出数据
    ekfom_data.H_T_R_inv_H.setZero();
    ekfom_data.H_T_R_inv_z.setZero();
    ekfom_data.effect_feat_num = 0;
    ekfom_data.valid = false;

    static tbb::task_arena arena;

    arena.execute(
        [&]
        {
            // 使用 combinable 维护每个线程的局部 Hessian 和 Bias
            tbb::combinable<LinearSystemAccumulator> local_acc;

            tbb::parallel_for(
                tbb::blocked_range<int>(0, time_seq[k]),
                [&](const tbb::blocked_range<int> &range)
                {
                    // 获取当前线程的局部累加器引用
                    LinearSystemAccumulator &acc = local_acc.local();

                    for (int j = range.begin(); j < range.end(); ++j)
                    {
                        PointType &point_body_j = feats_down_body->points[idx + j + 1];
                        PointType &point_world_j = feats_down_world->points[idx + j + 1];

                        VF(4) pabcd_local;
                        pabcd_local.setZero();

                        pointBodyToWorld_TimeTransform(&point_body_j, &point_world_j,
                                                       point_body_j.curvature / 1000.0,
                                                       batch_TimeBase_ms / 1000.0);

                        V3D p_body(point_body_j.x, point_body_j.y, point_body_j.z);
                        double p_norm = p_body.norm();

                        auto &points_near = Nearest_Points[idx + j + 1];
                        points_near.clear();

                        Eigen::Vector3f pt_query(point_world_j.x, point_world_j.y, point_world_j.z);
                        OctVoxMapType::KNNHeapType top_K;
                        octvox_->getTopK(pt_query, top_K);

                        if (top_K.count > 0)
                        {
                            points_near.reserve(top_K.count);
                            for (int k = 0; k < top_K.count; ++k)
                            {
                                PointType pt_res;
                                pt_res.x = top_K.points_[k].x();
                                pt_res.y = top_K.points_[k].y();
                                pt_res.z = top_K.points_[k].z();
                                pt_res.intensity = point_world_j.intensity;
                                points_near.push_back(pt_res);
                            }
                        }

                        bool is_valid_point = false;
                        if (points_near.size() >= NUM_MATCH_POINTS)
                        {
                            ++acc.plane_attempts;
                            if (esti_plane(pabcd_local, points_near, plane_thr,
                                           plane_max_eigen_ratio, plane_min_tangent_std_m))
                            {
                                ++acc.plane_accepted;
                                const double pd2 = std::abs(static_cast<double>(pabcd_local(0)) * point_world_j.x +
                                                 static_cast<double>(pabcd_local(1)) * point_world_j.y +
                                                 static_cast<double>(pabcd_local(2)) * point_world_j.z +
                                                 static_cast<double>(pabcd_local(3)));
                                if (p_norm > match_s * pd2 * pd2)
                                {
                                    is_valid_point = true;
                                }
                            }
                        }

                        if (!is_valid_point)
                        {
                            continue;
                        }

                        V3D norm_vec(pabcd_local(0), pabcd_local(1), pabcd_local(2));
                        double dt = point_body_j.curvature / 1000.0 - batch_TimeBase_ms / 1000.0;

                        V3D p_imu = Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU;
                        M3D p_imu_crossmat;
                        p_imu_crossmat << SKEW_SYM_MATRX(p_imu);

                        M3D R_offset = MTK::SO3<double>::exp(s.omg * dt);

                        // 2. 计算雅可比 H
                        Eigen::Matrix<double, 21, 1> H_T_col;
                        H_T_col.setZero();

                        // H block 0-3: Position
                        H_T_col.block<3, 1>(0, 0) = norm_vec;
                        // H block 3-6: Rotation
                        H_T_col.block<3, 1>(3, 0) =
                            Vec3ToSkew(R_offset * p_imu) * s.rot.transpose() * norm_vec;
                        // H block 12-15: Velocity
                        H_T_col.block<3, 1>(12, 0) = norm_vec * dt;
                        // H block 15-18: Bias_G (OMG)
                        H_T_col.block<3, 1>(15, 0) =
                            -(s.rot * R_offset * p_imu_crossmat * dt).transpose() * norm_vec;
                        // H block 18-21: Bias_A (Acc)
                        H_T_col.block<3, 1>(18, 0) = norm_vec * (dt * dt / 2.0);

                        // 3. 计算残差 z
                        double residual =
                            -(norm_vec(0) * point_world_j.x + norm_vec(1) * point_world_j.y +
                              norm_vec(2) * point_world_j.z + pabcd_local(3));

                        // 4. 计算权重 R_inv
                        const double robust_weight = g1_lio::lidarHuberWeight(residual, lidar_huber_delta_m);
                        if (robust_weight <= 0.0) continue;
                        const double weight = robust_weight / laser_point_cov;
                        ++acc.count;

                        // 5. 累加到局部 Information Matrix 和 Vector
                        // 使用 rankUpdate 进行上三角更新: HTRH += weight * H_T_col * H_T_col^T
                        acc.HTRH.selfadjointView<Eigen::Upper>().rankUpdate(H_T_col, weight);

                        // HTRz += H^T * R^-1 * z
                        acc.HTRz.noalias() += H_T_col * (weight * residual);
                    }
                });

            // 汇总所有线程的结果
            local_acc.combine_each(
                [&](const LinearSystemAccumulator &local)
                {
                    ekfom_data.H_T_R_inv_H += local.HTRH;
                    ekfom_data.H_T_R_inv_z += local.HTRz;
                    ekfom_data.effect_feat_num += local.count;
                    plane_fit_attempts += local.plane_attempts;
                    plane_fit_accepted += local.plane_accepted;
                });
        });

    // 补全 Hessian 的下三角 (因为 rankUpdate 只更新了上三角)
    ekfom_data.H_T_R_inv_H.triangularView<Eigen::Lower>() = ekfom_data.H_T_R_inv_H.transpose();

    if (ekfom_data.effect_feat_num == 0)
        ekfom_data.valid = false;
    else
        ekfom_data.valid = true;

    effct_feat_num += ekfom_data.effect_feat_num;
    lidar_translation_information += ekfom_data.H_T_R_inv_H.block<3, 3>(0, 0);
    Eigen::Matrix<double, 6, 6> world_from_pose_error = Eigen::Matrix<double, 6, 6>::Identity();
    world_from_pose_error.block<3, 3>(3, 3) = s.rot;
    lidar_pose_information.noalias() += world_from_pose_error *
        ekfom_data.H_T_R_inv_H.block<6, 6>(0, 0) * world_from_pose_error.transpose();

    if (lidar_degenerate)
    {
        // Project observation columns, preserving all legitimate cross-covariance
        // updates. The full-scan geometry above always accumulates raw information.
        Eigen::Matrix<double, 21, 21> projection = Eigen::Matrix<double, 21, 21>::Identity();
        for (const int offset : {0, 12, 18})
            projection.block<3, 3>(offset, offset) = lidar_strong_translation_projection;
        const Eigen::Matrix3d local_rotation_projection =
            s.rot.transpose() * lidar_strong_rotation_projection_world * s.rot;
        for (const int offset : {3, 15})
            projection.block<3, 3>(offset, offset) = local_rotation_projection;
        if (!g1_lio::projectLidarInformation(ekfom_data.H_T_R_inv_H,
                                            ekfom_data.H_T_R_inv_z, projection))
            ekfom_data.valid = false;
    }
}

void h_model_IMU_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
    // build h_x_IMU
    Eigen::MatrixXd h_x_IMU = Eigen::Matrix<double, 6, 30>::Zero();

    V3D z_omg = angvel_avr - s.omg - s.bg;

    V3D acc_m_s2 = acc_avr * G_m_s2 / acc_norm; // in m/s^2
    V3D z_acc = acc_m_s2 - s.rot.transpose() * (s.acc - s.gravity) - s.ba;

    h_x_IMU.block<3, 3>(0, 15) = Eigen::Matrix3d::Identity();
    h_x_IMU.block<3, 3>(0, 24) = Eigen::Matrix3d::Identity();

    M3D hat_RT_acc_minus_g;
    V3D acc_minus_g = s.acc - s.gravity;
    V3D RT_acc_minus_g = s.rot.transpose() * acc_minus_g;
    hat_RT_acc_minus_g << SKEW_SYM_MATRX(RT_acc_minus_g);

    h_x_IMU.block<3, 3>(3, 3) = hat_RT_acc_minus_g;
    h_x_IMU.block<3, 3>(3, 18) = s.rot.transpose();
    // h_x_IMU.block<3,3>(3, 21) = - s.rot.transpose();
    h_x_IMU.block<3, 3>(3, 27) = Eigen::Matrix3d::Identity();

    ekfom_data.z_IMU.resize(6, 1);
    ekfom_data.R_IMU.resize(6, 1);
    ekfom_data.h_x_IMU.resize(6, 30);

    // Check Acc via chi-square test
    {
        Eigen::Matrix<double, 3, 30> H_a = h_x_IMU.block<3, 30>(3, 0);
        Eigen::Matrix3d S_a = H_a * kf_output.P_ * H_a.transpose();
        S_a.diagonal().array() += imu_meas_acc_cov;

        double chi2_acc = z_acc.transpose() * S_a.inverse() * z_acc;
        if (chi2_acc > 14.2)
        {
            h_x_IMU.block<3, 3>(3, 21).setZero();
            h_x_IMU.block<3, 3>(3, 27).setZero();
            // std::cout << "Warning: Acc chi2 test failed: " << chi2_acc << std::endl;
        }
    }

    int valid_data_dimension = 0;
    for (int i = 0; i < 3; i++)
    {
        if (fabs(angvel_avr(i)) < 0.99 * satu_gyro)
        {
            ekfom_data.h_x_IMU.block<1, 30>(valid_data_dimension, 0) = h_x_IMU.block<1, 30>(i, 0);
            ekfom_data.z_IMU(valid_data_dimension) = z_omg(i);
            ekfom_data.R_IMU(valid_data_dimension) = imu_meas_omg_cov;
            valid_data_dimension++;
        }
    }
    for (int i = 0; i < 3; i++)
    {
        if (fabs(acc_m_s2(i)) < 0.99 * satu_acc)
        {
            ekfom_data.h_x_IMU.block<1, 30>(valid_data_dimension, 0) =
                h_x_IMU.block<1, 30>(3 + i, 0);
            ekfom_data.z_IMU(valid_data_dimension) = z_acc(i);
            ekfom_data.R_IMU(valid_data_dimension) = imu_meas_acc_cov;
            valid_data_dimension++;
        }
    }
    ekfom_data.h_x_IMU.conservativeResize(valid_data_dimension, 30);
    ekfom_data.z_IMU.conservativeResize(valid_data_dimension);
    ekfom_data.R_IMU.conservativeResize(valid_data_dimension);
}

void h_model_Vel_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
    chassis_vel_avr(2) = 0.0;
    // std::cout<< "chassis_vel_avr: " << chassis_vel_avr.transpose() << std::endl;
    // std::cout<< "chassis_angvel_avr: " << chassis_angvel_avr.transpose() << std::endl;
    // chassis_angvel_avr
    // print offset t and R
    Eigen::Matrix3d R_Vehicle_to_IMU = s.offset_R_V_to_I;
    Eigen::Vector3d T_Vehicle_to_IMU = s.offset_t_V_to_I;
    // std::cout << "Estimated extrinsic T_vehicle_wrt_imu: " << T_Vehicle_to_IMU.transpose() << std::endl;
    // std::cout << "Estimated extrinsic R_vehicle_wrt_imu: " << std::endl << R_Vehicle_to_IMU << std::endl;

    Eigen::Matrix3d R_imu_to_world = s.rot.transpose();

    V3D z_vel = chassis_vel_avr - (s.offset_R_V_to_I * R_imu_to_world * s.vel +
                                   Vec3ToSkew(s.offset_R_V_to_I * s.omg) * (-s.offset_t_V_to_I));

    // cout << "z_vel: " << z_vel(2) << endl;

    M3D ph_pdeltaTheta = s.offset_R_V_to_I * Vec3ToSkew(R_imu_to_world * s.vel);

    M3D ph_pdeltaOffsetR = -s.offset_R_V_to_I * Vec3ToSkew(R_imu_to_world * s.vel) -
                           Vec3ToSkew(s.offset_t_V_to_I) * s.offset_R_V_to_I * Vec3ToSkew(s.omg);
    M3D ph_pdeltaOffsetT = -Vec3ToSkew(s.offset_R_V_to_I * s.omg);

    M3D ph_pdeltaV = s.offset_R_V_to_I * R_imu_to_world;

    M3D ph_pdeltaOmega = Vec3ToSkew(s.offset_t_V_to_I) * s.offset_R_V_to_I;

    Eigen::MatrixXd h_x_VEL = Eigen::Matrix<double, 3, 30>::Zero();
    h_x_VEL.block<3, 3>(0, 3) = ph_pdeltaTheta;
    if (extrinsic_est_en)
    {
        h_x_VEL.block<3, 3>(0, 6) = ph_pdeltaOffsetR;
        h_x_VEL.block<3, 3>(0, 9) = ph_pdeltaOffsetT;
    }
    h_x_VEL.block<3, 3>(0, 12) = ph_pdeltaV;
    h_x_VEL.block<3, 3>(0, 15) = ph_pdeltaOmega;

    // use vz only
    ekfom_data.z_VEL.resize(3, 1);
    ekfom_data.R_VEL.resize(3, 1);
    ekfom_data.h_x_VEL.resize(3, 30);

    ekfom_data.h_x_VEL.block<3, 30>(0, 0) = h_x_VEL.block<3, 30>(0, 0);
    ekfom_data.z_VEL = z_vel;
    ekfom_data.R_VEL = Eigen::Vector3d(chassis_angvel_avr(0) + vel_meas_cov,
                                       chassis_angvel_avr(1) + vel_meas_cov, vel_meas_cov);
}

void retract_P(Eigen::Matrix<double, 30, 1> &error_state, Eigen::Matrix<double, 30, 30> &P)
{
    // 这个函数用于在delta x注入名义状态量之后，更新协方差矩阵P
    M3D J_rot_theta, J_rot_offset;
    J_rot_theta << Eigen::Matrix3d::Identity() - 0.5 * Vec3ToSkew(error_state.block<3, 1>(3, 0));
    J_rot_offset << Eigen::Matrix3d::Identity() - 0.5 * Vec3ToSkew(error_state.block<3, 1>(6, 0));

    P.block<3, 30>(3, 0) = J_rot_theta * P.block<3, 30>(3, 0);
    P.block<3, 30>(6, 0) = J_rot_offset * P.block<3, 30>(6, 0);
    P.block<30, 3>(0, 3) = P.block<30, 3>(0, 3) * J_rot_theta.transpose();
    P.block<30, 3>(0, 6) = P.block<30, 3>(0, 6) * J_rot_offset.transpose();
}

void pointBodyToWorld(PointType const *const pi, PointType *const po)
{
    V3D p_body(pi->x, pi->y, pi->z);

    V3D p_global;
    p_global = kf_output.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) +
               kf_output.x_.pos; // .normalized()

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void pointBodyToWorld_TimeTransform(PointType const *const pi, PointType *const po,
                                    double point_time, double time_base)
{
    double dt = point_time - time_base;

    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global;

    p_global = kf_output.x_.rot * MTK::SO3<double>::exp(kf_output.x_.omg * dt) *
                   (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) +
               kf_output.x_.pos + kf_output.x_.vel * dt + 0.5 * kf_output.x_.acc * dt * dt;

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
}
