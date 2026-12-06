// #include <../include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp>
#include "point_lio_enhance/Estimator.h"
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
int k = 0;
int idx = -1;
esekfom::esekf<state_output, 30, input_ikfom> kf_output;
input_ikfom input_in;
V3D angvel_avr, acc_avr, acc_avr_norm;
V3D chassis_vel_avr(Zero3d), chassis_angvel_avr(Zero3d), chassis_vel_var(Zero3d);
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
    }
};

void h_model_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
    const int batch_n = time_seq[k];

    // 初始化输出数据
    ekfom_data.H_T_R_inv_H.setZero();
    ekfom_data.H_T_R_inv_z.setZero();
    ekfom_data.effect_feat_num = 0;
    ekfom_data.valid = false;

    const M3D R_rot = s.rot.matrix();
    const M3D R_rot_T = R_rot.transpose();
    const double weight = 1.0 / laser_point_cov;
    const double time_base_s = batch_TimeBase_ms * 1e-3;

    auto process_point = [&](int j, LinearSystemAccumulator &acc)
    {
        const PointType &point_body_j = feats_down_body->points[idx + j + 1];
        PointType &point_world_j = feats_down_world->points[idx + j + 1];

        const double dt = point_body_j.curvature * 1e-3 - time_base_s;
        const V3D p_body(point_body_j.x, point_body_j.y, point_body_j.z);
        const double p_norm = p_body.norm();

        const V3D p_imu = Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU;
        const M3D R_offset = MTK::SO3<double>::exp(s.omg * dt);
        const V3D p_rot = R_offset * p_imu;
        const V3D p_world = R_rot * p_rot + s.pos + s.vel * dt + (0.5 * dt * dt) * s.acc;

        point_world_j.x = static_cast<float>(p_world(0));
        point_world_j.y = static_cast<float>(p_world(1));
        point_world_j.z = static_cast<float>(p_world(2));

        const Eigen::Vector3f pt_query(point_world_j.x, point_world_j.y, point_world_j.z);
        OctVoxMapType::KNNHeapType top_K;
        octvox_->getTopK(pt_query, top_K);

        if (top_K.count < NUM_MATCH_POINTS)
        {
            return;
        }

        VF(4) pabcd_local;
        if (!esti_plane_points(pabcd_local, top_K.points_, plane_thr))
        {
            return;
        }

        const float pd2 = std::fabs(pabcd_local(0) * point_world_j.x +
                                    pabcd_local(1) * point_world_j.y +
                                    pabcd_local(2) * point_world_j.z + pabcd_local(3));
        if (!(p_norm > match_s * pd2 * pd2))
        {
            return;
        }

        acc.count++;

        const V3D norm_vec(pabcd_local(0), pabcd_local(1), pabcd_local(2));
        const V3D rotT_n = R_rot_T * norm_vec;

        // 2. 计算雅可比 H (algebraically identical to skew-matrix form, without redundant matrix multiplies)
        Eigen::Matrix<double, 21, 1> H_T_col;
        H_T_col.setZero();

        // H block 0-3: Position
        H_T_col.block<3, 1>(0, 0) = norm_vec;
        // H block 3-6: Rotation = [R_offset * p_imu]_x * s.rot^T * norm_vec
        H_T_col.block<3, 1>(3, 0) = p_rot.cross(rotT_n);
        // H block 12-15: Velocity
        H_T_col.block<3, 1>(12, 0) = norm_vec * dt;
        // H block 15-18: OMG = -(s.rot * R_offset * [p_imu]_x * dt)^T * norm_vec = dt * (p_imu x (R_offset^T * rotT_n))
        H_T_col.block<3, 1>(15, 0) = dt * p_imu.cross(R_offset.transpose() * rotT_n);
        // H block 18-21: Acc
        H_T_col.block<3, 1>(18, 0) = norm_vec * (0.5 * dt * dt);

        // 3. 计算残差 z
        const double residual =
            -(norm_vec(0) * point_world_j.x + norm_vec(1) * point_world_j.y +
              norm_vec(2) * point_world_j.z + pabcd_local(3));

        // 5. 累加到局部 Information Matrix 和 Vector
        acc.HTRH.selfadjointView<Eigen::Upper>().rankUpdate(H_T_col, weight);
        acc.HTRz.noalias() += H_T_col * (weight * residual);
    };

    // Avoid TBB scheduling/TLS overhead on typical small batches (~40-150 pts).
    if (batch_n < 256 || tbb_max_thread_global <= 1)
    {
        LinearSystemAccumulator acc;
        for (int j = 0; j < batch_n; ++j)
        {
            process_point(j, acc);
        }
        ekfom_data.H_T_R_inv_H = acc.HTRH;
        ekfom_data.H_T_R_inv_z = acc.HTRz;
        ekfom_data.effect_feat_num = acc.count;
    }
    else
    {
        static tbb::task_arena arena;
        arena.execute(
            [&]
            {
                tbb::combinable<LinearSystemAccumulator> local_acc;
                tbb::parallel_for(
                    tbb::blocked_range<int>(0, batch_n, 64),
                    [&](const tbb::blocked_range<int> &range)
                    {
                        LinearSystemAccumulator &acc = local_acc.local();
                        for (int j = range.begin(); j < range.end(); ++j)
                        {
                            process_point(j, acc);
                        }
                    });
                local_acc.combine_each(
                    [&](const LinearSystemAccumulator &local)
                    {
                        ekfom_data.H_T_R_inv_H += local.HTRH;
                        ekfom_data.H_T_R_inv_z += local.HTRz;
                        ekfom_data.effect_feat_num += local.count;
                    });
            });
    }

    // 补全 Hessian 的下三角 (因为 rankUpdate 只更新了上三角)
    ekfom_data.H_T_R_inv_H.triangularView<Eigen::Lower>() = ekfom_data.H_T_R_inv_H.transpose();

    if (ekfom_data.effect_feat_num == 0)
        ekfom_data.valid = false;
    else
        ekfom_data.valid = true;

    effct_feat_num += ekfom_data.effect_feat_num;
}

void h_model_IMU_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
    // build h_x_IMU (stack-allocated, zero heap allocs at 200 Hz)
    Eigen::Matrix<double, 6, 30> h_x_IMU = Eigen::Matrix<double, 6, 30>::Zero();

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

    // Check Acc via chi-square test (exploits sparsity of H_a: only blocks 3, 18, 27 are non-zero)
    {
        const M3D R_rot = s.rot.matrix();
        const M3D R_T = R_rot.transpose();
        const M3D H3_T = hat_RT_acc_minus_g.transpose();
        const auto &P = kf_output.P_;
        Eigen::Matrix3d S_a =
            hat_RT_acc_minus_g * (P.block<3, 3>(3, 3) * H3_T + P.block<3, 3>(3, 18) * R_rot + P.block<3, 3>(3, 27)) +
            R_T * (P.block<3, 3>(18, 3) * H3_T + P.block<3, 3>(18, 18) * R_rot + P.block<3, 3>(18, 27)) +
            P.block<3, 3>(27, 3) * H3_T + P.block<3, 3>(27, 18) * R_rot + P.block<3, 3>(27, 27);
        S_a.diagonal().array() += imu_meas_acc_cov;

        double chi2_acc = z_acc.transpose() * S_a.ldlt().solve(z_acc);
        if (chi2_acc > 14.2)
        {
            h_x_IMU.block<3, 3>(3, 21).setZero();
            h_x_IMU.block<3, 3>(3, 27).setZero();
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
    ekfom_data.valid = false;
    if (!chassis_vel_avr.allFinite() || !chassis_vel_var.allFinite())
        return;
    if (vel_max_speed > 0.0 && chassis_vel_avr.norm() > vel_max_speed)
        return;
    for (int i = 0; i < 3; ++i)
    {
        if (chassis_vel_var(i) < 0.0 ||
            (vel_max_input_var > 0.0 && chassis_vel_var(i) > vel_max_input_var))
            return;
    }

    V3D v_meas = chassis_vel_avr;
    if (vel_zero_z)
        v_meas(2) = 0.0;

    const double r_xy_floor = std::max(1e-4, vel_meas_cov);
    const double r_z_floor = std::max(1e-4, vel_meas_cov_z);
    V3D R_diag(chassis_vel_var(0) + r_xy_floor,
               chassis_vel_var(1) + r_xy_floor,
               chassis_vel_var(2) + r_z_floor);

    const Eigen::Matrix3d R_world_to_imu = s.rot.transpose();
    const V3D v_imu = R_world_to_imu * s.vel;

    Eigen::Matrix<double, 3, 30> h_x_VEL = Eigen::Matrix<double, 3, 30>::Zero();
    V3D v_pred;
    if (vel_in_imu_frame)
    {
        // Velocity measurement is already transformed to g1_lio_imu frame (e.g. via waist FK).
        v_pred = v_imu;
        h_x_VEL.block<3, 3>(0, 3) = Vec3ToSkew(v_imu);
        h_x_VEL.block<3, 3>(0, 12) = R_world_to_imu;
    }
    else
    {
        // offset_R_V_to_I = R_{I<-V}, offset_t_V_to_I = t_{V in I}.
        // Rigid velocity of V origin expressed in V frame:
        //   v_V^V = R_{V<-I} * (R_{W<-I}^T * v_I^W + omg_I x t_{V in I}).
        const Eigen::Matrix3d R_VI = s.offset_R_V_to_I.transpose();
        const V3D t_V_in_I = s.offset_t_V_to_I;
        v_pred = R_VI * (v_imu + s.omg.cross(t_V_in_I));
        h_x_VEL.block<3, 3>(0, 3) = R_VI * Vec3ToSkew(v_imu);
        h_x_VEL.block<3, 3>(0, 12) = R_VI * R_world_to_imu;
        h_x_VEL.block<3, 3>(0, 15) = -R_VI * Vec3ToSkew(t_V_in_I);
        if (extrinsic_est_en)
        {
            h_x_VEL.block<3, 3>(0, 6) = Vec3ToSkew(v_pred);
            h_x_VEL.block<3, 3>(0, 9) = R_VI * Vec3ToSkew(s.omg);
        }
    }

    const V3D z_vel = v_meas - v_pred;
    if (!z_vel.allFinite())
        return;

    // 3-DoF Mahalanobis chi-square gate + smooth covariance inflation for micro-slip robustness.
    Eigen::Matrix3d S = h_x_VEL * kf_output.P_ * h_x_VEL.transpose();
    S.diagonal() += R_diag;
    Eigen::LLT<Eigen::Matrix3d> llt(S);
    if (llt.info() != Eigen::Success)
        return;
    const double chi2 = z_vel.dot(llt.solve(z_vel));
    if (!std::isfinite(chi2) || (vel_chi2_gate > 0.0 && chi2 > vel_chi2_gate))
        return;

    const double inflate = std::max(1.0, (2.0 + chi2) / 5.0);
    R_diag *= inflate;

    ekfom_data.z_VEL.resize(3, 1);
    ekfom_data.R_VEL.resize(3, 1);
    ekfom_data.h_x_VEL.resize(3, 30);

    ekfom_data.h_x_VEL = h_x_VEL;
    ekfom_data.z_VEL = z_vel;
    ekfom_data.R_VEL = R_diag;
    ekfom_data.valid = true;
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
