// MPC 问题建模层。
// 状态 x = [x, y, yaw, v_x, v_y, v_yaw]，控制量 u = [F_x, F_y, tau_z]，均在 map 坐标系。
// MPC_interface 按预测网格构造预测矩阵、Hessian 和约束，每次 run() 根据当前状态与参考轨迹
// 更新梯度，交给 MPC_solver (qpOASES) 求解，并整理出位置、速度、控制三条预测轨迹。
#pragma once

// 调试宏，当前没有代码引用
// #define GVMPC_LOCOMOTION_DEBUG

//
#include <stdlib.h>
#include <stdio.h>
#include <iostream>
#include <chrono>
#include <math.h>
#include "vector"

#include <Eigen/Dense>

#include "mpc_solver.h"
#include <fstream>

using Eigen::Array4f;
using Eigen::Array4i;
using Eigen::Array4d;
using Eigen::Array2d;
using Eigen::Array2i;
using Eigen::Array2f;

using Eigen::VectorXd;

using namespace std;

// 将 val 限制在 [minVal, maxVal] 内。mpc_tracking 包内没有其他调用方。
double clamp(double val, double minVal, double maxVal);

/**
 * 线性 MPC 的建模与求解入口。
 * 预测模型按每步步长逐步离散: x_{k+1} = A_k x_k + B_k u_k，代价为各步状态误差与控制量的
 * 加权平方和，约束为每步 F_x、F_y、tau_z 的幅值上下界。
 */
class MPC_interface
{
  public:
    // 默认构造，不分配矩阵，使用前必须调用 init()。
    MPC_interface();

    // 固定步长初始化: 预测 mpcWindow 步，每步 dtMPC (s)，B 矩阵位置行不含 0.5*dt^2/m 项。
    // Q_weight_param 长度 6，R_weight_param 长度 3，I_z 单位 kg*m^2，m 单位 kg，
    // max_force 单位 N，max_torque 单位 N*m。
    void init(int mpcWindow, double dtMPC, const Eigen::VectorXd &Q_weight_param,
              const Eigen::VectorXd &R_weight_param, double I_z, double m, double max_force,
              double max_torque);
    // 变步长初始化: dt_sequence 给出每步步长 (s)，长度不等于 mpcWindow 时全部取 dt_ref。
    // dt_ref 是代价缩放参考步长，第 i 步的 Q、R 乘 dt_sequence[i] / dt_ref。
    // use_exact_discretization 为 true 时 B 矩阵位置行含 0.5*dt^2/m 项。
    // 返回后预测矩阵、Hessian 和约束已构造完成，MPC_solver 已完成初始化。
    void init(int mpcWindow, const std::vector<double> &dt_sequence, double dt_ref,
              const Eigen::VectorXd &Q_weight_param, const Eigen::VectorXd &R_weight_param,
              double I_z, double m, double max_force, double max_torque,
              bool use_exact_discretization = true);

    // 求解一次 MPC。update_data.init_state 为当前状态 (长度 6)，update_data.traj 为按步展开的
    // 参考状态 (长度 6 * mpcWindow)。成功时更新三条预测轨迹，求解失败时三条轨迹清零且尺寸不变。
    void run(update_data_t &update_data);
    // 最近一次 run() 的耗时，单位 ms。
    double getComputationTime() const
    {
        return computationTime;
    }
    // 预测位姿轨迹，3 x (mpcWindow + 1)，三行依次为 x、y、yaw，第 0 列为初始状态。
    Eigen::MatrixXd get_position_trajectory() const
    {
        return positionTrajectory;
    }
    // 预测速度轨迹，3 x (mpcWindow + 1)，三行依次为 v_x、v_y、v_yaw，第 0 列为初始状态。
    Eigen::MatrixXd get_velocity_trajectory() const
    {
        return velocityTrajectory;
    }
    // 预测控制轨迹，3 x (mpcWindow + 1)，三行依次为 F_x、F_y、tau_z (map 系)。
    // 第 0 列恒为 0，第 i + 1 列是第 i 步施加的控制量，与位姿轨迹第 i + 1 列对应。
    Eigen::MatrixXd get_control_trajectory() const
    {
        return controlTrajectory;
    }

  private:
    // 底层 QP 求解器
    MPC_solver mpc_solver_;
    // 状态维度 (6)、控制维度 (3) 和预测步数
    int stateDim;
    int controlDim;
    int mpcWindow;
    // 预测网格: dtMPC 为第一步步长，dt_ref_ 为代价缩放参考步长，dt_sequence_ 为逐步步长 (s)
    float dtMPC;
    double dt_ref_;
    std::vector<double> dt_sequence_;
    bool use_exact_discretization_{false};
    // 物理参数: 绕 z 轴转动惯量 (kg*m^2)、质量 (kg)、力上限 (N)、力矩上限 (N*m)
    double I_z_, m_, max_force_, max_torque_;
    // 位姿与速度缓存，run() 当前没有使用
    Vector3d pos_ori;
    Vector3d vel;

    // 权重向量: Q_weight 长度 6，R_weight 长度 3
    Eigen::VectorXd Q_weight;
    Eigen::VectorXd R_weight;

    // 最近一次 run() 的耗时 (ms)
    double computationTime;

    // 单步代价矩阵，对角阵，对角元为对应权重，Q 为 6 x 6，R 为 3 x 3
    Eigen::MatrixXd Q;
    Eigen::MatrixXd R;

    // 当前初始状态 (6 x 1) 和按步展开的参考状态 (6 * mpcWindow x 1)
    Eigen::MatrixXd x0;
    Eigen::MatrixXd xRef;

    // 预测矩阵: 堆叠状态 X = A_hat * x0 + B_hat * U + C_hat，X 长 6 * mpcWindow，
    // U 为堆叠控制量，长 3 * mpcWindow，C_hat 恒为 0。
    Eigen::MatrixXd A_hat;
    Eigen::MatrixXd B_hat;
    Eigen::MatrixXd C_hat;
    Eigen::MatrixXd B_hat_T_Q_hat_; // 预先算好的 B_hat^T * Q_hat，每次 run() 用它生成梯度
    Eigen::MatrixXd Hessian_dense;  // B_hat^T * Q_hat * B_hat + R_hat，初始化后不再变化
    Eigen::VectorXd gradient; // B_hat^T * Q_hat * (A_hat * x0 + C_hat - xRef)，每次 run() 更新

    // QP 约束: lowerBound <= linearMatrix * U <= upperBound，linearMatrix 为单位阵，
    // 即对每一步的 F_x、F_y、tau_z 逐项限幅。
    Eigen::MatrixXd linearMatrix;
    Eigen::VectorXd lowerBound;
    Eigen::VectorXd upperBound;

    // 预测结果: stateTrajectory 为 6 x (mpcWindow + 1)，position、velocity 取其前 3 行与后 3 行
    Eigen::MatrixXd stateTrajectory;
    Eigen::MatrixXd positionTrajectory;
    Eigen::MatrixXd velocityTrajectory;
    Eigen::MatrixXd controlTrajectory; // 控制量 [F_x, F_y, tau_z]，map 系

    // 构造 A_hat、B_hat、C_hat、Hessian_dense 和 B_hat_T_Q_hat_
    void buildPredictionMatrices();
    // 构造 linearMatrix 与逐步的力、力矩上下界
    void buildBaseConstraintMatrices();
    // 步长 dt 对应的单步状态转移矩阵 A (6 x 6)：x、y、yaw 分别累加 v_x、v_y、v_yaw 乘 dt
    Eigen::MatrixXd discreteA(double dt) const;
    // 步长 dt 对应的单步输入矩阵 B (6 x 3)：速度行为 dt / m 或 dt / I_z，
    // use_exact_discretization_ 为 true 时位置行另含 0.5 * dt^2 / m 或 0.5 * dt^2 / I_z
    Eigen::MatrixXd discreteB(double dt) const;
    // 以下四个函数构造单步等式与不等式约束，mpc_tracking 包内没有调用方。
    EqualityConstraint setDiscreteTimeDynamics(Eigen::MatrixXd &A, Eigen::MatrixXd &B, float dt);
    EqualityConstraint setInitialState(Eigen::MatrixXd &x0, Eigen::MatrixXd &A, Eigen::MatrixXd &B,
                                       float dt);
    InequalityConstraint maxForce(float max_force);
    InequalityConstraint maxMoment(float max_moment);
};
