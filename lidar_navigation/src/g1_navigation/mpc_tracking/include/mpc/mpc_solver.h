// qpOASES 求解器封装。
// MPC_solver 接收 MPC_interface 构造好的稠密 QP:
//   min 1/2 U^T H U + g^T U,  lowerBound <= A U <= upperBound
// 转成 qpOASES 的行主序数组并求解，输出堆叠的最优控制量。
#pragma once

// 取消注释后，MPC_interface::run() 会打印 QP 的维度、初始状态、参考和约束
// #define K_PRINT_EVERYTHING

#include <cmath>
#include <iostream>
#include <fstream>
#include <sys/time.h>
#include <stdio.h>
#include <memory>

#include <eigen3/Eigen/Dense>
#include <eigen3/unsupported/Eigen/MatrixFunctions>

#include "mpc_utils.hpp"
#include "qpOASES.hpp"

using Eigen::Matrix;
using Eigen::MatrixXd;
using Eigen::Quaternionf;
using Eigen::Quaterniond;

using Eigen::Dynamic;
using std::cout;
using std::endl;
using std::ofstream;

/**
 * 对 qpOASES::QProblem 的封装，每次求解重置问题后冷启动，不做热启动。
 * 持有求解缓冲区，不可拷贝。
 */
class MPC_solver
{
  private:
    // 禁止拷贝构造和拷贝赋值，缓冲区与求解器对象由本实例独占
    MPC_solver(const MPC_solver &) = delete;
    MPC_solver &operator=(const MPC_solver &) = delete;

    // qpOASES 选项与问题对象
    qpOASES::Options options;
    std::unique_ptr<qpOASES::QProblem> qp_problem = nullptr;

    // 求解状态: solved 为上一次求解是否成功，solve_time 为成功求解的累计次数
    bool solved = false;
    int solve_time = 0;

    // MPC 规模: 预测步数、状态维度、控制维度，dt_ 为 setup_solver() 传入的参考步长 (s)
    int mpcWindow;
    int stateDim, controlDim;
    double dt_;

    // 当前与上一次求解的 QP 规模，规模变化时重新分配缓冲区
    int variable_size = 0;
    int constraint_size = 0;
    int last_variable_size = 0;
    int last_constraint_size = 0;

    // qpOASES 的最大工作集重算次数，reset_solver() 恢复为 100，init() 返回时被改写为实际用量
    qpOASES::int_t nWSR;

    // 传给 qpOASES 的行主序数组: Hessian、梯度、约束矩阵、约束下界、约束上界、原始解
    std::unique_ptr<qpOASES::real_t[]> H_qpoases;
    std::unique_ptr<qpOASES::real_t[]> g_qpoases;
    std::unique_ptr<qpOASES::real_t[]> A_qpoases;
    std::unique_ptr<qpOASES::real_t[]> lb_qpoases;
    std::unique_ptr<qpOASES::real_t[]> ub_qpoases;
    std::unique_ptr<qpOASES::real_t[]> solution_qpoases;

    // 最近一次求解得到的堆叠控制量，长度 controlDim * mpcWindow
    Eigen::VectorXd controlInput;

  public:
    // 构造，不分配求解器，使用前必须调用 setup_solver()。
    MPC_solver();
    // 析构，缓冲区由 unique_ptr 释放。
    ~MPC_solver();
    // 按 problem_setup 记录问题规模，设置 qpOASES 的 MPC 预设选项 (不打印)，并重置求解器。
    void setup_solver(problem_setup_t problem_setup);
    // 恢复 nWSR 为 100，并把控制量清零。
    void reset_solver();

    // 求解一次 QP，不构造模型。Hessian_dense 为 (n x n)，gradient 为 n，linearMatrix 为 (m x n)，
    // lowerBound 与 upperBound 为 m，n = controlDim * mpcWindow。
    // 成功时更新 controlInput 并返回 true，失败时打印提示并返回 false，下次调用重新分配缓冲区。
    bool solve_mpc(const Eigen::MatrixXd &Hessian_dense, const Eigen::VectorXd &gradient,
                   const Eigen::MatrixXd &linearMatrix, const Eigen::VectorXd &lowerBound,
                   const Eigen::VectorXd &upperBound);

    // 最近一次求解的堆叠控制量 [F_x, F_y, tau_z] 按步依次排列，供 MPC_interface 取用。
    const Eigen::VectorXd &get_controlInput() const
    {
        return controlInput;
    }
};