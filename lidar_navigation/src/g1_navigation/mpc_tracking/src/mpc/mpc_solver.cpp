// MPC_solver 的实现: 把 Eigen 稠密 QP 复制为 qpOASES 行主序数组并求解。
#include "mpc/mpc_solver.h"

MPC_solver::MPC_solver() {}

MPC_solver::~MPC_solver()
{
    // 缓冲区和求解器对象由 unique_ptr 释放，无需额外处理
}

// qpOASES::QProblem(1, 1) 只是占位对象，真实规模在 solve_mpc() 首次调用时按 QP 尺寸重建。
void MPC_solver::setup_solver(problem_setup_t problem_setup)
{
    mpcWindow = problem_setup.horizon;
    dt_ = problem_setup.dt;
    stateDim = problem_setup.stateDim;
    controlDim = problem_setup.controlDim;
    options.setToMPC();
    options.printLevel = qpOASES::PL_NONE;
    qp_problem = std::make_unique<qpOASES::QProblem>(1, 1);
    reset_solver();
}

// 每次 MPC 求解前由 MPC_interface::run() 调用，恢复迭代上限并清空上一次的控制量。
void MPC_solver::reset_solver()
{
    nWSR = 100;
    controlInput = Eigen::VectorXd::Zero(controlDim * mpcWindow);
}

// 求解流程: 校验规模并重置问题，必要时重建缓冲区，复制数据，冷启动求解，读取原始解。
// 变量只有控制量，没有变量边界 (init 的 lb、ub 传空指针)，限幅全部由约束行 lb_qpoases、
// ub_qpoases 表达。init() 的返回值不单独检查，以 getPrimalSolution() 的状态判定成败。
bool MPC_solver::solve_mpc(const Eigen::MatrixXd &Hessian_dense, const Eigen::VectorXd &gradient,
                           const Eigen::MatrixXd &linearMatrix, const Eigen::VectorXd &lowerBound,
                           const Eigen::VectorXd &upperBound)
{
    // 步骤 1: 确定 QP 规模并重置求解器，清除上一次的工作集
    constraint_size = linearMatrix.rows();
    variable_size = controlDim * mpcWindow;
    assert(variable_size > 0 && constraint_size > 0);

    qp_problem->reset();
    qp_problem->setOptions(options);

    // 首次求解、上一次失败或规模变化时，重新分配缓冲区并重建 QProblem
    if (!solved || last_variable_size != variable_size || last_constraint_size != constraint_size)
    {
        A_qpoases = std::make_unique<qpOASES::real_t[]>(constraint_size * variable_size);
        lb_qpoases = std::make_unique<qpOASES::real_t[]>(constraint_size);
        ub_qpoases = std::make_unique<qpOASES::real_t[]>(constraint_size);
        H_qpoases = std::make_unique<qpOASES::real_t[]>(variable_size * variable_size);
        g_qpoases = std::make_unique<qpOASES::real_t[]>(variable_size);
        solution_qpoases = std::make_unique<qpOASES::real_t[]>(variable_size);
        qp_problem = std::make_unique<qpOASES::QProblem>(variable_size, constraint_size);
        qp_problem->setOptions(options);
        last_variable_size = variable_size;
        last_constraint_size = constraint_size;
    }

    // 步骤 2: 复制数据。约束矩阵与 Hessian 按行主序展开，下标为 行 * 列数 + 列
    for (int i = 0; i < constraint_size; i++)
    {
        for (int j = 0; j < variable_size; j++)
        {
            A_qpoases[i * variable_size + j] = linearMatrix.coeff(i, j);
        }
        lb_qpoases[i] = lowerBound(i);
        ub_qpoases[i] = upperBound(i);
    }

    for (int i = 0; i < variable_size; i++)
    {
        for (int j = 0; j < variable_size; j++)
        {
            H_qpoases[i * variable_size + j] = Hessian_dense.coeff(i, j);
        }
        g_qpoases[i] = gradient(i);
    }

    // 步骤 3: 冷启动求解，nWSR 为工作集重算次数上限，求解后被改写为实际次数
    qp_problem->init(H_qpoases.get(), g_qpoases.get(), A_qpoases.get(), nullptr, nullptr,
                     lb_qpoases.get(), ub_qpoases.get(), nWSR);

    // 步骤 4: 读取原始解，getPrimalSolution 仅在问题已求解时返回 SUCCESSFUL_RETURN
    int solve_status = qp_problem->getPrimalSolution(solution_qpoases.get());

    if (solve_status != qpOASES::SUCCESSFUL_RETURN)
    {
        std::cout << "QP solver failed!" << std::endl;
        solved = false;
        return false;
    }
    else
    {
        solved = true;
        solve_time++;

        // 把原始解写入 controlInput，供 MPC_interface 前推状态
        for (int i = 0; i < controlDim * mpcWindow; i++)
        {
            controlInput(i) = solution_qpoases[i];
        }
        return true;
    }
}
