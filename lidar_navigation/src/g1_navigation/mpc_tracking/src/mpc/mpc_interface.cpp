// MPC_interface 的实现: 按预测网格构造 QP，求解后整理三条预测轨迹。
#include "mpc/mpc_interface.h"

using Eigen::Dynamic;

double clamp(double val, double minVal, double maxVal)
{
    return std::max(minVal, std::min(val, maxVal));
}

MPC_interface::MPC_interface()
{
    // 成员在 init() 中赋值
}

// 固定步长版本: 展开为 mpcWindow 个相同步长，以 dtMPC 作为代价缩放参考，关闭位置行的二阶项。
void MPC_interface::init(int mpcWindow, double dtMPC, const Eigen::VectorXd &Q_weight_param,
                         const Eigen::VectorXd &R_weight_param, double I_z, double m,
                         double max_force, double max_torque)
{
    std::vector<double> fixed_dt_sequence(mpcWindow, dtMPC);
    init(mpcWindow, fixed_dt_sequence, dtMPC, Q_weight_param, R_weight_param, I_z, m, max_force,
         max_torque, false);
}

// 变步长版本。依次完成: 记录预测网格和物理参数，建立对角代价矩阵 Q、R，
// 构造预测矩阵与约束，最后用参考步长初始化 qpOASES 求解器。
void MPC_interface::init(int mpcWindow, const std::vector<double> &dt_sequence, double dt_ref,
                         const Eigen::VectorXd &Q_weight_param,
                         const Eigen::VectorXd &R_weight_param, double I_z, double m,
                         double max_force, double max_torque, bool use_exact_discretization)
{
    this->mpcWindow = mpcWindow;
    this->dtMPC = dt_sequence.empty() ? 0.0f : static_cast<float>(dt_sequence.front());
    // dt_ref 无效 (不大于 1e-9) 时回退为首步步长，序列为空时取 0.05 s
    dt_ref_ = dt_ref > 1e-9 ? dt_ref : (dt_sequence.empty() ? 0.05 : dt_sequence.front());
    dt_sequence_ = dt_sequence;
    // 序列长度与预测步数不一致时，全部取参考步长
    if (static_cast<int>(dt_sequence_.size()) != mpcWindow)
    {
        dt_sequence_.assign(mpcWindow, dt_ref_);
    }

    stateDim = 6;
    controlDim = 3;

    Q_weight = Q_weight_param;
    R_weight = R_weight_param;

    // 由权重向量建立对角代价矩阵
    Q = Eigen::MatrixXd::Zero(stateDim, stateDim);
    R = Eigen::MatrixXd::Zero(controlDim, controlDim);
    for (int i = 0; i < stateDim; i++)
    {
        Q(i, i) = Q_weight[i];
    }
    for (int i = 0; i < controlDim; i++)
    {
        R(i, i) = R_weight[i];
    }

    I_z_ = I_z;
    m_ = m;
    max_force_ = max_force;
    max_torque_ = max_torque;
    use_exact_discretization_ = use_exact_discretization;

    buildPredictionMatrices();
    buildBaseConstraintMatrices();

    problem_setup_t setup_param =
        get_problem_setup(dt_ref_, mpcWindow, stateDim, controlDim, Q_weight, R_weight);
    mpc_solver_.setup_solver(setup_param);
}

// 单步状态转移矩阵: 单位阵加上位置对速度的耦合，即 x += v_x*dt, y += v_y*dt, yaw += v_yaw*dt。
Eigen::MatrixXd MPC_interface::discreteA(double dt) const
{
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(stateDim, stateDim);
    A(0, 3) = dt;
    A(1, 4) = dt;
    A(2, 5) = dt;
    return A;
}

// 单步输入矩阵: 力和力矩按 F = m*a 与 tau = I_z*alpha 换算为速度增量 dt/m 或 dt/I_z，
// 精确离散时位置行再加上匀加速位移 0.5*dt^2/m 或 0.5*dt^2/I_z。
Eigen::MatrixXd MPC_interface::discreteB(double dt) const
{
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(stateDim, controlDim);
    const double half_dt2 = 0.5 * dt * dt;
    if (use_exact_discretization_)
    {
        B(0, 0) = half_dt2 / m_;
        B(1, 1) = half_dt2 / m_;
        B(2, 2) = half_dt2 / I_z_;
    }
    B(3, 0) = dt / m_;
    B(4, 1) = dt / m_;
    B(5, 2) = dt / I_z_;
    return B;
}

// 构造批量预测形式 X = A_hat*x0 + B_hat*U 以及 QP 的 Hessian，初始化时只执行一次。
// 第 i 步状态 x_{i+1} = A_i*x_i + B_i*u_i，递推展开后:
//   A_hat 的第 i 个块行为 A_i*...*A_0，
//   B_hat 的块 (i, j) 为 A_i*...*A_{j+1}*B_j (j <= i)，上三角块为 0。
// 代码按行递推: 块 (i, j) = A_i * 块 (i-1, j)，对角块直接取 B_i。
void MPC_interface::buildPredictionMatrices()
{
    const int x_size = stateDim;
    const int u_size = controlDim;

    A_hat = Eigen::MatrixXd::Zero(x_size * mpcWindow, x_size);
    B_hat = Eigen::MatrixXd::Zero(x_size * mpcWindow, u_size * mpcWindow);
    C_hat = Eigen::MatrixXd::Zero(x_size * mpcWindow, 1);

    // 步骤 1: 逐步递推 A_hat 与 B_hat，每步使用该步自己的步长离散
    for (int i = 0; i < mpcWindow; ++i)
    {
        const Eigen::MatrixXd A_i = discreteA(dt_sequence_[i]);
        const Eigen::MatrixXd B_i = discreteB(dt_sequence_[i]);

        if (i == 0)
        {
            A_hat.block(0, 0, x_size, x_size) = A_i;
        }
        else
        {
            A_hat.block(i * x_size, 0, x_size, x_size).noalias() =
                A_i * A_hat.block((i - 1) * x_size, 0, x_size, x_size);

            for (int j = 0; j < i; ++j)
            {
                B_hat.block(i * x_size, j * u_size, x_size, u_size).noalias() =
                    A_i * B_hat.block((i - 1) * x_size, j * u_size, x_size, u_size);
            }
        }

        B_hat.block(i * x_size, i * u_size, x_size, u_size) = B_i;
    }

    Eigen::MatrixXd Q_hat = Eigen::MatrixXd::Zero(x_size * mpcWindow, x_size * mpcWindow);
    Eigen::MatrixXd R_hat = Eigen::MatrixXd::Zero(u_size * mpcWindow, u_size * mpcWindow);

    // 步骤 2: 堆叠块对角代价矩阵。变步长时各步权重乘 dt_i/dt_ref，使不同步长的代价按时间长度折算
    for (int i = 0; i < mpcWindow; ++i)
    {
        const double time_scale = dt_ref_ > 1e-9 ? dt_sequence_[i] / dt_ref_ : 1.0;
        Q_hat.block(i * x_size, i * x_size, x_size, x_size) = Q * time_scale;
        R_hat.block(i * u_size, i * u_size, u_size, u_size) = R * time_scale;
    }

    // 步骤 3: 代价 1/2 * [(X - xRef)^T Q_hat (X - xRef) + U^T R_hat U] 对 U 展开为
    // 1/2 U^T H U + g^T U。H 只依赖模型与权重，在此算好；g 随状态与参考变化，留到 run() 更新
    Hessian_dense.resize(u_size * mpcWindow, u_size * mpcWindow);
    Hessian_dense.noalias() = B_hat.transpose() * Q_hat * B_hat + R_hat;

    B_hat_T_Q_hat_.resize(u_size * mpcWindow, x_size * mpcWindow);
    B_hat_T_Q_hat_.noalias() = B_hat.transpose() * Q_hat;
}

// 构造对控制量逐项限幅的约束: lowerBound <= linearMatrix * U <= upperBound。
// linearMatrix 为单位阵，每步三行依次限制 F_x、F_y (±max_force) 和 tau_z (±max_torque)。
void MPC_interface::buildBaseConstraintMatrices()
{
    const int u_size = controlDim;
    const int rows_per_step = 3; // 每步 F_x、F_y、tau_z 各一行
    const int total_rows = rows_per_step * mpcWindow;

    linearMatrix = Eigen::MatrixXd::Zero(total_rows, u_size * mpcWindow);
    lowerBound = Eigen::VectorXd::Zero(total_rows);
    upperBound = Eigen::VectorXd::Zero(total_rows);

    for (int k = 0; k < mpcWindow; ++k)
    {
        const int row = rows_per_step * k;
        const int col = u_size * k;
        linearMatrix(row, col) = 1.0;
        linearMatrix(row + 1, col + 1) = 1.0;
        linearMatrix(row + 2, col + 2) = 1.0;

        lowerBound(row) = -max_force_;
        lowerBound(row + 1) = -max_force_;
        lowerBound(row + 2) = -max_torque_;
        upperBound(row) = max_force_;
        upperBound(row + 1) = max_force_;
        upperBound(row + 2) = max_torque_;
    }
}

// 单次求解流程: 取初始状态与参考，更新梯度，调用 qpOASES 求解，
// 再由最优控制量前推出状态序列并拆分为位置、速度、控制三条轨迹。
void MPC_interface::run(update_data_t &update_data)
{
    auto start = std::chrono::high_resolution_clock::now();

    mpc_solver_.reset_solver();

    // 步骤 1: 读取当前状态 (6 x 1) 与按步展开的参考状态 (6N x 1)
    x0 = Eigen::MatrixXd::Zero(stateDim, 1);
    x0 = update_data.init_state;

    xRef = Eigen::MatrixXd::Zero(stateDim * mpcWindow, 1);
    xRef = update_data.traj;

    // 步骤 2: 更新梯度 g = B_hat^T * Q_hat * (A_hat * x0 + C_hat - xRef)，
    // 括号内是无控制输入时的预测状态与参考之差
    gradient.resize(controlDim * mpcWindow);
    Eigen::MatrixXd temp_vec = A_hat * x0 + C_hat - xRef;
    gradient.noalias() = B_hat_T_Q_hat_ * temp_vec;

#ifdef K_PRINT_EVERYTHING
    printf("-----------------\n");
    printf("   PROBLEM DATA  \n");
    printf("-----------------\n");
    std::cout << "linearMatrix: rows: " << linearMatrix.rows() << " cols: " << linearMatrix.cols()
              << std::endl;
    std::cout << "lowerBound: rows: " << lowerBound.rows() << " cols: " << lowerBound.cols()
              << std::endl;
    std::cout << "upperBound: rows: " << upperBound.rows() << " cols: " << upperBound.cols()
              << std::endl;

    std::cout << "x0:\n" << x0 << std::endl;
    std::cout << "xRef:\n" << xRef << std::endl;
    std::cout << "lowerBound:\n" << lowerBound << std::endl;
    std::cout << "upperBound:\n" << upperBound << std::endl;
    std::cout << "linearMatrix:\n" << linearMatrix << std::endl;
#endif

    // 步骤 3: 求解 QP，得到堆叠控制量 U
    bool solve_success =
        mpc_solver_.solve_mpc(Hessian_dense, gradient, linearMatrix, lowerBound, upperBound);

    if (solve_success)
    {
        const Eigen::VectorXd &controlInput = mpc_solver_.get_controlInput();

        // 用最优控制量前推出 N 步状态
        Eigen::VectorXd state_sequence = A_hat * x0 + B_hat * controlInput + C_hat;

        // 把堆叠状态重排为 6 x (N+1) 矩阵，第 0 列为初始状态
        stateTrajectory = Eigen::MatrixXd::Zero(stateDim, mpcWindow + 1);
        stateTrajectory.col(0) = x0;
        for (int i = 0; i < mpcWindow; i++)
        {
            stateTrajectory.col(i + 1) = state_sequence.segment(i * stateDim, stateDim);
        }

        // 前 3 行为 x、y、yaw，后 3 行为 v_x、v_y、v_yaw
        positionTrajectory = stateTrajectory.block(0, 0, 3, mpcWindow + 1);
        velocityTrajectory = stateTrajectory.block(3, 0, 3, mpcWindow + 1);

        // 控制轨迹为 3 x (N+1)，第 i+1 列是第 i 步控制量 (map 系的 F_x、F_y、tau_z)，
        // 第 0 列补零，使列号与状态轨迹对齐
        controlTrajectory = Eigen::MatrixXd::Zero(controlDim, mpcWindow + 1);
        for (int i = 0; i < mpcWindow; i++)
        {
            controlTrajectory.col(i + 1) = controlInput.segment(i * controlDim, controlDim);
        }
        controlTrajectory.col(0).setZero();
    }
    else
    {
        // 求解失败: 三条轨迹清零，尺寸保持上一次成功时的大小，首次即失败时仍为空矩阵
        positionTrajectory.setZero();
        velocityTrajectory.setZero();
        controlTrajectory.setZero();
    }

    // 耗时单位 ms，包含梯度更新、QP 求解和轨迹整理
    auto end = std::chrono::high_resolution_clock::now();
    computationTime =
        std::chrono::duration_cast<std::chrono::microseconds>(end - start).count() / 1000.0;
}

// 以下四个约束构造函数没有调用方，run() 与 init() 使用的是 buildBaseConstraintMatrices()。

// 前向欧拉离散的单步动力学等式约束，A、B 为连续时间矩阵，A_d = I + A*dt，B_d = B*dt。
// 返回的约束矩阵为 [A_d, B_d]，右端项为 0。
EqualityConstraint MPC_interface::setDiscreteTimeDynamics(Eigen::MatrixXd &A, Eigen::MatrixXd &B,
                                                          float dt)
{
    EqualityConstraintType constraint_type = EqualityConstraintType::DYNAMIC;

    Eigen::MatrixXd A_d = (Eigen::MatrixXd::Identity(stateDim, stateDim) + A * dt);
    Eigen::MatrixXd B_d = B * dt;

    // 只返回单步的 stateDim 行约束，作用于拼接变量 [x_k; u_k]
    Eigen::MatrixXd state_equation_A(stateDim, stateDim + controlDim);
    Eigen::MatrixXd state_equation_b = Eigen::MatrixXd::Zero(stateDim, 1);
    state_equation_A << A_d, B_d;

    return EqualityConstraint(state_equation_A, state_equation_b, constraint_type);
}

// 初始状态等式约束: 状态块系数取 0，控制块系数取 B_d，右端项为 -A_d * x0。
EqualityConstraint MPC_interface::setInitialState(Eigen::MatrixXd &x0, Eigen::MatrixXd &A,
                                                  Eigen::MatrixXd &B, float dt)
{
    EqualityConstraintType constraint_type = EqualityConstraintType::INITIAL;

    assert(A.rows() == stateDim && A.cols() == stateDim);
    assert(B.rows() == stateDim && B.cols() == controlDim);

    Eigen::MatrixXd A_d = (Eigen::MatrixXd::Identity(stateDim, stateDim) + A * dt);
    Eigen::MatrixXd B_d = B * dt;

    Eigen::MatrixXd Zero = Eigen::MatrixXd::Zero(stateDim, stateDim);
    Eigen::MatrixXd state_equation_A(stateDim, stateDim + controlDim);
    state_equation_A << Zero, B_d;

    Eigen::MatrixXd g_d = Eigen::MatrixXd::Zero(stateDim, 1);
    Eigen::MatrixXd state_equation_b = g_d - A_d * x0;

    return EqualityConstraint(state_equation_A, state_equation_b, constraint_type);
}

// F_x、F_y 的幅值约束 |F| <= max_force，系数矩阵作用于拼接变量 [x_k; u_k] 的控制部分。
InequalityConstraint MPC_interface::maxForce(float max_force)
{
    InequalityConstraintType constraint_type = InequalityConstraintType::CONTROL;

    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(2, stateDim + controlDim);
    A.block<1, 3>(0, stateDim) << 1.0, 0, 0;
    A.block<1, 3>(1, stateDim) << 0, 1.0, 0;

    Eigen::MatrixXd l(2, 1);
    Eigen::MatrixXd u(2, 1);
    l << -max_force, -max_force;
    u << max_force, max_force;

    return InequalityConstraint(A, l, u, constraint_type);
}

// tau_z 的幅值约束 |tau_z| <= max_moment。
InequalityConstraint MPC_interface::maxMoment(float max_moment)
{
    InequalityConstraintType constraint_type = InequalityConstraintType::CONTROL;

    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(1, stateDim + controlDim);
    A.block<1, 3>(0, stateDim) << 0, 0, 1.0;

    Eigen::MatrixXd l(1, 1);
    Eigen::MatrixXd u(1, 1);
    l << -max_moment;
    u << max_moment;

    return InequalityConstraint(A, l, u, constraint_type);
}
