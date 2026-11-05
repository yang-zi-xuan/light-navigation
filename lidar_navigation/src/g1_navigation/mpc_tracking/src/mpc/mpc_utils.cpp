// mpc_utils.hpp 中数据结构与辅助函数的实现。
#include "mpc/mpc_utils.hpp"

// 把规模与权重逐项写入 problem_setup_t，不做数值检查。
problem_setup_t get_problem_setup(float dt, int horizon, int stateDim, int controlDim,
                                  Eigen::VectorXd Q_weight, Eigen::VectorXd R_weight)
{
    problem_setup_t setup;
    setup.dt = dt;
    setup.horizon = horizon;
    setup.stateDim = stateDim;
    setup.controlDim = controlDim;
    setup.Q_weight = Q_weight;
    setup.R_weight = R_weight;
    return setup;
}

// 初始状态按 [pos_ori; vel] 拼成 6 维向量；参考矩阵按行优先展开，
// 使每一步的 6 个状态值在 traj 中连续排列，与预测矩阵的堆叠顺序一致。
update_data_t get_update_data(Vector3d &pos_ori, Vector3d &vel, MatrixXd desired_state)
{
    update_data_t update_data;
    update_data.init_state.resize(6);
    for (int i = 0; i < 3; i++)
    {
        update_data.init_state[i] = pos_ori[i];
        update_data.init_state[i + 3] = vel[i];
    }
    int desired_state_col = desired_state.cols();
    int desired_state_row = desired_state.rows();
    update_data.traj.resize(desired_state_col * desired_state_row);

    int idx = 0;
    for (int i = 0; i < desired_state_row; i++)
    {
        for (int j = 0; j < desired_state_col; j++)
        {
            update_data.traj(idx++) = desired_state(i, j);
        }
    }
    return update_data;
}

// 以下约束相关函数和类当前没有调用方。

int blockEqualConstrain(int mpcWindow, const EqualityConstraintType constrain_type)
{
    if (constrain_type == EqualityConstraintType::CONTROL)
        return mpcWindow;
    else
        return 0;
}

int blockInequalConstrain(int mpcWindow, const InequalityConstraintType constrain_type)
{
    if (constrain_type == InequalityConstraintType::CONTROL)
        return mpcWindow;
    else if (constrain_type == InequalityConstraintType::GAIT)
        return mpcWindow;
    else
        return 0;
}

int rowsEqualConstrain(int mpcWindow, int unit_row, const EqualityConstraintType constrain_type)
{
    return unit_row * blockEqualConstrain(mpcWindow, constrain_type);
}

int rowsInequalConstrain(int mpcWindow, int unit_row, const InequalityConstraintType constrain_type)
{
    if (constrain_type == InequalityConstraintType::GAIT)
        return unit_row;
    else
        return unit_row * blockInequalConstrain(mpcWindow, constrain_type);
}

EqualityConstraint::EqualityConstraint(const Eigen::MatrixXd A, const Eigen::MatrixXd b,
                                       const EqualityConstraintType constrain_type)
    : A_(A), b_(b), constrain_type_(constrain_type)
{
}

const Eigen::MatrixXd EqualityConstraint::mat_A() const
{
    return A_;
}
const Eigen::MatrixXd EqualityConstraint::mat_B() const
{
    return b_;
}
const EqualityConstraintType EqualityConstraint::constrain_type() const
{
    return constrain_type_;
}

InequalityConstraint::InequalityConstraint(const Eigen::MatrixXd A, const Eigen::MatrixXd lower,
                                           const Eigen::MatrixXd upper,
                                           const InequalityConstraintType constrain_type)
    : A_(A), lower_(lower), upper_(upper), constrain_type_(constrain_type)
{
}

const Eigen::MatrixXd InequalityConstraint::mat_A() const
{
    return A_;
}
const Eigen::MatrixXd InequalityConstraint::mat_upper() const
{
    return upper_;
}
const Eigen::MatrixXd InequalityConstraint::mat_lower() const
{
    return lower_;
}
const InequalityConstraintType InequalityConstraint::constrain_type() const
{
    return constrain_type_;
}
