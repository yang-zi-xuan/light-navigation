// MPC 公共数据结构和辅助函数。
// 包含求解器的问题规模 problem_setup_t、每次求解的输入 update_data_t，以及约束对象
// EqualityConstraint 与 InequalityConstraint。约束对象和 block*/rows* 辅助函数
// 当前没有被 MPC 构造路径调用。
#ifndef MPC_UTILS_HPP
#define MPC_UTILS_HPP

#include <Eigen/Dense>
#include <eigen3/unsupported/Eigen/MatrixFunctions>
#include <map>
#include <vector>
#include <string>
#include <iostream>

// 以下两个宏当前没有代码引用
#define BIG_NUMBER 5e10
#define K_MAX_GAIT_SEGMENTS 36

using Eigen::Matrix;
using Eigen::MatrixXd;
using Eigen::Matrix3d;
using Eigen::Quaternionf;
using Eigen::Quaterniond;
using Eigen::VectorXd;
using Eigen::VectorXi;
using Eigen::Vector3d;

using Eigen::Dynamic;
using std::cout;
using std::endl;
using std::ofstream;

// 求解器的问题规模，由 MPC_interface::init() 通过 get_problem_setup() 生成
struct problem_setup_t
{
    float dt;                      // 参考步长 (s)
    int horizon;                   // 预测步数
    int stateDim;                  // 状态维度，当前为 6
    int controlDim;                // 控制维度，当前为 3
    Matrix<double, 6, 1> Q_weight; // 状态权重对角元
    Matrix<double, 3, 1> R_weight; // 控制权重对角元
};

// 每次求解的输入，由 get_update_data() 生成
struct update_data_t
{
    // 按步展开的参考状态，长度 6 * horizon，每步依次为 x, y, yaw, v_x, v_y, v_yaw
    VectorXd traj;
    // 初始状态，长度 6，顺序与 traj 中每步相同
    VectorXd init_state;
};

// 组装 problem_setup_t。调用方保证 Q_weight 长度为 6，R_weight 长度为 3。
problem_setup_t get_problem_setup(float dt, int horizon, int stateDim, int controlDim,
                                  Eigen::VectorXd Q_weight, Eigen::VectorXd R_weight);

// 组装 update_data_t。pos_ori 为 [x, y, yaw]，vel 为 [v_x, v_y, v_yaw]，均在 map 系；
// desired_state 为 horizon x 6 的参考矩阵，每行一步，按行优先展开为 traj。
update_data_t get_update_data(Vector3d &pos_ori, Vector3d &vel, MatrixXd desired_state);

// 约束类型与规模辅助函数，当前没有调用方

// 等式约束类型: 控制量、初始状态、动力学
enum class EqualityConstraintType
{
    CONTROL,
    INITIAL,
    DYNAMIC
};

// 不等式约束类型: CONTROL 与 GAIT
enum class InequalityConstraintType
{
    CONTROL,
    GAIT
};

// 返回约束类型对应的约束块数: 仅 CONTROL 类型的等式约束占 mpcWindow 块，其余为 0。
int blockEqualConstrain(int mpcWindow, EqualityConstraintType constrain_type);
// CONTROL 与 GAIT 类型的不等式约束各占 mpcWindow 块。
int blockInequalConstrain(int mpcWindow, InequalityConstraintType constrain_type);

// 约束总行数: 每块 unit_row 行乘块数。
int rowsEqualConstrain(int mpcWindow, int unit_row, EqualityConstraintType constrain_type);
// GAIT 类型固定返回 unit_row，其余类型为每块 unit_row 行乘块数。
int rowsInequalConstrain(int mpcWindow, int unit_row, InequalityConstraintType constrain_type);

// 等式约束 A z = b 的数据容器。mat_B() 返回的是右端项 b_。
class EqualityConstraint
{
  private:
    Eigen::MatrixXd A_;
    Eigen::MatrixXd b_;
    EqualityConstraintType constrain_type_;

  public:
    EqualityConstraint(Eigen::MatrixXd A, Eigen::MatrixXd b, EqualityConstraintType constrain_type);
    const Eigen::MatrixXd mat_A() const;
    const Eigen::MatrixXd mat_B() const;
    const EqualityConstraintType constrain_type() const;
};

// 不等式约束 lower <= A z <= upper 的数据容器。
class InequalityConstraint
{
  private:
    Eigen::MatrixXd A_;
    Eigen::MatrixXd lower_;
    Eigen::MatrixXd upper_;
    InequalityConstraintType constrain_type_;

  public:
    InequalityConstraint(Eigen::MatrixXd A, Eigen::MatrixXd lower, Eigen::MatrixXd upper,
                         InequalityConstraintType constrain_type);
    const Eigen::MatrixXd mat_A() const;
    const Eigen::MatrixXd mat_upper() const;
    const Eigen::MatrixXd mat_lower() const;
    const InequalityConstraintType constrain_type() const;
};

#endif // MPC_UTILS_HPP
