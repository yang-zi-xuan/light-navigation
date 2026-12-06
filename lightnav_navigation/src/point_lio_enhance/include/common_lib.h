// common_lib.h: point_lio_enhance 各源文件共用的定义。
// 内容包括 ESEKF 状态流形 state_output 与输入 input_ikfom，点云与 Eigen 类型别名，
// 一次 LIO 处理所用的数据组 MeasureGroup，最近邻平面拟合工具，以及 ROS 时间与秒的换算。
#ifndef COMMON_LIB_H
#define COMMON_LIB_H

#include "utils/so3_math.h"
#include <Eigen/Eigen>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <utils/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp>
#include <array>
#include <queue>
#include <memory>

using namespace std;
using namespace Eigen;

// IKFoM/MTK 流形类型别名。state_output 只使用 vect3 与 SO3，S2、vect1、vect2 沿用
// 上游写法，当前状态定义没有引用。
typedef MTK::vect<3, double> vect3;
typedef MTK::SO3<double> SO3;
typedef MTK::S2<double, 98090, 10000, 1> S2;
typedef MTK::vect<1, double> vect1;
typedef MTK::vect<2, double> vect2;

// ESEKF 名义状态，对应 30 维误差状态，每个分量 3 维。误差状态下标顺序：
// pos 0，rot 3，offset_R_V_to_I 6，offset_t_V_to_I 9，vel 12，omg 15，acc 18，
// gravity 21，bg 24，ba 27。Estimator.cpp 中的雅可比与噪声矩阵按此下标排列。
// - pos, rot: IMU(livox_frame)在 world_frame 下的位姿，p_world = rot * p_imu + pos，pos 单位 m。
// - vel: 世界系线速度，m/s。omg: IMU 体坐标系角速度，rad/s。acc: 世界系加速度，m/s^2。
// - gravity: 世界系重力向量，m/s^2。bg: 陀螺零偏，rad/s。ba: 加速度计零偏，m/s^2。
// - offset_R_V_to_I, offset_t_V_to_I: base_link 在 IMU 系下的外参，
//   满足 p_imu = R * p_base + t，t 单位 m。由 main 根据外参参数写入，仅轮速约束使用。
MTK_BUILD_MANIFOLD(state_output, ((vect3, pos))((SO3, rot))((SO3, offset_R_V_to_I))(
                                     (vect3, offset_t_V_to_I))((vect3, vel))((vect3, omg))(
                                     (vect3, acc))((vect3, gravity))((vect3, bg))((vect3, ba)));

// IMU 输入量。本版本把 IMU 作为观测量更新状态，过程模型 get_f_output 不读取该输入，
// predict 调用传入的 input_in 只是占位。
MTK_BUILD_MANIFOLD(input_ikfom, ((vect3, acc))((vect3, gyro)));

// 全局 ESEKF 滤波器，定义在 Estimator.cpp，由 laserMapping.cpp 的 main 注册各模型函数。
extern esekfom::esekf<state_output, 30, input_ikfom> kf_output;

// 以下宏大多沿用 FAST-LIO 与 Point-LIO，当前源码只有 NUM_MATCH_POINTS 被引用，
// 它是平面拟合所需近邻点数，与 OctVoxMap 的 KNNHeap<5, Point> 保持一致。
#define PBWIDTH 30
#define PBSTR "||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||"

#define PI_M (3.14159265358)
#define DIM_STATE (24)  // Dimension of states (Let Dim(SO(3)) = 3)
#define DIM_PROC_N (12) // Dimension of process noise (Let Dim(SO(3)) = 3)
#define CUBE_LEN (6.0)
#define LIDAR_SP_LEN (2)
#define INIT_COV (0.0001)
#define NUM_MATCH_POINTS (5)
#define MAX_MEAS_DIM (10000)

// 把 std::vector 或数组前 3、6、9 个元素展开为 Eigen 逗号初始化的参数列表。
#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define VEC_FROM_ARRAY_SIX(v) v[0], v[1], v[2], v[3], v[4], v[5]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]
#define CONSTRAIN(v, min, max) ((v > min) ? ((v < max) ? v : max) : min)
#define ARRAY_FROM_EIGEN(mat) mat.data(), mat.data() + mat.rows() * mat.cols()
#define STD_VEC_FROM_EIGEN(mat)                                                                    \
    vector<decltype(mat)::Scalar>(mat.data(), mat.data() + mat.rows() * mat.cols())
// 拼出调试文件路径 ROOT_DIR/Log/<name>，ROOT_DIR 为 CMake 注入的包源码目录。
#define DEBUG_FILE_DIR(name) (string(string(ROOT_DIR) + "Log/" + name))

// 点云类型。PointXYZINormal 的 curvature 字段在本包中存放点相对帧起始时刻的偏移时间，
// 单位 ms，normal_x/y/z 未使用。
typedef pcl::PointXYZINormal PointType;
typedef pcl::PointXYZRGB PointTypeRGB;
typedef pcl::PointCloud<PointType> PointCloudXYZI;
typedef pcl::PointCloud<PointTypeRGB> PointCloudXYZRGB;
typedef vector<PointType, Eigen::aligned_allocator<PointType>> PointVector;
typedef Vector3d V3D;
typedef Matrix3d M3D;
typedef Quaterniond Q4D;
typedef Vector3f V3F;
typedef Matrix3f M3F;

// Eigen 固定尺寸矩阵与向量的简写，MD/VD 为 double，MF/VF 为 float。
#define MD(a, b) Matrix<double, (a), (b)>
#define VD(a) Matrix<double, (a), 1>
#define MF(a, b) Matrix<float, (a), (b)>
#define VF(a) Matrix<float, (a), 1>

const M3D Eye3d(M3D::Identity());
const M3F Eye3f(M3F::Identity());
const V3D Zero3d(0, 0, 0);
const V3F Zero3f(0, 0, 0);

// 一次 LIO 处理所用的数据组：一帧激光点云，以及时间上落在该帧内的 IMU 与轮速计样本。
// 由 sync_packages 在 executor 线程中组装，再整体拷贝给 LIO 线程。
struct MeasureGroup
{
    MeasureGroup()
    {
        this->lidar_update = false;
        lidar_beg_time = 0.0;
        lidar_last_time = 0.0;
        this->lidar.reset(new PointCloudXYZI());
        this->imu.clear();
        this->vel.clear();
        this->vel_var.clear();
    };
    void clear()
    {
        this->lidar_update = false;
        lidar_beg_time = 0.0;
        lidar_last_time = 0.0;
        this->lidar.reset(new PointCloudXYZI());
        this->imu.clear();
        this->vel.clear();
        this->vel_var.clear();
    }
    bool lidar_update;  // true 表示 lidar 已取出一帧待处理
    double lidar_beg_time;  // 帧起始时刻，ROS 时间，单位 s
    double lidar_last_time;  // 帧内最后一个点的时刻，单位 s
    PointCloudXYZI::Ptr lidar;  // 雷达系点云，已按 curvature(ms)升序
    deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu;  // 帧内 IMU 样本，时间升序
    deque<geometry_msgs::msg::TwistStamped::ConstSharedPtr> vel;
    deque<V3D> vel_var;  // 帧内轮速计样本
};

// 两点欧氏距离的平方，未开方。当前源码没有调用。
template <typename T> T calc_dist(PointType p1, PointType p2)
{
    T d = (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) +
          (p1.z - p2.z) * (p1.z - p2.z);
    return d;
}

template <typename T> T calc_dist(Eigen::Vector3d p1, PointType p2)
{
    T d = (p1(0) - p2.x) * (p1(0) - p2.x) + (p1(1) - p2.y) * (p1(1) - p2.y) +
          (p1(2) - p2.z) * (p1(2) - p2.z);
    return d;
}

// 按点的时间偏移把已排序点云切成若干组，返回每组的点数，各组点数之和等于点数。
// 每组从其第一个点起算，当下一个点的 curvature(ms)比组内第一个点晚 1 ms 以上时，
// 下一个点开始新一组。LIO 主循环对每一组做一次状态更新。模板参数 T 未使用。
template <typename T>
std::vector<int> time_compressing(const PointCloudXYZI::Ptr &point_cloud,
                                  double segment_duration = 1.0)
{
    int points_size = point_cloud->points.size();
    int j = 0;
    std::vector<int> time_seq;
    time_seq.clear();

    if (points_size < 1)
    {
        return time_seq;
    }

    if (!(segment_duration > 0.0))
    {
        segment_duration = 1.0; // in ms
    }
    double time_start = point_cloud->points[0].curvature;

    for (int i = 0; i < points_size - 1; i++)
    {
        j++;
        if (point_cloud->points[i + 1].curvature - time_start > segment_duration)
        {
            time_seq.emplace_back(j);
            j = 0;
            time_start = point_cloud->points[i + 1].curvature;
        }
    }
    time_seq.emplace_back(j + 1);
    return time_seq;
}

/* 平面方程 Ax + By + Cz + D = 0，两边除以 D 得 A/D*x + B/D*y + C/D*z = -1。
   对 point_num 个点求最小二乘解 A0*x0 = b0，其中 A0 的第 i 行为 [x_i, y_i, z_i]，
   x0 = [A/D, B/D, C/D]^T，b0 = [-1, ..., -1]^T。normvec 为归一化后的 x0。 */
// 用 QR 分解求最小二乘平面法向量，任一点的平面方程残差超过 threshold 时返回 false，
// 成功时 normvec 为单位法向量。当前源码没有调用，Estimator 使用 esti_plane。
template <typename T>
bool esti_normvector(Matrix<T, 3, 1> &normvec, const PointVector &point, const T &threshold,
                     const int &point_num)
{
    MatrixXf A(point_num, 3);
    MatrixXf b(point_num, 1);
    b.setOnes();
    b *= -1.0f;

    for (int j = 0; j < point_num; j++)
    {
        A(j, 0) = point[j].x;
        A(j, 1) = point[j].y;
        A(j, 2) = point[j].z;
    }
    normvec = A.colPivHouseholderQr().solve(b);

    for (int j = 0; j < point_num; j++)
    {
        if (fabs(normvec(0) * point[j].x + normvec(1) * point[j].y + normvec(2) * point[j].z +
                 1.0f) > threshold)
        {
            return false;
        }
    }

    normvec.normalize();
    return true;
}

// 对近邻点做 PCA 平面拟合。取点集协方差最小特征值对应的特征向量为单位法向量 n，
// 平面截距 d = -n 点乘 点集均值，pca_result 依次保存 (n.x, n.y, n.z, d)。
// 只要有一个点到平面的距离 |n 点乘 p + d| 超过 threshold(m)，就返回 false。
// 由 Estimator.cpp 的 h_model_output 对 5 个近邻点调用。
template <typename T>
bool esti_plane(Matrix<T, 4, 1> &pca_result, const PointVector &point, const T &threshold)
{
    Matrix<T, 3, 1> mean_pt = Matrix<T, 3, 1>::Zero();
    Matrix<T, 3, 3> cov = Matrix<T, 3, 3>::Zero();

    for (int j = 0; j < point.size(); j++)
    {
        Matrix<T, 3, 1> p;
        p << point[j].x, point[j].y, point[j].z;
        mean_pt += p;
        cov += p * p.transpose();
    }

    mean_pt /= (T)point.size();
    cov = cov / (T)point.size() - mean_pt * mean_pt.transpose();

    Eigen::SelfAdjointEigenSolver<Matrix<T, 3, 3>> es(cov);

    Matrix<T, 3, 1> n = es.eigenvectors().col(0);

    T d = -n.dot(mean_pt);

    // 填入结果
    pca_result(0) = n(0);
    pca_result(1) = n(1);
    pca_result(2) = n(2);
    pca_result(3) = d;

    for (int j = 0; j < point.size(); j++)
    {
        if (fabs(n(0) * point[j].x + n(1) * point[j].y + n(2) * point[j].z + d) > threshold)
        {
            return false;
        }
    }
    return true;
}

// Stack-only PCA plane fit directly on fixed-size KNNHeap points (avoids PointVector copies).
template <typename T, std::size_t N>
bool esti_plane_points(Matrix<T, 4, 1> &pca_result,
                       const std::array<Matrix<T, 3, 1>, N> &points,
                       const T &threshold)
{
    Matrix<T, 3, 1> mean_pt = Matrix<T, 3, 1>::Zero();
    Matrix<T, 3, 3> cov = Matrix<T, 3, 3>::Zero();

    for (std::size_t j = 0; j < N; ++j)
    {
        const Matrix<T, 3, 1> &p = points[j];
        mean_pt += p;
        cov.noalias() += p * p.transpose();
    }

    const T inv_n = T(1) / static_cast<T>(N);
    mean_pt *= inv_n;
    cov = cov * inv_n - mean_pt * mean_pt.transpose();

    Eigen::SelfAdjointEigenSolver<Matrix<T, 3, 3>> es;
    es.computeDirect(cov);

    const Matrix<T, 3, 1> n = es.eigenvectors().col(0);
    const T d = -n.dot(mean_pt);

    pca_result(0) = n(0);
    pca_result(1) = n(1);
    pca_result(2) = n(2);
    pca_result(3) = d;

    for (std::size_t j = 0; j < N; ++j)
    {
        if (std::fabs(n.dot(points[j]) + d) > threshold)
        {
            return false;
        }
    }
    return true;
}

// 把 builtin_interfaces 时间戳换算为秒，返回 double。
inline double get_time_sec(const builtin_interfaces::msg::Time &time)
{
    return rclcpp::Time(time).seconds();
}

// 把 double 秒换算为 rclcpp::Time，整数部分作为 sec，小数部分乘 1e9 作为 nanosec。
// 输入为负数时只打印提示，不做其他处理。
inline rclcpp::Time get_ros_time(double timestamp)
{
    int32_t sec = std::floor(timestamp);
    auto nanosec_d = (timestamp - std::floor(timestamp)) * 1e9;
    uint32_t nanosec = nanosec_d;
    if (sec < 0)
    {
        std::cout << "Negative timestamp!" << std::endl;
    }
    return rclcpp::Time(sec, nanosec);
}

#endif
