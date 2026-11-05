// 全局规划的轨迹数据结构。
// FlatTrajData 保存前端 JPS 路径经时间分配后的初始轨迹点，作为 GCOPTER 后端优化的输入。
// MincoTraj_Params 保存优化后 MINCO 轨迹的边界条件、连接点和时长，用于发布与可视化。
#ifndef _TRAJ_REPRESENTATION_H
#define _TRAJ_REPRESENTATION_H

#include <Eigen/Eigen>

#include <iostream>
#include <string>
#include <sstream>
#include <vector>

// 后端优化的初始轨迹，由 JPS2DSearch::getKinoNodes 填充。
// 轨迹按分段组织：UnOccupied_traj_pts 是分段之间的连接点，
// UnOccupied_times 是各分段的时长，分段数为连接点数加 1。
struct FlatTrajData
{

    // 均匀时间采样得到的连接点，每个点为 (x, y, yaw, t)。
    // x、y 为平面位置，单位 m；yaw 单位 rad；t 为该点相对轨迹起点的时刻，单位 s。
    std::vector<Eigen::Vector4d> UnOccupied_traj_pts;
    // 各分段时长，单位 s，长度为 UnOccupied_traj_pts.size() + 1。
    Eigen::VectorXd UnOccupied_times;

    // 轨迹起点和终点状态，2 x 3 矩阵，行为 x、y，列依次为位置、速度、加速度，
    // 单位分别为 m、m/s、m/s^2。
    Eigen::Matrix<double, 2, 3> start_state; //pva
    Eigen::Matrix<double, 2, 3> final_state; //pva

    // 前端路径是否因超过 traj_cut_length 被截断，截断后的终点不是原路径终点。
    bool if_cut;

    // 清空连接点并把时长与边界状态置零，UnOccupied_times 的长度保持不变。
    void clear()
    {
        UnOccupied_traj_pts.clear();
        UnOccupied_times.setZero();
        start_state.setZero();
        final_state.setZero();
        if_cut = false;
    }

    // 向标准输出打印全部字段，用于调试。
    void printFlatTrajData()
    {
        std::cout << "UnOccupied_traj_pts:" << std::endl;
        for (const auto &pt : UnOccupied_traj_pts)
        {
            std::cout << pt.transpose() << std::endl;
        }
        for (size_t i = 0; i < UnOccupied_times.size(); i++)
        {
            std::cout << "UnOccupied_times[" << i << "]: " << UnOccupied_times[i] << std::endl;
        }

        std::cout << "start_state:" << std::endl;
        std::cout << start_state << std::endl;
        std::cout << "final_state:" << std::endl;
        std::cout << final_state << std::endl;
        std::cout << "if_cut: " << if_cut << std::endl;
    }
};

// 一条优化后 MINCO 轨迹的参数。位置所在坐标系与 SDFMap 一致，
// 轨迹由 pieceNum 段五次多项式组成，相邻分段在连接点处连续。
struct MincoTraj_Params
{
    // 轨迹穿越黑色掩码区域（狗洞）的一个时间区间，由 CrossHoleChecker 计算，
    // 时间均相对轨迹起点，单位 s。
    struct CrossHoleInterval
    {
        // 轨迹进入黑色区域的时刻。
        double enter_time = 0.0;
        // 轨迹离开黑色区域的时刻。
        double exit_time = 0.0;
        // 生效时间窗起点，为 enter_time 提前 pre_time，下限为 0。
        double active_start_time = 0.0;
        // 生效时间窗终点，为 exit_time 延后 post_time，上限为轨迹总时长。
        double active_end_time = 0.0;
        // 该区间内轨迹经过的黑色像素数。
        int black_pixel_count = 0;
    };

    // 起点和终点状态，2 x 3 矩阵，行为 x、y，列依次为位置、速度、加速度。
    Eigen::Matrix<double, 2, 3> headPVA;
    Eigen::Matrix<double, 2, 3> tailPVA;
    // 分段数。
    int pieceNum;
    // 分段之间的连接点位置，2 x (pieceNum - 1)，单位 m。
    Eigen::Matrix2Xd points;
    // 各分段时长，长度为 pieceNum，单位 s。
    Eigen::VectorXd times;
    // 与 points 的列一一对应，该点 SDF 值不小于 SpaciousSafeDis 时为非零，由 CheckTrajSpacity 填充。
    Eigen::VectorXi is_point_spacious;
    // 轨迹穿越狗洞区域的时间区间，setParameters 会将其清空，之后由全局规划节点重新计算。
    std::vector<CrossHoleInterval> cross_hole_intervals;

    // 设置起点状态、终点状态和分段数。
    void setConditions(const Eigen::Matrix<double, 2, 3> &_headPVA,
                       const Eigen::Matrix<double, 2, 3> &_tailPVA, const int &_pieceNum)
    {
        headPVA = _headPVA;
        tailPVA = _tailPVA;
        pieceNum = _pieceNum;
        return;
    }
    // 设置连接点和各分段时长，并清空此前的狗洞区间。
    void setParameters(const Eigen::Matrix2Xd &_points, const Eigen::VectorXd &_times)
    {
        points = _points;
        times = _times;
        cross_hole_intervals.clear();
        return;
    }
};

#endif
