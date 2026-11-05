// GCOPTER_PolytopeSFC 的非内联成员实现，目前只有 reSampleTraj。
#include "gcopter/gcopter.hpp"

using namespace gcopter;

// 把 MINCO 轨迹的每个分段二等分，得到分段数加倍的连接点与时长序列。
// minco: 已解算的 MINCO 轨迹，getCoeffs() 给出每段 6 个多项式系数，x、y 各一列，
//        按升幂排列，自变量为段内时间，单位 s。
// points_in: 2 x (pieceNum - 1) 的分段连接点矩阵。
// times_in: pieceNum 个分段时长，单位 s。
// points_out: 2 * pieceNum - 1 个点。偶数下标是各分段在段内时间 times_in(i) / 2 处的
//             位置，即分段中点，奇数下标是原连接点。
// times_out: 2 * pieceNum 个时长，每个分段拆成两个相等的一半。
void GCOPTER_PolytopeSFC::reSampleTraj(const minco::MINCO_S3NU &minco,
                                       const Eigen::Matrix2Xd &points_in,
                                       const Eigen::VectorXd &times_in,
                                       Eigen::Matrix2Xd &points_out, Eigen::VectorXd &times_out)
{
    // 取出全部分段的多项式系数，第 i 段占第 6i 到 6i+5 行
    Eigen::MatrixX2d coeffs = minco.getCoeffs();
    const int pieceNum = times_in.size();

    times_out.resize(2 * pieceNum);
    points_out.resize(2, 2 * pieceNum - 1);

    double step;
    double s1, s2, s3, s4, s5;
    Eigen::Vector2d pos;
    Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;

    for (int i = 0; i < pieceNum; i++)
    {
        const Eigen::Matrix<double, 6, 2> &c = coeffs.block<6, 2>(i * 6, 0);

        times_out(2 * i) = times_in(i) / 2;
        times_out(2 * i + 1) = times_in(i) / 2;
        // 非末段：先保留原连接点，再计算本段中点
        if (i < pieceNum - 1)
        {
            points_out.col(2 * i + 1) = points_in.col(i);

            // beta0 到 beta4 是位置到四阶导数的多项式基在中点时刻 s1 的取值，
            // 这里只有 beta0 参与计算，c^T * beta0 即中点位置
            step = times_in(i) / 2;
            s1 = step;
            s2 = s1 * s1;
            s3 = s2 * s1;
            s4 = s2 * s2;
            s5 = s4 * s1;
            beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4,
            beta0(5) = s5;
            beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2,
            beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4;
            beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1,
            beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3;
            beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1,
            beta3(5) = 60.0 * s2;
            beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0,
            beta4(5) = 120.0 * s1;
            pos = c.transpose() * beta0;
            points_out.col(2 * i) = pos;
        }
        else
        {
            // 末段没有后继连接点，只计算本段中点
            step = times_in(i) / 2;
            s1 = step;
            s2 = s1 * s1;
            s3 = s2 * s1;
            s4 = s2 * s2;
            s5 = s4 * s1;
            beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4,
            beta0(5) = s5;
            beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2,
            beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4;
            beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1,
            beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3;
            beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1,
            beta3(5) = 60.0 * s2;
            beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0,
            beta4(5) = 120.0 * s1;
            pos = c.transpose() * beta0;
            points_out.col(2 * i) = pos;
        }
    }

    return;
}