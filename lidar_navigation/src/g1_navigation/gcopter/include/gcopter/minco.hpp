/*
    MIT License

    Copyright (c) 2021 Zhepei Wang (wangzhepei@live.com)

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
*/

// MINCO 轨迹生成。
// BandedSystem 是带状线性方程组的 LU 求解器。MINCO_S2NU、MINCO_S3NU、MINCO_S4NU 把
// 给定起终点状态、中间连接点位置和各段时长的分段多项式轨迹，转化为带状方程组求解，
// 得到各段多项式系数，并提供能量及其对连接点位置与时长的梯度。
// 名称中的 S 是控制量阶数 s，对应最小化 s 阶导数的平方积分，分段多项式次数为 2s-1，
// NU 表示各段时长可以不相等。本包 GCOPTER 使用 MINCO_S3NU，即二维、五次、最小加加速度。
#ifndef MINCO_HPP
#define MINCO_HPP

#include "gcopter/trajectory.hpp"

#include <Eigen/Eigen>

#include <cmath>
#include <vector>

namespace minco
{

// The banded system class is used for solving
// banded linear system Ax=b efficiently.
// A is an N*N band matrix with lower band width lowerBw
// and upper band width upperBw.
// Banded LU factorization has O(N) time complexity.
class BandedSystem
{
  public:
    // The size of A, as well as the lower/upper
    // banded width p/q are needed
    // 分配 n 阶带状矩阵的存储并清零，p、q 分别为下带宽和上带宽。已有存储先释放。
    inline void create(const int &n, const int &p, const int &q)
    {
        // In case of re-creating before destroying
        destroy();
        N = n;
        lowerBw = p;
        upperBw = q;
        int actualSize = N * (lowerBw + upperBw + 1);
        ptrData = new double[actualSize];
        std::fill_n(ptrData, actualSize, 0.0);
        return;
    }

    // 释放矩阵存储。
    inline void destroy()
    {
        if (ptrData != nullptr)
        {
            delete[] ptrData;
            ptrData = nullptr;
        }
        return;
    }

  private:
    int N;
    int lowerBw;
    int upperBw;
    // Compulsory nullptr initialization here
    double *ptrData = nullptr;

  public:
    // Reset the matrix to zero
    // 把矩阵全部元素置零，不改变阶数与带宽。
    inline void reset(void)
    {
        std::fill_n(ptrData, N * (lowerBw + upperBw + 1), 0.0);
        return;
    }

    // The band matrix is stored as suggested in "Matrix Computation"
    // 访问矩阵第 i 行第 j 列元素，调用者须保证该元素在带内，即 -lowerBw <= j - i <= upperBw。
    inline const double &operator()(const int &i, const int &j) const
    {
        return ptrData[(i - j + upperBw) * N + j];
    }

    inline double &operator()(const int &i, const int &j)
    {
        return ptrData[(i - j + upperBw) * N + j];
    }

    // This function conducts banded LU factorization in place
    // Note that NO PIVOT is applied on the matrix "A" for efficiency!!!
    inline void factorizeLU()
    {
        int iM, jM;
        double cVl;
        for (int k = 0; k <= N - 2; k++)
        {
            iM = std::min(k + lowerBw, N - 1);
            cVl = operator()(k, k);
            for (int i = k + 1; i <= iM; i++)
            {
                if (operator()(i, k) != 0.0)
                {
                    operator()(i, k) /= cVl;
                }
            }
            jM = std::min(k + upperBw, N - 1);
            for (int j = k + 1; j <= jM; j++)
            {
                cVl = operator()(k, j);
                if (cVl != 0.0)
                {
                    for (int i = k + 1; i <= iM; i++)
                    {
                        if (operator()(i, k) != 0.0)
                        {
                            operator()(i, j) -= operator()(i, k) * cVl;
                        }
                    }
                }
            }
        }
        return;
    }

    // This function solves Ax=b, then stores x in b
    // The input b is required to be N*m, i.e.,
    // m vectors to be solved.
    // 在 factorizeLU 之后使用。先用单位下三角 L 前代，再用上三角 U 回代。
    template <typename EIGENMAT> inline void solve(EIGENMAT &b) const
    {
        int iM;
        for (int j = 0; j <= N - 1; j++)
        {
            iM = std::min(j + lowerBw, N - 1);
            for (int i = j + 1; i <= iM; i++)
            {
                if (operator()(i, j) != 0.0)
                {
                    b.row(i) -= operator()(i, j) * b.row(j);
                }
            }
        }
        for (int j = N - 1; j >= 0; j--)
        {
            b.row(j) /= operator()(j, j);
            iM = std::max(0, j - upperBw);
            for (int i = iM; i <= j - 1; i++)
            {
                if (operator()(i, j) != 0.0)
                {
                    b.row(i) -= operator()(i, j) * b.row(j);
                }
            }
        }
        return;
    }

    // This function solves ATx=b, then stores x in b
    // The input b is required to be N*m, i.e.,
    // m vectors to be solved.
    // 在 factorizeLU 之后使用。A^T = U^T L^T，先用 U^T 前代，再用 L^T 回代。
    template <typename EIGENMAT> inline void solveAdj(EIGENMAT &b) const
    {
        int iM;
        for (int j = 0; j <= N - 1; j++)
        {
            b.row(j) /= operator()(j, j);
            iM = std::min(j + upperBw, N - 1);
            for (int i = j + 1; i <= iM; i++)
            {
                if (operator()(j, i) != 0.0)
                {
                    b.row(i) -= operator()(j, i) * b.row(j);
                }
            }
        }
        for (int j = N - 1; j >= 0; j--)
        {
            iM = std::max(0, j - lowerBw);
            for (int i = iM; i <= j - 1; i++)
            {
                if (operator()(j, i) != 0.0)
                {
                    b.row(i) -= operator()(j, i) * b.row(j);
                }
            }
        }
        return;
    }
};

// MINCO for s=2 and non-uniform time
// s = 2、三次多项式、最小化加速度平方积分的 MINCO，空间维数为 3。
// 起终点各给定位置和速度，每段 4 个系数，A 为 4N x 4N 带状矩阵，带宽 4。
class MINCO_S2NU
{
  public:
    MINCO_S2NU() = default;
    ~MINCO_S2NU()
    {
        A.destroy();
    }

  private:
    // N: 分段数。headPV、tailPV: 起点和终点的位置、速度，3 x 2，行为 x、y、z，列为 p、v。
    // A: 4N x 4N 带状矩阵。b: 4N x 3，求解前为右端项，求解后第 4i 到 4i+3 行是
    //    第 i 段三个坐标的多项式系数，按升幂排列。
    // T1 到 T3: 各段时长的 1 到 3 次幂，第 i 个元素对应第 i 段。
    int N;
    Eigen::Matrix<double, 3, 2> headPV;
    Eigen::Matrix<double, 3, 2> tailPV;
    BandedSystem A;
    Eigen::MatrixX3d b;
    Eigen::VectorXd T1;
    Eigen::VectorXd T2;
    Eigen::VectorXd T3;

  public:
    // 设置起点、终点状态和分段数 pieceNum，并按该分段数分配方程组与缓冲区。
    inline void setConditions(const Eigen::Matrix<double, 3, 2> &headState,
                              const Eigen::Matrix<double, 3, 2> &tailState, const int &pieceNum)
    {
        N = pieceNum;
        headPV = headState;
        tailPV = tailState;
        A.create(4 * N, 4, 4);
        b.resize(4 * N, 3);
        T1.resize(N);
        T2.resize(N);
        T3.resize(N);
        return;
    }

    // 给定 3 x (N-1) 的连接点位置 inPs 和 N 个分段时长 ts，求解各段多项式系数。
    // 方程行依次为：第 0、1 行起点位置与速度；第 4i+2 到 4i+5 行（i 为 0 到 N-2）依次为
    // 加速度连续、第 i 段末端位置等于连接点 inPs.col(i)、位置连续、速度连续；
    // 最后 2 行终点位置与速度。
    inline void setParameters(const Eigen::Matrix3Xd &inPs, const Eigen::VectorXd &ts)
    {
        T1 = ts;
        T2 = T1.cwiseProduct(T1);
        T3 = T2.cwiseProduct(T1);

        A.reset();
        b.setZero();

        A(0, 0) = 1.0;
        A(1, 1) = 1.0;
        b.row(0) = headPV.col(0).transpose();
        b.row(1) = headPV.col(1).transpose();

        for (int i = 0; i < N - 1; i++)
        {
            A(4 * i + 2, 4 * i + 2) = 2.0;
            A(4 * i + 2, 4 * i + 3) = 6.0 * T1(i);
            A(4 * i + 2, 4 * i + 6) = -2.0;
            A(4 * i + 3, 4 * i) = 1.0;
            A(4 * i + 3, 4 * i + 1) = T1(i);
            A(4 * i + 3, 4 * i + 2) = T2(i);
            A(4 * i + 3, 4 * i + 3) = T3(i);
            A(4 * i + 4, 4 * i) = 1.0;
            A(4 * i + 4, 4 * i + 1) = T1(i);
            A(4 * i + 4, 4 * i + 2) = T2(i);
            A(4 * i + 4, 4 * i + 3) = T3(i);
            A(4 * i + 4, 4 * i + 4) = -1.0;
            A(4 * i + 5, 4 * i + 1) = 1.0;
            A(4 * i + 5, 4 * i + 2) = 2.0 * T1(i);
            A(4 * i + 5, 4 * i + 3) = 3.0 * T2(i);
            A(4 * i + 5, 4 * i + 5) = -1.0;

            b.row(4 * i + 3) = inPs.col(i).transpose();
        }

        A(4 * N - 2, 4 * N - 4) = 1.0;
        A(4 * N - 2, 4 * N - 3) = T1(N - 1);
        A(4 * N - 2, 4 * N - 2) = T2(N - 1);
        A(4 * N - 2, 4 * N - 1) = T3(N - 1);
        A(4 * N - 1, 4 * N - 3) = 1.0;
        A(4 * N - 1, 4 * N - 2) = 2 * T1(N - 1);
        A(4 * N - 1, 4 * N - 1) = 3 * T2(N - 1);

        b.row(4 * N - 2) = tailPV.col(0).transpose();
        b.row(4 * N - 1) = tailPV.col(1).transpose();

        A.factorizeLU();
        A.solve(b);

        return;
    }

    // 把已求解的系数写入 traj，每段系数转为 Piece 要求的降幂排列。
    inline void getTrajectory(Trajectory<3, 3> &traj) const
    {
        traj.clear();
        traj.reserve(N);
        for (int i = 0; i < N; i++)
        {
            traj.emplace_back(T1(i), b.block<4, 3>(4 * i, 0).transpose().rowwise().reverse());
        }
        return;
    }

    // 能量为各段加速度平方积分的总和，按多项式系数直接积分得到闭式。
    inline void getEnergy(double &energy) const
    {
        energy = 0.0;
        for (int i = 0; i < N; i++)
        {
            energy += 4.0 * b.row(4 * i + 2).squaredNorm() * T1(i) +
                      12.0 * b.row(4 * i + 2).dot(b.row(4 * i + 3)) * T2(i) +
                      12.0 * b.row(4 * i + 3).squaredNorm() * T3(i);
        }
        return;
    }

    // 返回 4N x 3 的系数矩阵，排列方式见成员 b 的说明。
    inline const Eigen::MatrixX3d &getCoeffs(void) const
    {
        return b;
    }

    // 能量对多项式系数的偏导，4N x 3。常数项和一次项系数不进入能量，对应行为 0。
    inline void getEnergyPartialGradByCoeffs(Eigen::MatrixX3d &gdC) const
    {
        gdC.resize(4 * N, 3);
        for (int i = 0; i < N; i++)
        {
            gdC.row(4 * i + 3) = 12.0 * b.row(4 * i + 2) * T2(i) + 24.0 * b.row(4 * i + 3) * T3(i);
            gdC.row(4 * i + 2) = 8.0 * b.row(4 * i + 2) * T1(i) + 12.0 * b.row(4 * i + 3) * T2(i);
            gdC.block<2, 3>(4 * i, 0).setZero();
        }
        return;
    }

    // 能量对各段时长的偏导，系数保持不变，长度为 N。
    inline void getEnergyPartialGradByTimes(Eigen::VectorXd &gdT) const
    {
        gdT.resize(N);
        for (int i = 0; i < N; i++)
        {
            gdT(i) = 4.0 * b.row(4 * i + 2).squaredNorm() +
                     24.0 * b.row(4 * i + 2).dot(b.row(4 * i + 3)) * T1(i) +
                     36.0 * b.row(4 * i + 3).squaredNorm() * T2(i);
        }
        return;
    }

    // 把目标函数对系数和时长的偏导，传播为对连接点位置和时长的全导数。
    // 系数由 A c = b 决定，先解伴随方程 A^T lambda = partialGradByCoeffs。
    // 连接点位置只出现在右端项，故 gradByPoints 取 lambda 中连接点约束行。
    // 时长出现在 A 中，gradByTimes 为 -lambda^T (dA/dT) c，再加上 partialGradByTimes。
    // 输出 gradByPoints 为 3 x (N-1)，gradByTimes 长度为 N。
    inline void propogateGrad(const Eigen::MatrixX3d &partialGradByCoeffs,
                              const Eigen::VectorXd &partialGradByTimes,
                              Eigen::Matrix3Xd &gradByPoints, Eigen::VectorXd &gradByTimes)

    {
        gradByPoints.resize(3, N - 1);
        gradByTimes.resize(N);
        Eigen::MatrixX3d adjGrad = partialGradByCoeffs;
        A.solveAdj(adjGrad);

        for (int i = 0; i < N - 1; i++)
        {
            gradByPoints.col(i) = adjGrad.row(4 * i + 3).transpose();
        }

        // B1 的每一行是与 adjGrad 对应行配对的系数：约束行含有第 i 段末端状态的 k 阶导数，
        // 该导数对段时长 T_i 求导得到 k+1 阶导数，取负后为 B1 对应行，逐元素乘 adjGrad 后求和。
        Eigen::Matrix<double, 4, 3> B1;
        // B2 对应终点的位置、速度两条约束行，系数为段末的速度、加速度取负。
        Eigen::Matrix<double, 2, 3> B2;
        for (int i = 0; i < N - 1; i++)
        {
            // negative jerk
            B1.row(0) = -6.0 * b.row(i * 4 + 3);

            // negative velocity
            B1.row(1) = -(b.row(i * 4 + 1) + 2.0 * T1(i) * b.row(i * 4 + 2) +
                          3.0 * T2(i) * b.row(i * 4 + 3));
            B1.row(2) = B1.row(1);

            // negative acceleration
            B1.row(3) = -(2.0 * b.row(i * 4 + 2) + 6.0 * T1(i) * b.row(i * 4 + 3));

            gradByTimes(i) = B1.cwiseProduct(adjGrad.block<4, 3>(4 * i + 2, 0)).sum();
        }

        // negative velocity
        B2.row(0) = -(b.row(4 * N - 3) + 2.0 * T1(N - 1) * b.row(4 * N - 2) +
                      3.0 * T2(N - 1) * b.row(4 * N - 1));

        // negative acceleration
        B2.row(1) = -(2.0 * b.row(4 * N - 2) + 6.0 * T1(N - 1) * b.row(4 * N - 1));

        gradByTimes(N - 1) = B2.cwiseProduct(adjGrad.block<2, 3>(4 * N - 2, 0)).sum();

        gradByTimes += partialGradByTimes;
    }
};

// MINCO for s=3 and non-uniform time
// s = 3、五次多项式、最小化加加速度平方积分的 MINCO，空间维数为 2。
// 起终点各给定位置、速度和加速度，每段 6 个系数，A 为 6N x 6N 带状矩阵，带宽 6。
class MINCO_S3NU
{
  public:
    MINCO_S3NU() = default;
    ~MINCO_S3NU()
    {
        A.destroy();
    }

  private:
    // N: 分段数。headPVA、tailPVA: 起点和终点的位置、速度、加速度，2 x 3，
    //    行为 x、y，列为 p、v、a。
    // A: 6N x 6N 带状矩阵。b: 6N x 2，求解前为右端项，求解后第 6i 到 6i+5 行是
    //    第 i 段 x、y 的多项式系数，按升幂排列。
    // T1 到 T5: 各段时长的 1 到 5 次幂，第 i 个元素对应第 i 段。
    int N;
    Eigen::Matrix<double, 2, 3> headPVA;
    Eigen::Matrix<double, 2, 3> tailPVA;
    BandedSystem A;
    Eigen::MatrixX2d b;
    Eigen::VectorXd T1;
    Eigen::VectorXd T2;
    Eigen::VectorXd T3;
    Eigen::VectorXd T4;
    Eigen::VectorXd T5;

  public:
    // 设置起点、终点状态和分段数 pieceNum，并按该分段数分配方程组与缓冲区。
    inline void setConditions(const Eigen::Matrix<double, 2, 3> &headState,
                              const Eigen::Matrix<double, 2, 3> &tailState, const int &pieceNum)
    {
        N = pieceNum;
        headPVA = headState;
        tailPVA = tailState;
        A.create(6 * N, 6, 6);
        b.resize(6 * N, 2);
        T1.resize(N);
        T2.resize(N);
        T3.resize(N);
        T4.resize(N);
        T5.resize(N);
        return;
    }

    // 给定 2 x (N-1) 的连接点位置 inPs 和 N 个分段时长 ts，求解各段多项式系数。
    // 构造并求解关于多项式系数的线性方程组 A c = b，c 的每段 6 个系数按升幂排列。
    // 未知量共 6N 个。方程行依次为：
    //   第 0 到 2 行：起点位置、速度、加速度，右端项来自 headPVA。
    //   第 6i+3 到 6i+8 行（i 为 0 到 N-2，对应第 i 个连接点）：
    //     6i+3 第 i 段末端与第 i+1 段起点的加加速度连续，
    //     6i+4 四阶导（snap）连续，
    //     6i+5 第 i 段末端位置等于连接点 inPs.col(i)，右端项取该连接点，
    //     6i+6 第 i 段末端位置等于第 i+1 段起点位置，
    //     6i+7 速度连续，6i+8 加速度连续，右端项均为 0。
    //   最后 3 行：终点位置、速度、加速度，右端项来自 tailPVA。
    // 方程矩阵 A 只有带宽 6 的非零元，用带状 LU 分解求解，结果覆盖 b。
    inline void setParameters(const Eigen::Matrix2Xd &inPs, const Eigen::VectorXd &ts)
    {
        T1 = ts;
        T2 = T1.cwiseProduct(T1);
        T3 = T2.cwiseProduct(T1);
        T4 = T2.cwiseProduct(T2);
        T5 = T4.cwiseProduct(T1);

        A.reset();
        b.setZero();

        A(0, 0) = 1.0;
        A(1, 1) = 1.0;
        A(2, 2) = 2.0;
        b.row(0) = headPVA.col(0).transpose();
        b.row(1) = headPVA.col(1).transpose();
        b.row(2) = headPVA.col(2).transpose();

        for (int i = 0; i < N - 1; i++)
        {
            A(6 * i + 3, 6 * i + 3) = 6.0;
            A(6 * i + 3, 6 * i + 4) = 24.0 * T1(i);
            A(6 * i + 3, 6 * i + 5) = 60.0 * T2(i);
            A(6 * i + 3, 6 * i + 9) = -6.0;
            A(6 * i + 4, 6 * i + 4) = 24.0;
            A(6 * i + 4, 6 * i + 5) = 120.0 * T1(i);
            A(6 * i + 4, 6 * i + 10) = -24.0;
            A(6 * i + 5, 6 * i) = 1.0;
            A(6 * i + 5, 6 * i + 1) = T1(i);
            A(6 * i + 5, 6 * i + 2) = T2(i);
            A(6 * i + 5, 6 * i + 3) = T3(i);
            A(6 * i + 5, 6 * i + 4) = T4(i);
            A(6 * i + 5, 6 * i + 5) = T5(i);
            A(6 * i + 6, 6 * i) = 1.0;
            A(6 * i + 6, 6 * i + 1) = T1(i);
            A(6 * i + 6, 6 * i + 2) = T2(i);
            A(6 * i + 6, 6 * i + 3) = T3(i);
            A(6 * i + 6, 6 * i + 4) = T4(i);
            A(6 * i + 6, 6 * i + 5) = T5(i);
            A(6 * i + 6, 6 * i + 6) = -1.0;
            A(6 * i + 7, 6 * i + 1) = 1.0;
            A(6 * i + 7, 6 * i + 2) = 2 * T1(i);
            A(6 * i + 7, 6 * i + 3) = 3 * T2(i);
            A(6 * i + 7, 6 * i + 4) = 4 * T3(i);
            A(6 * i + 7, 6 * i + 5) = 5 * T4(i);
            A(6 * i + 7, 6 * i + 7) = -1.0;
            A(6 * i + 8, 6 * i + 2) = 2.0;
            A(6 * i + 8, 6 * i + 3) = 6 * T1(i);
            A(6 * i + 8, 6 * i + 4) = 12 * T2(i);
            A(6 * i + 8, 6 * i + 5) = 20 * T3(i);
            A(6 * i + 8, 6 * i + 8) = -2.0;

            b.row(6 * i + 5) = inPs.col(i).transpose();
        }

        A(6 * N - 3, 6 * N - 6) = 1.0;
        A(6 * N - 3, 6 * N - 5) = T1(N - 1);
        A(6 * N - 3, 6 * N - 4) = T2(N - 1);
        A(6 * N - 3, 6 * N - 3) = T3(N - 1);
        A(6 * N - 3, 6 * N - 2) = T4(N - 1);
        A(6 * N - 3, 6 * N - 1) = T5(N - 1);
        A(6 * N - 2, 6 * N - 5) = 1.0;
        A(6 * N - 2, 6 * N - 4) = 2 * T1(N - 1);
        A(6 * N - 2, 6 * N - 3) = 3 * T2(N - 1);
        A(6 * N - 2, 6 * N - 2) = 4 * T3(N - 1);
        A(6 * N - 2, 6 * N - 1) = 5 * T4(N - 1);
        A(6 * N - 1, 6 * N - 4) = 2;
        A(6 * N - 1, 6 * N - 3) = 6 * T1(N - 1);
        A(6 * N - 1, 6 * N - 2) = 12 * T2(N - 1);
        A(6 * N - 1, 6 * N - 1) = 20 * T3(N - 1);

        b.row(6 * N - 3) = tailPVA.col(0).transpose();
        b.row(6 * N - 2) = tailPVA.col(1).transpose();
        b.row(6 * N - 1) = tailPVA.col(2).transpose();

        A.factorizeLU();
        A.solve(b);

        return;
    }

    // 把已求解的系数写入 traj，每段系数转为 Piece 要求的降幂排列。
    inline void getTrajectory(Trajectory<5, 2> &traj) const
    {
        traj.clear();
        traj.reserve(N);
        for (int i = 0; i < N; i++)
        {
            traj.emplace_back(T1(i), b.block<6, 2>(6 * i, 0).transpose().rowwise().reverse());
        }
        return;
    }

    // 能量为各段加加速度平方积分的总和，按多项式系数直接积分得到闭式。
    inline void getEnergy(double &energy) const
    {
        energy = 0.0;
        for (int i = 0; i < N; i++)
        {
            energy += 36.0 * b.row(6 * i + 3).squaredNorm() * T1(i) +
                      144.0 * b.row(6 * i + 4).dot(b.row(6 * i + 3)) * T2(i) +
                      192.0 * b.row(6 * i + 4).squaredNorm() * T3(i) +
                      240.0 * b.row(6 * i + 5).dot(b.row(6 * i + 3)) * T3(i) +
                      720.0 * b.row(6 * i + 5).dot(b.row(6 * i + 4)) * T4(i) +
                      720.0 * b.row(6 * i + 5).squaredNorm() * T5(i);
        }
        return;
    }

    // 返回 6N x 2 的系数矩阵，排列方式见成员 b 的说明。
    inline const Eigen::MatrixX2d &getCoeffs(void) const
    {
        return b;
    }

    // 能量对多项式系数的偏导，6N x 2。前三个系数（常数项、一次项、二次项）
    // 不进入加加速度，对应行为 0。
    inline void getEnergyPartialGradByCoeffs(Eigen::MatrixX2d &gdC) const
    {
        gdC.resize(6 * N, 2);
        for (int i = 0; i < N; i++)
        {
            gdC.row(6 * i + 5) = 240.0 * b.row(6 * i + 3) * T3(i) +
                                 720.0 * b.row(6 * i + 4) * T4(i) +
                                 1440.0 * b.row(6 * i + 5) * T5(i);
            gdC.row(6 * i + 4) = 144.0 * b.row(6 * i + 3) * T2(i) +
                                 384.0 * b.row(6 * i + 4) * T3(i) +
                                 720.0 * b.row(6 * i + 5) * T4(i);
            gdC.row(6 * i + 3) = 72.0 * b.row(6 * i + 3) * T1(i) +
                                 144.0 * b.row(6 * i + 4) * T2(i) +
                                 240.0 * b.row(6 * i + 5) * T3(i);
            gdC.block<3, 2>(6 * i, 0).setZero();
        }
        return;
    }

    // 能量对各段时长的偏导，系数保持不变，长度为 N。
    inline void getEnergyPartialGradByTimes(Eigen::VectorXd &gdT) const
    {
        gdT.resize(N);
        for (int i = 0; i < N; i++)
        {
            gdT(i) = 36.0 * b.row(6 * i + 3).squaredNorm() +
                     288.0 * b.row(6 * i + 4).dot(b.row(6 * i + 3)) * T1(i) +
                     576.0 * b.row(6 * i + 4).squaredNorm() * T2(i) +
                     720.0 * b.row(6 * i + 5).dot(b.row(6 * i + 3)) * T2(i) +
                     2880.0 * b.row(6 * i + 5).dot(b.row(6 * i + 4)) * T3(i) +
                     3600.0 * b.row(6 * i + 5).squaredNorm() * T4(i);
        }
        return;
    }

    // 把目标函数对系数和时长的偏导，传播为对连接点位置和时长的全导数，推导同 MINCO_S2NU。
    // gradByPoints 取 lambda 中第 6i+5 行（连接点位置约束行），输出为 2 x (N-1)。
    // gradByTimes 长度为 N。
    inline void propogateGrad(const Eigen::MatrixX2d &partialGradByCoeffs,
                              const Eigen::VectorXd &partialGradByTimes,
                              Eigen::Matrix2Xd &gradByPoints, Eigen::VectorXd &gradByTimes)
    {
        gradByPoints.resize(2, N - 1);
        gradByTimes.resize(N);
        Eigen::MatrixX2d adjGrad = partialGradByCoeffs;
        A.solveAdj(adjGrad);

        for (int i = 0; i < N - 1; i++)
        {
            gradByPoints.col(i) = adjGrad.row(6 * i + 5).transpose();
        }

        // B1 为 6 x 2，对应约束行 6i+3 到 6i+8，从上到下依次是：
        // 加加速度连续行取负四阶导，四阶导连续行取负五阶导，两条位置行取负速度，
        // 速度连续行取负加速度，加速度连续行取负加加速度。
        Eigen::Matrix<double, 6, 2> B1;
        // B2 对应终点的位置、速度、加速度三条约束行，系数为段末的速度、加速度、加加速度取负。
        Eigen::Matrix<double, 3, 2> B2;
        for (int i = 0; i < N - 1; i++)
        {
            // negative velocity
            B1.row(2) = -(b.row(i * 6 + 1) + 2.0 * T1(i) * b.row(i * 6 + 2) +
                          3.0 * T2(i) * b.row(i * 6 + 3) + 4.0 * T3(i) * b.row(i * 6 + 4) +
                          5.0 * T4(i) * b.row(i * 6 + 5));
            B1.row(3) = B1.row(2);

            // negative acceleration
            B1.row(4) = -(2.0 * b.row(i * 6 + 2) + 6.0 * T1(i) * b.row(i * 6 + 3) +
                          12.0 * T2(i) * b.row(i * 6 + 4) + 20.0 * T3(i) * b.row(i * 6 + 5));

            // negative jerk
            B1.row(5) = -(6.0 * b.row(i * 6 + 3) + 24.0 * T1(i) * b.row(i * 6 + 4) +
                          60.0 * T2(i) * b.row(i * 6 + 5));

            // negative snap
            B1.row(0) = -(24.0 * b.row(i * 6 + 4) + 120.0 * T1(i) * b.row(i * 6 + 5));

            // negative crackle
            B1.row(1) = -120.0 * b.row(i * 6 + 5);

            gradByTimes(i) = B1.cwiseProduct(adjGrad.block<6, 2>(6 * i + 3, 0)).sum();
        }

        // negative velocity
        B2.row(0) = -(b.row(6 * N - 5) + 2.0 * T1(N - 1) * b.row(6 * N - 4) +
                      3.0 * T2(N - 1) * b.row(6 * N - 3) + 4.0 * T3(N - 1) * b.row(6 * N - 2) +
                      5.0 * T4(N - 1) * b.row(6 * N - 1));

        // negative acceleration
        B2.row(1) = -(2.0 * b.row(6 * N - 4) + 6.0 * T1(N - 1) * b.row(6 * N - 3) +
                      12.0 * T2(N - 1) * b.row(6 * N - 2) + 20.0 * T3(N - 1) * b.row(6 * N - 1));

        // negative jerk
        B2.row(2) = -(6.0 * b.row(6 * N - 3) + 24.0 * T1(N - 1) * b.row(6 * N - 2) +
                      60.0 * T2(N - 1) * b.row(6 * N - 1));

        gradByTimes(N - 1) = B2.cwiseProduct(adjGrad.block<3, 2>(6 * N - 3, 0)).sum();

        gradByTimes += partialGradByTimes;
    }
};

// MINCO for s=4 and non-uniform time
// s = 4、七次多项式、最小化四阶导（snap）平方积分的 MINCO，空间维数为 3。
// 起终点各给定位置、速度、加速度和加加速度，每段 8 个系数，
// A 为 8N x 8N 带状矩阵，带宽 8。
class MINCO_S4NU
{
  public:
    MINCO_S4NU() = default;
    ~MINCO_S4NU()
    {
        A.destroy();
    }

  private:
    // N: 分段数。headPVAJ、tailPVAJ: 起点和终点的位置、速度、加速度、加加速度，3 x 4，
    //    行为 x、y、z，列为 p、v、a、j。
    // A: 8N x 8N 带状矩阵。b: 8N x 3，求解前为右端项，求解后第 8i 到 8i+7 行是
    //    第 i 段三个坐标的多项式系数，按升幂排列。
    // T1 到 T7: 各段时长的 1 到 7 次幂，第 i 个元素对应第 i 段。
    int N;
    Eigen::Matrix<double, 3, 4> headPVAJ;
    Eigen::Matrix<double, 3, 4> tailPVAJ;
    BandedSystem A;
    Eigen::MatrixX3d b;
    Eigen::VectorXd T1;
    Eigen::VectorXd T2;
    Eigen::VectorXd T3;
    Eigen::VectorXd T4;
    Eigen::VectorXd T5;
    Eigen::VectorXd T6;
    Eigen::VectorXd T7;

  public:
    // 设置起点、终点状态和分段数 pieceNum，并按该分段数分配方程组与缓冲区。
    inline void setConditions(const Eigen::Matrix<double, 3, 4> &headState,
                              const Eigen::Matrix<double, 3, 4> &tailState, const int &pieceNum)
    {
        N = pieceNum;
        headPVAJ = headState;
        tailPVAJ = tailState;
        A.create(8 * N, 8, 8);
        b.resize(8 * N, 3);
        T1.resize(N);
        T2.resize(N);
        T3.resize(N);
        T4.resize(N);
        T5.resize(N);
        T6.resize(N);
        T7.resize(N);
        return;
    }

    // 给定 3 x (N-1) 的连接点位置 inPs 和 N 个分段时长 ts，求解各段多项式系数。
    // 方程行依次为：第 0 到 3 行起点位置、速度、加速度、加加速度；
    // 第 8i+4 到 8i+11 行（i 为 0 到 N-2）依次为四阶导连续、五阶导连续、六阶导连续、
    // 第 i 段末端位置等于连接点 inPs.col(i)、位置连续、速度连续、加速度连续、
    // 加加速度连续；最后 4 行终点位置、速度、加速度、加加速度。
    inline void setParameters(const Eigen::MatrixXd &inPs, const Eigen::VectorXd &ts)
    {
        T1 = ts;
        T2 = T1.cwiseProduct(T1);
        T3 = T2.cwiseProduct(T1);
        T4 = T2.cwiseProduct(T2);
        T5 = T4.cwiseProduct(T1);
        T6 = T4.cwiseProduct(T2);
        T7 = T4.cwiseProduct(T3);

        A.reset();
        b.setZero();

        A(0, 0) = 1.0;
        A(1, 1) = 1.0;
        A(2, 2) = 2.0;
        A(3, 3) = 6.0;
        b.row(0) = headPVAJ.col(0).transpose();
        b.row(1) = headPVAJ.col(1).transpose();
        b.row(2) = headPVAJ.col(2).transpose();
        b.row(3) = headPVAJ.col(3).transpose();

        for (int i = 0; i < N - 1; i++)
        {
            A(8 * i + 4, 8 * i + 4) = 24.0;
            A(8 * i + 4, 8 * i + 5) = 120.0 * T1(i);
            A(8 * i + 4, 8 * i + 6) = 360.0 * T2(i);
            A(8 * i + 4, 8 * i + 7) = 840.0 * T3(i);
            A(8 * i + 4, 8 * i + 12) = -24.0;
            A(8 * i + 5, 8 * i + 5) = 120.0;
            A(8 * i + 5, 8 * i + 6) = 720.0 * T1(i);
            A(8 * i + 5, 8 * i + 7) = 2520.0 * T2(i);
            A(8 * i + 5, 8 * i + 13) = -120.0;
            A(8 * i + 6, 8 * i + 6) = 720.0;
            A(8 * i + 6, 8 * i + 7) = 5040.0 * T1(i);
            A(8 * i + 6, 8 * i + 14) = -720.0;
            A(8 * i + 7, 8 * i) = 1.0;
            A(8 * i + 7, 8 * i + 1) = T1(i);
            A(8 * i + 7, 8 * i + 2) = T2(i);
            A(8 * i + 7, 8 * i + 3) = T3(i);
            A(8 * i + 7, 8 * i + 4) = T4(i);
            A(8 * i + 7, 8 * i + 5) = T5(i);
            A(8 * i + 7, 8 * i + 6) = T6(i);
            A(8 * i + 7, 8 * i + 7) = T7(i);
            A(8 * i + 8, 8 * i) = 1.0;
            A(8 * i + 8, 8 * i + 1) = T1(i);
            A(8 * i + 8, 8 * i + 2) = T2(i);
            A(8 * i + 8, 8 * i + 3) = T3(i);
            A(8 * i + 8, 8 * i + 4) = T4(i);
            A(8 * i + 8, 8 * i + 5) = T5(i);
            A(8 * i + 8, 8 * i + 6) = T6(i);
            A(8 * i + 8, 8 * i + 7) = T7(i);
            A(8 * i + 8, 8 * i + 8) = -1.0;
            A(8 * i + 9, 8 * i + 1) = 1.0;
            A(8 * i + 9, 8 * i + 2) = 2.0 * T1(i);
            A(8 * i + 9, 8 * i + 3) = 3.0 * T2(i);
            A(8 * i + 9, 8 * i + 4) = 4.0 * T3(i);
            A(8 * i + 9, 8 * i + 5) = 5.0 * T4(i);
            A(8 * i + 9, 8 * i + 6) = 6.0 * T5(i);
            A(8 * i + 9, 8 * i + 7) = 7.0 * T6(i);
            A(8 * i + 9, 8 * i + 9) = -1.0;
            A(8 * i + 10, 8 * i + 2) = 2.0;
            A(8 * i + 10, 8 * i + 3) = 6.0 * T1(i);
            A(8 * i + 10, 8 * i + 4) = 12.0 * T2(i);
            A(8 * i + 10, 8 * i + 5) = 20.0 * T3(i);
            A(8 * i + 10, 8 * i + 6) = 30.0 * T4(i);
            A(8 * i + 10, 8 * i + 7) = 42.0 * T5(i);
            A(8 * i + 10, 8 * i + 10) = -2.0;
            A(8 * i + 11, 8 * i + 3) = 6.0;
            A(8 * i + 11, 8 * i + 4) = 24.0 * T1(i);
            A(8 * i + 11, 8 * i + 5) = 60.0 * T2(i);
            A(8 * i + 11, 8 * i + 6) = 120.0 * T3(i);
            A(8 * i + 11, 8 * i + 7) = 210.0 * T4(i);
            A(8 * i + 11, 8 * i + 11) = -6.0;

            b.row(8 * i + 7) = inPs.col(i).transpose();
        }

        A(8 * N - 4, 8 * N - 8) = 1.0;
        A(8 * N - 4, 8 * N - 7) = T1(N - 1);
        A(8 * N - 4, 8 * N - 6) = T2(N - 1);
        A(8 * N - 4, 8 * N - 5) = T3(N - 1);
        A(8 * N - 4, 8 * N - 4) = T4(N - 1);
        A(8 * N - 4, 8 * N - 3) = T5(N - 1);
        A(8 * N - 4, 8 * N - 2) = T6(N - 1);
        A(8 * N - 4, 8 * N - 1) = T7(N - 1);
        A(8 * N - 3, 8 * N - 7) = 1.0;
        A(8 * N - 3, 8 * N - 6) = 2.0 * T1(N - 1);
        A(8 * N - 3, 8 * N - 5) = 3.0 * T2(N - 1);
        A(8 * N - 3, 8 * N - 4) = 4.0 * T3(N - 1);
        A(8 * N - 3, 8 * N - 3) = 5.0 * T4(N - 1);
        A(8 * N - 3, 8 * N - 2) = 6.0 * T5(N - 1);
        A(8 * N - 3, 8 * N - 1) = 7.0 * T6(N - 1);
        A(8 * N - 2, 8 * N - 6) = 2.0;
        A(8 * N - 2, 8 * N - 5) = 6.0 * T1(N - 1);
        A(8 * N - 2, 8 * N - 4) = 12.0 * T2(N - 1);
        A(8 * N - 2, 8 * N - 3) = 20.0 * T3(N - 1);
        A(8 * N - 2, 8 * N - 2) = 30.0 * T4(N - 1);
        A(8 * N - 2, 8 * N - 1) = 42.0 * T5(N - 1);
        A(8 * N - 1, 8 * N - 5) = 6.0;
        A(8 * N - 1, 8 * N - 4) = 24.0 * T1(N - 1);
        A(8 * N - 1, 8 * N - 3) = 60.0 * T2(N - 1);
        A(8 * N - 1, 8 * N - 2) = 120.0 * T3(N - 1);
        A(8 * N - 1, 8 * N - 1) = 210.0 * T4(N - 1);

        b.row(8 * N - 4) = tailPVAJ.col(0).transpose();
        b.row(8 * N - 3) = tailPVAJ.col(1).transpose();
        b.row(8 * N - 2) = tailPVAJ.col(2).transpose();
        b.row(8 * N - 1) = tailPVAJ.col(3).transpose();

        A.factorizeLU();
        A.solve(b);

        return;
    }

    // 把已求解的系数写入 traj，每段系数转为 Piece 要求的降幂排列。
    inline void getTrajectory(Trajectory<7, 3> &traj) const
    {
        traj.clear();
        traj.reserve(N);
        for (int i = 0; i < N; i++)
        {
            traj.emplace_back(T1(i), b.block<8, 3>(8 * i, 0).transpose().rowwise().reverse());
        }
        return;
    }

    // 能量为各段四阶导平方积分的总和，按多项式系数直接积分得到闭式。
    inline void getEnergy(double &energy) const
    {
        energy = 0.0;
        for (int i = 0; i < N; i++)
        {
            energy += 576.0 * b.row(8 * i + 4).squaredNorm() * T1(i) +
                      2880.0 * b.row(8 * i + 4).dot(b.row(8 * i + 5)) * T2(i) +
                      4800.0 * b.row(8 * i + 5).squaredNorm() * T3(i) +
                      5760.0 * b.row(8 * i + 4).dot(b.row(8 * i + 6)) * T3(i) +
                      21600.0 * b.row(8 * i + 5).dot(b.row(8 * i + 6)) * T4(i) +
                      10080.0 * b.row(8 * i + 4).dot(b.row(8 * i + 7)) * T4(i) +
                      25920.0 * b.row(8 * i + 6).squaredNorm() * T5(i) +
                      40320.0 * b.row(8 * i + 5).dot(b.row(8 * i + 7)) * T5(i) +
                      100800.0 * b.row(8 * i + 6).dot(b.row(8 * i + 7)) * T6(i) +
                      100800.0 * b.row(8 * i + 7).squaredNorm() * T7(i);
        }
        return;
    }

    // 返回 8N x 3 的系数矩阵，排列方式见成员 b 的说明。
    inline const Eigen::MatrixX3d &getCoeffs(void) const
    {
        return b;
    }

    // 能量对多项式系数的偏导，8N x 3。前四个系数不进入四阶导，对应行为 0。
    inline void getEnergyPartialGradByCoeffs(Eigen::MatrixX3d &gdC) const
    {
        gdC.resize(8 * N, 3);
        for (int i = 0; i < N; i++)
        {
            gdC.row(8 * i + 7) =
                10080.0 * b.row(8 * i + 4) * T4(i) + 40320.0 * b.row(8 * i + 5) * T5(i) +
                100800.0 * b.row(8 * i + 6) * T6(i) + 201600.0 * b.row(8 * i + 7) * T7(i);
            gdC.row(8 * i + 6) =
                5760.0 * b.row(8 * i + 4) * T3(i) + 21600.0 * b.row(8 * i + 5) * T4(i) +
                51840.0 * b.row(8 * i + 6) * T5(i) + 100800.0 * b.row(8 * i + 7) * T6(i);
            gdC.row(8 * i + 5) =
                2880.0 * b.row(8 * i + 4) * T2(i) + 9600.0 * b.row(8 * i + 5) * T3(i) +
                21600.0 * b.row(8 * i + 6) * T4(i) + 40320.0 * b.row(8 * i + 7) * T5(i);
            gdC.row(8 * i + 4) =
                1152.0 * b.row(8 * i + 4) * T1(i) + 2880.0 * b.row(8 * i + 5) * T2(i) +
                5760.0 * b.row(8 * i + 6) * T3(i) + 10080.0 * b.row(8 * i + 7) * T4(i);
            gdC.block<4, 3>(8 * i, 0).setZero();
        }
        return;
    }

    // 能量对各段时长的偏导，系数保持不变，长度为 N。
    inline void getEnergyPartialGradByTimes(Eigen::VectorXd &gdT) const
    {
        gdT.resize(N);
        for (int i = 0; i < N; i++)
        {
            gdT(i) = 576.0 * b.row(8 * i + 4).squaredNorm() +
                     5760.0 * b.row(8 * i + 4).dot(b.row(8 * i + 5)) * T1(i) +
                     14400.0 * b.row(8 * i + 5).squaredNorm() * T2(i) +
                     17280.0 * b.row(8 * i + 4).dot(b.row(8 * i + 6)) * T2(i) +
                     86400.0 * b.row(8 * i + 5).dot(b.row(8 * i + 6)) * T3(i) +
                     40320.0 * b.row(8 * i + 4).dot(b.row(8 * i + 7)) * T3(i) +
                     129600.0 * b.row(8 * i + 6).squaredNorm() * T4(i) +
                     201600.0 * b.row(8 * i + 5).dot(b.row(8 * i + 7)) * T4(i) +
                     604800.0 * b.row(8 * i + 6).dot(b.row(8 * i + 7)) * T5(i) +
                     705600.0 * b.row(8 * i + 7).squaredNorm() * T6(i);
        }
        return;
    }

    // 把目标函数对系数和时长的偏导，传播为对连接点位置和时长的全导数，推导同 MINCO_S2NU。
    // gradByPoints 取 lambda 中第 8i+7 行（连接点位置约束行），输出为 3 x (N-1)。
    // gradByTimes 长度为 N。
    inline void propogateGrad(const Eigen::MatrixX3d &partialGradByCoeffs,
                              const Eigen::VectorXd &partialGradByTimes,
                              Eigen::Matrix3Xd &gradByPoints, Eigen::VectorXd &gradByTimes)
    {
        gradByPoints.resize(3, N - 1);
        gradByTimes.resize(N);
        Eigen::MatrixX3d adjGrad = partialGradByCoeffs;
        A.solveAdj(adjGrad);

        for (int i = 0; i < N - 1; i++)
        {
            gradByPoints.col(i) = adjGrad.row(8 * i + 7).transpose();
        }

        // B1 为 8 x 3，对应约束行 8i+4 到 8i+11，从上到下依次是：
        // 四阶导、五阶导、六阶导连续行分别取负五阶导、六阶导、七阶导，
        // 两条位置行取负速度，速度连续行取负加速度，加速度连续行取负加加速度，
        // 加加速度连续行取负四阶导。
        Eigen::Matrix<double, 8, 3> B1;
        // B2 对应终点的位置、速度、加速度、加加速度四条约束行，
        // 系数为段末的速度、加速度、加加速度、四阶导取负。
        Eigen::Matrix<double, 4, 3> B2;
        for (int i = 0; i < N - 1; i++)
        {
            // negative velocity
            B1.row(3) = -(b.row(i * 8 + 1) + 2.0 * T1(i) * b.row(i * 8 + 2) +
                          3.0 * T2(i) * b.row(i * 8 + 3) + 4.0 * T3(i) * b.row(i * 8 + 4) +
                          5.0 * T4(i) * b.row(i * 8 + 5) + 6.0 * T5(i) * b.row(i * 8 + 6) +
                          7.0 * T6(i) * b.row(i * 8 + 7));
            B1.row(4) = B1.row(3);

            // negative acceleration
            B1.row(5) = -(2.0 * b.row(i * 8 + 2) + 6.0 * T1(i) * b.row(i * 8 + 3) +
                          12.0 * T2(i) * b.row(i * 8 + 4) + 20.0 * T3(i) * b.row(i * 8 + 5) +
                          30.0 * T4(i) * b.row(i * 8 + 6) + 42.0 * T5(i) * b.row(i * 8 + 7));

            // negative jerk
            B1.row(6) = -(6.0 * b.row(i * 8 + 3) + 24.0 * T1(i) * b.row(i * 8 + 4) +
                          60.0 * T2(i) * b.row(i * 8 + 5) + 120.0 * T3(i) * b.row(i * 8 + 6) +
                          210.0 * T4(i) * b.row(i * 8 + 7));

            // negative snap
            B1.row(7) = -(24.0 * b.row(i * 8 + 4) + 120.0 * T1(i) * b.row(i * 8 + 5) +
                          360.0 * T2(i) * b.row(i * 8 + 6) + 840.0 * T3(i) * b.row(i * 8 + 7));

            // negative crackle
            B1.row(0) = -(120.0 * b.row(i * 8 + 5) + 720.0 * T1(i) * b.row(i * 8 + 6) +
                          2520.0 * T2(i) * b.row(i * 8 + 7));

            // negative d_crackle
            B1.row(1) = -(720.0 * b.row(i * 8 + 6) + 5040.0 * T1(i) * b.row(i * 8 + 7));

            // negative dd_crackle
            B1.row(2) = -5040.0 * b.row(i * 8 + 7);

            gradByTimes(i) = B1.cwiseProduct(adjGrad.block<8, 3>(8 * i + 4, 0)).sum();
        }

        // negative velocity
        B2.row(0) = -(b.row(8 * N - 7) + 2.0 * T1(N - 1) * b.row(8 * N - 6) +
                      3.0 * T2(N - 1) * b.row(8 * N - 5) + 4.0 * T3(N - 1) * b.row(8 * N - 4) +
                      5.0 * T4(N - 1) * b.row(8 * N - 3) + 6.0 * T5(N - 1) * b.row(8 * N - 2) +
                      7.0 * T6(N - 1) * b.row(8 * N - 1));

        // negative acceleration
        B2.row(1) = -(2.0 * b.row(8 * N - 6) + 6.0 * T1(N - 1) * b.row(8 * N - 5) +
                      12.0 * T2(N - 1) * b.row(8 * N - 4) + 20.0 * T3(N - 1) * b.row(8 * N - 3) +
                      30.0 * T4(N - 1) * b.row(8 * N - 2) + 42.0 * T5(N - 1) * b.row(8 * N - 1));

        // negative jerk
        B2.row(2) = -(6.0 * b.row(8 * N - 5) + 24.0 * T1(N - 1) * b.row(8 * N - 4) +
                      60.0 * T2(N - 1) * b.row(8 * N - 3) + 120.0 * T3(N - 1) * b.row(8 * N - 2) +
                      210.0 * T4(N - 1) * b.row(8 * N - 1));

        // negative snap
        B2.row(3) = -(24.0 * b.row(8 * N - 4) + 120.0 * T1(N - 1) * b.row(8 * N - 3) +
                      360.0 * T2(N - 1) * b.row(8 * N - 2) + 840.0 * T3(N - 1) * b.row(8 * N - 1));

        gradByTimes(N - 1) = B2.cwiseProduct(adjGrad.block<4, 3>(8 * N - 4, 0)).sum();
        gradByTimes += partialGradByTimes;
    }
};

}

#endif
