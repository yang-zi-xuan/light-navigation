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

// 分段多项式轨迹的数据结构。
// Piece 是单段 D 次多项式，Trajectory 把若干 Piece 按时间首尾相接，
// 由 MINCO 求解后通过 getTrajectory 填充，用于按时间查询位置、速度、加速度和加加速度。
#ifndef TRAJECTORY_HPP
#define TRAJECTORY_HPP

#include <Eigen/Eigen>

#include <iostream>
#include <cmath>
#include <cfloat>
#include <vector>

// 单段多项式轨迹，D 为多项式次数，Freedom 为空间维数。
// 段内时间 t 从 0 开始，有效范围是 [0, duration]，单位 s。
// 系数矩阵 coeffMat 为 Freedom x (D + 1)，按降幂排列：
// 第 0 列是 t^D 的系数，第 D 列是常数项，即段起点位置。
template <int D, int Freedom> class Piece
{
  public:
    // 位置、速度、加速度多项式的系数矩阵类型，同样按降幂排列。
    typedef Eigen::Matrix<double, Freedom, D + 1> CoefficientMat;
    typedef Eigen::Matrix<double, Freedom, D> VelCoefficientMat;
    typedef Eigen::Matrix<double, Freedom, D - 1> AccCoefficientMat;

  private:
    double duration;
    CoefficientMat coeffMat;

  public:
    Piece() = default;

    // dur 为段时长，单位 s；cMat 为位置多项式系数，按降幂排列。
    Piece(double dur, const CoefficientMat &cMat) : duration(dur), coeffMat(cMat) {}

    inline int getDim() const
    {
        return Freedom;
    }

    inline int getDegree() const
    {
        return D;
    }

    inline double getDuration() const
    {
        return duration;
    }

    inline const CoefficientMat &getCoeffMat() const
    {
        return coeffMat;
    }

    // 以下四个函数计算段内时间 t 处的位置、速度、加速度和加加速度。
    // t 不会被限制在 [0, duration] 内，超出范围时按多项式外推。
    // 逐项累加 t 的幂次，第 i 列乘以 t^(D - i) 及对应的求导系数。
    inline Eigen::VectorXd getPos(const double &t) const
    {
        Eigen::VectorXd pos;
        pos.resize(Freedom);
        pos.setZero();
        double tn = 1.0;
        for (int i = D; i >= 0; i--)
        {
            pos += tn * coeffMat.col(i);
            tn *= t;
        }
        return pos;
    }

    inline Eigen::VectorXd getVel(const double &t) const
    {
        Eigen::VectorXd vel;
        vel.resize(Freedom);
        vel.setZero();
        double tn = 1.0;
        int n = 1;
        for (int i = D - 1; i >= 0; i--)
        {
            vel += n * tn * coeffMat.col(i);
            tn *= t;
            n++;
        }
        return vel;
    }

    inline Eigen::VectorXd getAcc(const double &t) const
    {
        Eigen::VectorXd acc;
        acc.resize(Freedom);
        acc.setZero();
        double tn = 1.0;
        int m = 1;
        int n = 2;
        for (int i = D - 2; i >= 0; i--)
        {
            acc += m * n * tn * coeffMat.col(i);
            tn *= t;
            m++;
            n++;
        }
        return acc;
    }

    inline Eigen::VectorXd getJer(const double &t) const
    {
        Eigen::VectorXd jer;
        jer.resize(Freedom);
        jer.setZero();
        double tn = 1.0;
        int l = 1;
        int m = 2;
        int n = 3;
        for (int i = D - 3; i >= 0; i--)
        {
            jer += l * m * n * tn * coeffMat.col(i);
            tn *= t;
            l++;
            m++;
            n++;
        }
        return jer;
    }

    // 以下三个函数返回归一化时间 s = t / duration 下的多项式系数，s 取值 [0, 1]。
    // 位置系数为 coeffMat 的第 i 列乘以 duration^(D - i)。
    inline CoefficientMat normalizePosCoeffMat() const
    {
        CoefficientMat nPosCoeffsMat;
        double t = 1.0;
        for (int i = D; i >= 0; i--)
        {
            nPosCoeffsMat.col(i) = coeffMat.col(i) * t;
            t *= duration;
        }
        return nPosCoeffsMat;
    }

    // 位置对 s 的一阶导数 dp/ds 的系数，数值上等于速度乘以 duration。
    inline VelCoefficientMat normalizeVelCoeffMat() const
    {
        VelCoefficientMat nVelCoeffMat;
        int n = 1;
        double t = duration;
        for (int i = D - 1; i >= 0; i--)
        {
            nVelCoeffMat.col(i) = n * coeffMat.col(i) * t;
            t *= duration;
            n++;
        }
        return nVelCoeffMat;
    }

    // 位置对 s 的二阶导数 d^2p/ds^2 的系数，数值上等于加速度乘以 duration^2。
    inline AccCoefficientMat normalizeAccCoeffMat() const
    {
        AccCoefficientMat nAccCoeffMat;
        int n = 2;
        int m = 1;
        double t = duration * duration;
        for (int i = D - 2; i >= 0; i--)
        {
            nAccCoeffMat.col(i) = n * m * coeffMat.col(i) * t;
            n++;
            m++;
            t *= duration;
        }
        return nAccCoeffMat;
    }
};

// 由多段 Piece 首尾相接组成的轨迹。轨迹时间从第一段起点开始累计，单位 s，
// 第 i 段从前 i 段时长之和的时刻开始，持续该段时长。
template <int D, int Freedom> class Trajectory
{
  private:
    typedef std::vector<Piece<D, Freedom>> Pieces;
    Pieces pieces;

  public:
    Trajectory() = default;

    // 由时长列表和系数矩阵列表构造，两个列表长度不同时只取较短者的长度。
    Trajectory(const std::vector<double> &durs,
               const std::vector<typename Piece<D, Freedom>::CoefficientMat> &cMats)
    {
        int N = std::min(durs.size(), cMats.size());
        pieces.reserve(N);
        for (int i = 0; i < N; i++)
        {
            pieces.emplace_back(durs[i], cMats[i]);
        }
    }

    inline int getPieceNum() const
    {
        return pieces.size();
    }

    // 各段时长，长度为分段数，单位 s。
    inline Eigen::VectorXd getDurations() const
    {
        int N = getPieceNum();
        Eigen::VectorXd durations(N);
        for (int i = 0; i < N; i++)
        {
            durations(i) = pieces[i].getDuration();
        }
        return durations;
    }

    // 全部分段时长之和，单位 s。
    inline double getTotalDuration() const
    {
        int N = getPieceNum();
        double totalDuration = 0.0;
        for (int i = 0; i < N; i++)
        {
            totalDuration += pieces[i].getDuration();
        }
        return totalDuration;
    }

    // 返回各段连接点的位置，Freedom x (N + 1) 矩阵：
    // 第 i 列是第 i 段起点，最后一列是最后一段的终点。轨迹为空时不可调用。
    inline Eigen::MatrixXd getPositions() const
    {
        int N = getPieceNum();
        Eigen::MatrixXd positions(Freedom, N + 1);
        for (int i = 0; i < N; i++)
        {
            positions.col(i) = pieces[i].getCoeffMat().col(D);
        }
        positions.col(N) = pieces[N - 1].getPos(pieces[N - 1].getDuration());
        return positions;
    }

    inline const Piece<D, Freedom> &operator[](int i) const
    {
        return pieces[i];
    }

    inline Piece<D, Freedom> &operator[](int i)
    {
        return pieces[i];
    }

    inline void clear(void)
    {
        pieces.clear();
        return;
    }

    inline typename Pieces::const_iterator begin() const
    {
        return pieces.begin();
    }

    inline typename Pieces::const_iterator end() const
    {
        return pieces.end();
    }

    inline typename Pieces::iterator begin()
    {
        return pieces.begin();
    }

    inline typename Pieces::iterator end()
    {
        return pieces.end();
    }

    inline void reserve(const int &n)
    {
        pieces.reserve(n);
        return;
    }

    inline void emplace_back(const Piece<D, Freedom> &piece)
    {
        pieces.emplace_back(piece);
        return;
    }

    inline void emplace_back(const double &dur,
                             const typename Piece<D, Freedom>::CoefficientMat &cMat)
    {
        pieces.emplace_back(dur, cMat);
        return;
    }

    // 把 traj 的全部分段接到当前轨迹末尾，不检查两条轨迹在连接处是否连续。
    inline void append(const Trajectory<D, Freedom> &traj)
    {
        pieces.insert(pieces.end(), traj.begin(), traj.end());
        return;
    }

    // 把轨迹时间 t 换算为所在分段的序号，并把 t 原地改写为该段内的时间。
    // 恰好落在分段边界的时间归入前一段。t 超过总时长时归入最后一段，
    // 段内时间大于该段时长；t 为负时归入第一段，段内时间为负。两种情况都按多项式外推。
    inline int locatePieceIdx(double &t) const
    {
        int N = getPieceNum();
        int idx;
        double dur;
        for (idx = 0; idx < N && t > (dur = pieces[idx].getDuration()); idx++)
        {
            t -= dur;
        }
        if (idx == N)
        {
            idx--;
            t += pieces[idx].getDuration();
        }
        return idx;
    }

    // 以下四个函数按轨迹时间 t 查询位置、速度、加速度和加加速度，
    // 先由 locatePieceIdx 找到分段，再调用该段对应的函数。
    inline Eigen::VectorXd getPos(double t) const
    {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getPos(t);
    }

    inline Eigen::VectorXd getVel(double t) const
    {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getVel(t);
    }

    inline Eigen::VectorXd getAcc(double t) const
    {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getAcc(t);
    }

    inline Eigen::VectorXd getJer(double t) const
    {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getJer(t);
    }

    // 以下三个函数返回第 juncIdx 个连接点处的位置、速度和加速度。
    // juncIdx 小于分段数时取第 juncIdx 段起点处的值，由常数项、一次项系数和二次项系数的 2 倍
    // 直接得到；等于分段数时取最后一段终点处的值。
    // getJuncPos 的返回类型固定为三维向量，只适用于 Freedom 为 3 的轨迹。
    inline Eigen::Vector3d getJuncPos(int juncIdx) const
    {
        if (juncIdx != getPieceNum())
        {
            return pieces[juncIdx].getCoeffMat().col(D);
        }
        else
        {
            return pieces[juncIdx - 1].getPos(pieces[juncIdx - 1].getDuration());
        }
    }

    inline Eigen::VectorXd getJuncVel(int juncIdx) const
    {
        if (juncIdx != getPieceNum())
        {
            return pieces[juncIdx].getCoeffMat().col(D - 1);
        }
        else
        {
            return pieces[juncIdx - 1].getVel(pieces[juncIdx - 1].getDuration());
        }
    }

    inline Eigen::VectorXd getJuncAcc(int juncIdx) const
    {
        if (juncIdx != getPieceNum())
        {
            return pieces[juncIdx].getCoeffMat().col(D - 2) * 2.0;
        }
        else
        {
            return pieces[juncIdx - 1].getAcc(pieces[juncIdx - 1].getDuration());
        }
    }
};

#endif