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

#ifndef GCOPTER_HPP
#define GCOPTER_HPP
#include <limits>

#include "gcopter/minco.hpp"
#include "gcopter/lbfgs.hpp"
#include "gcopter/traj_representation.hpp"
#include "gcopter/sdf_map.hpp"

#include <Eigen/Eigen>
#include "chrono"

#include <cmath>
#include <cfloat>
#include <iostream>
#include <vector>
#include <limits>

namespace gcopter
{
enum OptimizaStage
{
    PRE_OPTIMIZATION,
    POST_OPTIMIZATION,
};

class GCOPTER_PolytopeSFC
{
  public:
    MincoTraj_Params trajParams_output_pre;
    MincoTraj_Params trajParams_output;

  private:
    minco::MINCO_S3NU minco;
    FlatTrajData flat_traj;

    std::shared_ptr<sdf_map::SDFMap> sdfMap;

    int optimizeSteps;
    OptimizaStage stage;

    double rho;
    Eigen::Matrix<double, 2, 3> headPVA;
    Eigen::Matrix<double, 2, 3> tailPVA;

    int pieceN;

    int spatialDim;
    int temporalDim;

    double smoothEps;
    int integralRes;
    Eigen::VectorXd magnitudeBd;
    Eigen::VectorXd penaltyWt;

    Eigen::Matrix2Xd points;
    Eigen::Matrix2Xd init_points;
    Eigen::VectorXd sdf_values;
    Eigen::VectorXd times;
    Eigen::Matrix2Xd gradByPoints;
    Eigen::VectorXd gradByTimes;
    Eigen::MatrixX2d partialGradByCoeffs;
    Eigen::VectorXd partialGradByTimes;

  private:
    static inline void forwardT(const Eigen::VectorXd &tau, Eigen::VectorXd &T)
    {
        const int sizeTau = tau.size();
        T.resize(sizeTau);
        for (int i = 0; i < sizeTau; i++)
        {
            T(i) = tau(i) > 0.0 ? ((0.5 * tau(i) + 1.0) * tau(i) + 1.0)
                                : 1.0 / ((0.5 * tau(i) - 1.0) * tau(i) + 1.0);
        }
        return;
    }

    // 将T转换为tau（无约束空间）
    template <typename EIGENVEC>
    static inline void backwardT(const Eigen::VectorXd &T, EIGENVEC &tau)
    {
        const int sizeT = T.size();
        tau.resize(sizeT);
        for (int i = 0; i < sizeT; i++)
        {
            tau(i) = T(i) > 1.0 ? (sqrt(2.0 * T(i) - 1.0) - 1.0) : (1.0 - sqrt(2.0 / T(i) - 1.0));
        }

        return;
    }

    template <typename EIGENVEC>
    static inline void backwardGradT(const Eigen::VectorXd &tau, const Eigen::VectorXd &gradT,
                                     EIGENVEC &gradTau)
    {
        const int sizeTau = tau.size();
        gradTau.resize(sizeTau);
        double denSqrt;
        for (int i = 0; i < sizeTau; i++)
        {
            if (tau(i) > 0)
            {
                gradTau(i) = gradT(i) * (tau(i) + 1.0);
            }
            else
            {
                denSqrt = (0.5 * tau(i) - 1.0) * tau(i) + 1.0;
                gradTau(i) = gradT(i) * (1.0 - tau(i)) / (denSqrt * denSqrt);
            }
        }

        return;
    }

    static inline bool smoothedL1(const double &x, const double &mu, double &f, double &df)
    {
        if (x < 0.0)
        {
            return false;
        }
        else if (x > mu)
        {
            f = x - 0.5 * mu;
            df = 1.0;
            return true;
        }
        else
        {
            const double xdmu = x / mu;
            const double sqrxdmu = xdmu * xdmu;
            const double mumxd2 = mu - 0.5 * x;
            f = mumxd2 * sqrxdmu * xdmu;
            df = sqrxdmu * ((-0.5) * xdmu + 3.0 * mumxd2 / mu);
            return true;
        }
    }

    // magnitudeBounds = [v_max, acc_max, sdf_safe_dis]^T
    // penaltyWeights =  [pos_weight, vel_weight, acc_weight, time_weight, path_weight]^T
    static inline void
    attachPenaltyFunctional(const OptimizaStage &stage, const Eigen::VectorXd &T,
                            const Eigen::MatrixX2d &coeffs, const Eigen::Matrix2Xd &init_points_,
                            Eigen::VectorXd &sdf_values, const double &smoothFactor,
                            const int &integralResolution, const Eigen::VectorXd &magnitudeBounds,
                            const Eigen::VectorXd &penaltyWeights,
                            std::shared_ptr<sdf_map::SDFMap> sdfMap, double &cost,
                            Eigen::VectorXd &gradT, Eigen::MatrixX2d &gradC)
    {
        const double velSqrMax = magnitudeBounds(0) * magnitudeBounds(0);
        const double accSqrMax = magnitudeBounds(1) * magnitudeBounds(1);
        const double sdfSafeDis = magnitudeBounds(2);

        const double weightPos = penaltyWeights(0);
        const double weightVel = penaltyWeights(1);
        const double weightAcc = penaltyWeights(2);

        const double weightTime = penaltyWeights(3);
        const double weightPath = penaltyWeights(4);

        Eigen::Vector2d pos, vel, acc, jer, sna;
        Eigen::Vector2d totalGradPos, totalGradVel, totalGradAcc, totalGradJer;
        Eigen::Vector2d gradPos, gradVel, gradAcc;

        double step, alpha;
        double s1, s2, s3, s4, s5;
        Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
        double violaPos, violaVel, violaAcc;
        double violaPosPenaD, violaVelPenaD, violaAccPenaD;
        double violaPosPena, violaVelPena, violaAccPena;
        double node, pena;

        const int pieceNum = T.size();
        double average_time = T.mean();

        const double integralFrac = 1.0 / integralResolution;
        for (int i = 0; i < pieceNum; i++)
        {
            const Eigen::Matrix<double, 6, 2> &c = coeffs.block<6, 2>(i * 6, 0);
            step = T(i) * integralFrac;
            for (int j = 0; j < integralResolution; j++)
            {
                s1 = j * step;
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
                beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0,
                beta3(4) = 24.0 * s1, beta3(5) = 60.0 * s2;
                beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0,
                beta4(5) = 120.0 * s1;
                pos = c.transpose() * beta0;
                vel = c.transpose() * beta1;
                acc = c.transpose() * beta2;
                jer = c.transpose() * beta3;
                sna = c.transpose() * beta4;

                violaVel = vel.squaredNorm() - velSqrMax;
                violaAcc = acc.squaredNorm() - accSqrMax;

                gradPos.setZero(), gradVel.setZero(), gradAcc.setZero();
                pena = 0.0;

                Eigen::Vector2d bpt, gradBpt;
                bpt << pos(0), pos(1);
                gradBpt.setZero();
                // double sdf_value = sdfMap->getDistWithGradBilinear(bpt, gradBpt, sdfSafeDis);
                double sdf_value = sdfMap->getDistWithGradQuadratic(bpt, gradBpt, sdfSafeDis);
                sdf_values(i * integralResolution + j) = sdf_value;
                violaPos = -sdf_value + sdfSafeDis;
                // if(violaPos > 0.0 && gradBpt.norm() > 0.0)
                // {
                //     Eigen::Vector2d vel_Dir = vel.head(2).normalized();
                //     Eigen::Vector2d gradPos2D = gradBpt;
                //     // violaPos = violaPos * std::sqrt(1 - pow(gradBpt.normalized().dot(vel_Dir), 2));
                //     if(violaPos / (- sdf_value + sdfSafeDis) > 1e-2 && smoothedL1(violaPos , smoothFactor, violaPosPena, violaPosPenaD))
                //     {
                //         gradPos2D -= gradPos2D.dot(vel_Dir) * vel_Dir;
                //         // gradPos2D.normalize();
                //         gradPos(0) += - weightPos * violaPosPenaD * gradPos2D(0);
                //         gradPos(1) += - weightPos * violaPosPenaD * gradPos2D(1);
                //         pena += weightPos * violaPosPena;
                //     }
                // }
                if (violaPos > 0.0 && gradBpt.norm() > 0.0)
                {
                    // 归一化 violaPos，使其在典型违反区间内大于1，三次方会放大惩罚
                    double scaledViolaPos = 1.5 * violaPos / sdfSafeDis;
                    if (stage == PRE_OPTIMIZATION)
                    {
                        Eigen::Vector2d gradPos2D = gradBpt;
                        if (smoothedL1(scaledViolaPos * scaledViolaPos * scaledViolaPos,
                                       smoothFactor, violaPosPena, violaPosPenaD))
                        {
                            // 梯度链式法则：d(scaledViolaPos³)/d(pos) = 3*scaledViolaPos² * (1/sdfSafeDis) * d(violaPos)/d(pos)
                            double gradScale = 3.0 * scaledViolaPos * scaledViolaPos / sdfSafeDis;
                            gradPos(0) += -weightPos * violaPosPenaD * gradPos2D(0) * gradScale;
                            gradPos(1) += -weightPos * violaPosPenaD * gradPos2D(1) * gradScale;
                            pena += weightPos * violaPosPena;
                        }
                    }
                    else
                    {
                        Eigen::Vector2d vel_Dir = vel.head(2).normalized();
                        Eigen::Vector2d gradPos2D = gradBpt;

                        Eigen::Vector2d gradPos2D_ = gradBpt - gradBpt.dot(vel_Dir) * vel_Dir;
                        double step_sdf_value = sdfMap->getDistWithGradBilinear(
                            bpt + gradPos2D_.normalized() * sdfMap->getScale());
                        double increase_percent = (step_sdf_value - sdf_value) / sdfMap->getScale();

                        if (increase_percent < 0.5)
                        {
                            violaPos = sdfMap->getScale() * std::sqrt(gradPos2D_.norm());
                            gradPos2D = gradPos2D_;
                        }
                        else
                        {
                            gradPos2D = gradPos2D_.normalized();
                        }

                        // Post-optimization 也使用归一化的 scaledViolaPos
                        double scaledViolaPos_post = violaPos / sdfSafeDis;
                        if (smoothedL1(scaledViolaPos_post * scaledViolaPos_post *
                                           scaledViolaPos_post,
                                       smoothFactor, violaPosPena, violaPosPenaD))
                        {
                            double gradScale =
                                3.0 * scaledViolaPos_post * scaledViolaPos_post / sdfSafeDis;
                            gradPos(0) += -weightPos * violaPosPenaD * gradPos2D(0) * gradScale;
                            gradPos(1) += -weightPos * violaPosPenaD * gradPos2D(1) * gradScale;
                            pena += weightPos * violaPosPena;
                        }
                    }
                }

                if (smoothedL1(violaVel, smoothFactor, violaVelPena, violaVelPenaD))
                {
                    gradVel += weightVel * violaVelPenaD * 2.0 * vel;
                    pena += weightVel * violaVelPena;
                }

                if (smoothedL1(violaAcc, smoothFactor, violaAccPena, violaAccPenaD))
                {
                    gradAcc += weightAcc * violaAccPenaD * 2.0 * acc;
                    pena += weightAcc * violaAccPena;
                }

                totalGradPos = gradPos;
                totalGradVel = gradVel;
                totalGradAcc = gradAcc;
                totalGradJer.setZero();

                // node = (j == 0 || j == integralResolution) ? 0.5 : 1.0;
                node = 1.0;
                alpha = j * integralFrac;
                gradC.block<6, 2>(i * 6, 0) +=
                    (beta0 * totalGradPos.transpose() + beta1 * totalGradVel.transpose() +
                     beta2 * totalGradAcc.transpose() + beta3 * totalGradJer.transpose()) *
                    node * step;
                gradT(i) += (totalGradPos.dot(vel) + totalGradVel.dot(acc) + totalGradAcc.dot(jer) +
                             totalGradJer.dot(sna)) *
                            alpha * node * step;
                cost += node * step * pena;
            }

            if (stage == PRE_OPTIMIZATION)
            {
                double mean_time_lowBound_ = 0.9, mean_time_upBound_ = 1.1;
                if (T[i] < average_time * mean_time_lowBound_)
                {
                    cost += weightTime * pow((T[i] - average_time * mean_time_lowBound_), 2);
                    gradT(i) += 2 * weightTime * (T[i] - average_time * mean_time_lowBound_);
                }
                else if (T[i] > average_time * mean_time_upBound_)
                {
                    cost += weightTime * pow((T[i] - average_time * mean_time_upBound_), 2);
                    gradT(i) += 2 * weightTime * (T[i] - average_time * mean_time_upBound_);
                }
            }
            else
            {
                // Path point constraint
                if (i != 0)
                {
                    beta0(0) = 1.0, beta0(1) = 0.0, beta0(2) = 0.0, beta0(3) = 0.0, beta0(4) = 0.0,
                    beta0(5) = 0.0;
                    pos = c.transpose() * beta0;

                    Eigen::Vector2d innertPos = Eigen::Vector2d(pos(0), pos(1));
                    Eigen::Vector2d init_innertPos =
                        Eigen::Vector2d(init_points_(0, i - 1), init_points_(1, i - 1));
                    violaPos = (innertPos - init_innertPos).norm();
                    if (smoothedL1(violaPos, smoothFactor, violaPosPena, violaPosPenaD))
                    {
                        gradPos = -weightPath * violaPosPenaD * 2.0 * (innertPos - init_innertPos);
                        gradC.block<6, 2>(i * 6, 0) += (beta0 * gradPos.transpose());
                        cost += weightPath * violaPosPena;
                    }
                }
            }
        }

        return;
    }

    static inline double costFunctional(void *ptr, const Eigen::VectorXd &x, Eigen::VectorXd &g)
    {
        GCOPTER_PolytopeSFC &obj = *(GCOPTER_PolytopeSFC *)ptr;
        obj.optimizeSteps++;
        const int dimTau = obj.temporalDim;
        const int dimXi = obj.spatialDim;
        const double weightT = obj.rho;
        Eigen::Map<const Eigen::VectorXd> tau(x.data(), dimTau);
        Eigen::Map<const Eigen::Matrix2Xd> xi(x.data() + dimTau, 2, dimXi);

        Eigen::Map<Eigen::VectorXd> gradTau(g.data(), dimTau);
        Eigen::Map<Eigen::Matrix2Xd> gradXi(g.data() + dimTau, 2, dimXi);

        forwardT(tau, obj.times);
        obj.points = xi;

        double cost;
        obj.minco.setParameters(obj.points, obj.times);
        obj.minco.getEnergy(cost);
        obj.minco.getEnergyPartialGradByCoeffs(obj.partialGradByCoeffs);
        obj.minco.getEnergyPartialGradByTimes(obj.partialGradByTimes);

        attachPenaltyFunctional(obj.stage, obj.times, obj.minco.getCoeffs(), obj.init_points,
                                obj.sdf_values, obj.smoothEps, obj.integralRes, obj.magnitudeBd,
                                obj.penaltyWt, obj.sdfMap, cost, obj.partialGradByTimes,
                                obj.partialGradByCoeffs);

        obj.minco.propogateGrad(obj.partialGradByCoeffs, obj.partialGradByTimes, obj.gradByPoints,
                                obj.gradByTimes);

        cost += weightT * obj.times.sum();
        obj.gradByTimes.array() += weightT;

        backwardGradT(tau, obj.gradByTimes, gradTau);
        gradXi = obj.gradByPoints;

        return cost;
    }

  public:
    void reSampleTraj(const minco::MINCO_S3NU &minco, const Eigen::Matrix2Xd &points_in,
                      const Eigen::VectorXd &times_in, Eigen::Matrix2Xd &points_out,
                      Eigen::VectorXd &times_out);

    // magnitudeBounds = [v_max, acc_max, sdf_safe_dis]^T
    // penaltyWeights = [pos_weight, vel_weight, acc_weight, time_weight, path_weight]^T
    inline bool setup(const double &timeWeight, const FlatTrajData &_flat_traj,
                      std::shared_ptr<sdf_map::SDFMap> _sdfMap, const double &smoothingFactor,
                      const int &integralResolution, const Eigen::VectorXd &magnitudeBounds,
                      const Eigen::VectorXd &penaltyWeights)
    {
        // Reject invalid seeds before MINCO allocation or optimization. A false
        // result leaves the caller's accepted trajectories available for reuse.
        if (_flat_traj.UnOccupied_times.size() !=
                static_cast<int>(_flat_traj.UnOccupied_traj_pts.size()) + 1 ||
            !_flat_traj.UnOccupied_times.allFinite() ||
            (_flat_traj.UnOccupied_times.array() <= 0.0).any() ||
            !_flat_traj.start_state.allFinite() || !_flat_traj.final_state.allFinite())
            return false;
        for (const auto &point : _flat_traj.UnOccupied_traj_pts)
            if (!point.allFinite()) return false;
        rho = timeWeight;
        sdfMap = _sdfMap;

        // 计算运行时间
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();

        smoothEps = smoothingFactor;
        integralRes = integralResolution;
        magnitudeBd = magnitudeBounds;
        penaltyWt = penaltyWeights;

        this->flat_traj = _flat_traj;

        headPVA = this->flat_traj.start_state.topRows<2>();
        tailPVA = this->flat_traj.final_state.topRows<2>();

        pieceN = this->flat_traj.UnOccupied_traj_pts.size() + 1;
        temporalDim = pieceN;
        spatialDim = temporalDim - 1;

        // Setup for MINCO_S3NU, FlatnessMap, and L-BFGS solver
        minco.setConditions(headPVA, tailPVA, pieceN);
        trajParams_output.setConditions(headPVA, tailPVA, pieceN);
        trajParams_output_pre.setConditions(headPVA, tailPVA, pieceN);

        // Allocate temp variables
        points.resize(2, pieceN - 1);
        times.resize(pieceN);
        gradByPoints.resize(2, pieceN - 1);
        gradByTimes.resize(pieceN);
        partialGradByCoeffs.resize(6 * pieceN, 2);
        partialGradByTimes.resize(pieceN);
        sdf_values.resize(pieceN * integralRes);

        return true;
    }

    inline double optimize(Trajectory<5, 2> &traj_pre, Trajectory<5, 2> &traj_post,
                           lbfgs::lbfgs_parameter_t &lbfgs_params, bool isPreOptimization = true,
                           bool *succeeded = nullptr)
    {
        if (succeeded) *succeeded = false;
        // temporalDim = pieceN（分段数量）, spatialDim = ?
        Eigen::VectorXd x(temporalDim + 2 * spatialDim);
        Eigen::Map<Eigen::VectorXd> tau(x.data(), temporalDim);
        Eigen::Map<Eigen::Matrix2Xd> xi(x.data() + temporalDim, 2, spatialDim);

        points.resize(2, spatialDim);
        init_points.resize(2, spatialDim);
        sdf_values.resize(pieceN * integralRes);
        for (size_t i = 0; i < flat_traj.UnOccupied_traj_pts.size(); i++)
        {
            points.col(i) = flat_traj.UnOccupied_traj_pts[i].head(2);
            init_points.col(i) = flat_traj.UnOccupied_traj_pts[i].head(2);
        }
        times.resize(temporalDim);
        times.setOnes();
        // times *= flat_traj.UnOccupied_initT;
        times = flat_traj.UnOccupied_times;
        sdf_values.setZero();

        double minCostFunctional = std::numeric_limits<double>::infinity();
        int ret;

        if (isPreOptimization)
        {
            backwardT(times, tau);
            xi = points;

            std::cout << "start Pre - optimization" << std::endl;
            optimizeSteps = 0;
            stage = PRE_OPTIMIZATION;
            auto time_pre_start = std::chrono::steady_clock::now();
            ret = lbfgs::lbfgs_optimize(x, minCostFunctional, &GCOPTER_PolytopeSFC::costFunctional,
                                        nullptr, nullptr, this, lbfgs_params);
            auto time_pre_end = std::chrono::steady_clock::now();
            std::cout << "Optimization Steps: " << optimizeSteps << std::endl;
            std::cout << "Time cost pre-optimization: "
                      << std::chrono::duration_cast<std::chrono::duration<double>>(time_pre_end -
                                                                                   time_pre_start)
                             .count()
                      << " seconds." << std::endl;
            if (ret < 0)
            {
                std::cout << "Optimization Failed: " << lbfgs::lbfgs_strerror(ret) << std::endl;
                if (succeeded) return minCostFunctional;
            }
            forwardT(tau, times);
            points = xi;
            minco.setParameters(points, times);
            minco.getTrajectory(traj_pre);
            trajParams_output_pre.setParameters(points, times);
        }

        std::cout << std::endl;
        std::cout << "start Post - optimization" << std::endl;

        backwardT(times, tau);
        xi = points;

        rho *= 10.0;

        optimizeSteps = 0;
        stage = POST_OPTIMIZATION;
        auto time_post_start = std::chrono::steady_clock::now();
        ret = lbfgs::lbfgs_optimize(x, minCostFunctional, &GCOPTER_PolytopeSFC::costFunctional,
                                    nullptr, nullptr, this, lbfgs_params);
        auto time_post_end = std::chrono::steady_clock::now();
        std::cout << "Time cost post-optimization: "
                  << std::chrono::duration_cast<std::chrono::duration<double>>(time_post_end -
                                                                               time_post_start)
                         .count()
                  << " seconds." << std::endl;

        // std::cout << "Optimization Steps: " << optimizeSteps << std::endl;
        // std::cout << "final cost: " << minCostFunctional << std::endl;
        // std::cout << "time total: " << times.sum() << std::endl;

        if (ret < 0)
        {
            std::cout << "Optimization Failed: " << lbfgs::lbfgs_strerror(ret) << std::endl;
            if (succeeded) return minCostFunctional;
        }

        forwardT(tau, times);
        points = xi;
        minco.setParameters(points, times);
        minco.getTrajectory(traj_post);

        // // print sdf_values
        // std::cout << "sdf_values: ";
        // for (int i = 0; i < sdf_values.size(); i++)
        // {
        //     std::cout << ", " << sdf_values(i);
        // }
        // std::cout << std::endl;

        trajParams_output.setParameters(points, times);

        // CONVERGENCE, STOP and monitor CANCELED are nonnegative accepted exits
        // in the bundled solver. Negative errors do not produce a candidate
        // when the caller requests the explicit result contract.
        if (succeeded) *succeeded = std::isfinite(minCostFunctional) && x.allFinite() &&
            times.allFinite() && (times.array() > 0.0).all() && points.allFinite();

        return minCostFunctional;
    }
};

}

#endif
