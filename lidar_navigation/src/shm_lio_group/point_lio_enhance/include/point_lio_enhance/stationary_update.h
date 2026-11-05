#pragma once

#include "common_lib.h"
#include <Eigen/Cholesky>

namespace g1_lio
{
// The caller must authorize the G1 stationary-motion prior independently of the
// filter velocity. Quiet IMU alone does not observe constant translation.
// World position and yaw have no absolute observation.
// This observes only zero world velocity, zero world acceleration and zero body
// angular rate. Raw IMU samples remain observations of h_model_IMU_output only.
inline bool applyStationaryUpdate(state_output &state, Eigen::Matrix<double, 30, 30> &covariance,
                                  double velocity_std = 0.05, double acceleration_std = 0.10,
                                  double angular_rate_std = 0.015)
{
    using Matrix30 = Eigen::Matrix<double, 30, 30>;
    using Matrix9 = Eigen::Matrix<double, 9, 9>;
    using Vector30 = Eigen::Matrix<double, 30, 1>;
    if (!covariance.allFinite() ||
        !state.rot.matrix().allFinite() || !state.gravity.allFinite() || state.gravity.norm() < 1e-6 ||
        !state.vel.allFinite() || !state.acc.allFinite() || !state.omg.allFinite() ||
        !state.ba.allFinite() || !state.bg.allFinite() ||
        !std::isfinite(velocity_std) || velocity_std <= 0 ||
        !std::isfinite(acceleration_std) || acceleration_std <= 0 ||
        !std::isfinite(angular_rate_std) || angular_rate_std <= 0) return false;

    Eigen::Matrix<double, 9, 30> H = Eigen::Matrix<double, 9, 30>::Zero();
    Eigen::Matrix<double, 9, 1> residual;
    H.block<3, 3>(0, 12).setIdentity();
    H.block<3, 3>(3, 18).setIdentity();
    H.block<3, 3>(6, 15).setIdentity();
    residual.segment<3>(0) = -state.vel;
    residual.segment<3>(3) = -state.acc;
    residual.segment<3>(6) = -state.omg;

    const Eigen::Vector3d gravity_body = state.rot.transpose() * (-state.gravity);
    Matrix9 noise = Matrix9::Zero();
    noise.diagonal().segment<3>(0).setConstant(velocity_std * velocity_std);
    noise.diagonal().segment<3>(3).setConstant(acceleration_std * acceleration_std);
    noise.diagonal().segment<3>(6).setConstant(angular_rate_std * angular_rate_std);

    const Matrix30 prior = 0.5 * (covariance + covariance.transpose());
    const Matrix9 innovation_cov = H * prior * H.transpose() + noise;
    Eigen::LDLT<Matrix9> solve(innovation_cov);
    if (solve.info() != Eigen::Success || (solve.vectorD().array() <= 0).any()) return false;
    Eigen::Matrix<double, 30, 9> gain = solve.solve(H * prior).transpose();
    // Preserve the map anchor, configured gravity and rigid extrinsics. Biases
    // remain estimated states: their IMU-induced cross-covariances transfer the
    // zero-acceleration/zero-rate prior into bias and tilt corrections.
    gain.block<3, 9>(0, 0).setZero();
    gain.block<6, 9>(6, 0).setZero();
    gain.block<3, 9>(21, 0).setZero();
    // Cross-covariance may correct tilt, but stationarity supplies no absolute
    // yaw reference. Remove the local rotation about the world vertical.
    const Eigen::Vector3d vertical = gravity_body.normalized();
    gain.block<3, 9>(3, 0) =
        ((Eigen::Matrix3d::Identity() - vertical * vertical.transpose()) *
         gain.block<3, 9>(3, 0)).eval();
    const Vector30 correction = gain * residual;
    if (!correction.allFinite()) return false;

    const Matrix30 identity_minus_gain = Matrix30::Identity() - gain * H;
    Matrix30 updated = identity_minus_gain * prior * identity_minus_gain.transpose() +
                       gain * noise * gain.transpose(); // Joseph form remains PSD with restricted gain.
    Eigen::Matrix3d skew;
    skew << SKEW_SYM_MATRX(correction.segment<3>(3));
    const Eigen::Matrix3d retract = Eigen::Matrix3d::Identity() - 0.5 * skew;
    updated.block<3, 30>(3, 0) = (retract * updated.block<3, 30>(3, 0)).eval();
    updated.block<30, 3>(0, 3) = (updated.block<30, 3>(0, 3) * retract.transpose()).eval();
    updated = (0.5 * (updated + updated.transpose())).eval();
    if (!updated.allFinite() || Eigen::LLT<Matrix30>(updated).info() != Eigen::Success) return false;
    state_output candidate = state;
    candidate.boxplus(correction);
    if (!candidate.rot.matrix().allFinite() || !candidate.vel.allFinite() ||
        !candidate.acc.allFinite() || !candidate.omg.allFinite() ||
        !candidate.ba.allFinite() || !candidate.bg.allFinite() ||
        !candidate.pos.allFinite()) return false;
    state = candidate;
    covariance = updated;
    return true;
}
} // namespace g1_lio
