#include "point_lio_enhance/lidar_correction.h"
#include "utils/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace
{
using Matrix21 = Eigen::Matrix<double, 21, 21>;
using Vector21 = Eigen::Matrix<double, 21, 1>;
using Matrix30 = Eigen::Matrix<double, 30, 30>;
using Vector30 = Eigen::Matrix<double, 30, 1>;

Matrix21 tunnelProjection()
{
    Matrix21 result = Matrix21::Identity();
    const Eigen::Matrix3d strong = Eigen::Vector3d(0.0, 1.0, 1.0).asDiagonal();
    for (const int offset : {0, 12, 18}) result.block<3, 3>(offset, offset) = strong;
    return result;
}

TEST(LidarCorrection, IdentityPreservesInformationAndResidualVector)
{
    Matrix21 information = Matrix21::Identity() * 4.0;
    Vector21 vector = Vector21::Ones();
    const Matrix21 identity = Matrix21::Identity();
    ASSERT_TRUE(g1_lio::projectLidarInformation(information, vector, identity));
    EXPECT_TRUE(information.isApprox(Matrix21::Identity() * 4.0, 1e-12));
    EXPECT_TRUE(vector.isOnes());
}

TEST(LidarCorrection, ProjectionRemovesWeakSensitivityAndMatchesProjectedJacobian)
{
    Eigen::Matrix<double, 8, 21> H;
    for (int row = 0; row < 8; ++row)
        for (int col = 0; col < 21; ++col) H(row, col) = std::cos(row + col * 0.33);
    const Eigen::Matrix<double, 8, 1> residual = Eigen::Matrix<double, 8, 1>::Ones();
    Matrix21 information = H.transpose() * H;
    Vector21 vector = H.transpose() * residual;
    const Matrix21 projection = tunnelProjection();
    ASSERT_TRUE(g1_lio::projectLidarInformation(information, vector, projection));
    const Eigen::Matrix<double, 8, 21> effective_H = H * projection.transpose();
    EXPECT_TRUE(information.isApprox(effective_H.transpose() * effective_H, 1e-12));
    EXPECT_TRUE(vector.isApprox(effective_H.transpose() * residual, 1e-12));
    for (const int axis : {0, 12, 18})
    {
        EXPECT_TRUE(information.row(axis).isZero());
        EXPECT_TRUE(information.col(axis).isZero());
        EXPECT_DOUBLE_EQ(vector(axis), 0.0);
    }
}

TEST(LidarCorrection, InvalidProjectionLeavesBothInputsUntouched)
{
    Matrix21 information = Matrix21::Identity() * 4.0;
    Vector21 vector = Vector21::Ones();
    Matrix21 projection = tunnelProjection();
    projection(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(g1_lio::projectLidarInformation(information, vector, projection));
    EXPECT_TRUE(information.isApprox(Matrix21::Identity() * 4.0, 0.0));
    EXPECT_TRUE(vector.isOnes());
}

TEST(LidarHuber, PreservesSmallResidualAndBoundsLargeResidualInfluence)
{
    EXPECT_DOUBLE_EQ(g1_lio::lidarHuberWeight(0.0, 0.1), 1.0);
    EXPECT_DOUBLE_EQ(g1_lio::lidarHuberWeight(0.05, 0.1), 1.0);
    EXPECT_DOUBLE_EQ(g1_lio::lidarHuberWeight(-0.1, 0.1), 1.0);
    EXPECT_NEAR(g1_lio::lidarHuberWeight(1.0, 0.1), 0.1, 1e-12);
    EXPECT_NEAR(g1_lio::lidarHuberWeight(-10.0, 0.1) * -10.0, -0.1, 1e-12);
    EXPECT_DOUBLE_EQ(g1_lio::lidarHuberWeight(std::numeric_limits<double>::infinity(), 0.1), 0.0);
    EXPECT_DOUBLE_EQ(g1_lio::lidarHuberWeight(0.1, 0.0), 0.0);
}

// Exercise the actual ESEKF information update. Identity retraction gives a direct
// oracle for joint mean/covariance changes, including indirect bias correction.
struct LinearState
{
    using scalar = double;
    enum { DOF = 30, DIM = 30 };
    Vector30 value = Vector30::Zero();
    void build_S2_state() {}
    void build_SO3_state() {}
    void build_vect_state() {}
    void build_SEN_state() {}
    void boxplus(const Vector30 &delta) { value += delta; }
    void boxminus(Vector30 &result, const LinearState &other) const { result = value - other.value; }
};
bool invalid_information = false;
Vector30 process(LinearState &, const LinearState &, const double &) { return Vector30::Zero(); }
Matrix30 transition(LinearState &, const LinearState &, const double &) { return Matrix30::Identity(); }
Matrix30 noise(const double &) { return Matrix30::Zero(); }
void retract(Vector30 &, Matrix30 &) {}
void observation(LinearState &, esekfom::dyn_share_modified<double> &data)
{
    data.valid = true;
    data.H_T_R_inv_H.setZero();
    data.H_T_R_inv_z.setZero();
    for (const int axis : {0, 1, 3, 15})
    {
        data.H_T_R_inv_H(axis, axis) = invalid_information ? -2.0 : 4.0;
        data.H_T_R_inv_z(axis) = 1.0;
    }
    data.valid = g1_lio::projectLidarInformation(data.H_T_R_inv_H,
                                               data.H_T_R_inv_z, tunnelProjection());
}

TEST(LidarEkf, ActualUpdateRemovesWeakInformationAndRetainsJointBiasResponse)
{
    invalid_information = false;
    esekfom::esekf<LinearState, 30, LinearState> filter;
    filter.init_dyn_share_modified_3h(process, transition, noise, retract,
                                     observation, observation, observation);
    filter.P_(1, 24) = filter.P_(24, 1) = 0.4;
    ASSERT_TRUE(filter.update_iterated_dyn_share_modified());
    EXPECT_DOUBLE_EQ(filter.x_.value(0), 0.0);
    EXPECT_NEAR(filter.P_(0, 0), 1.0, 1e-12);
    EXPECT_NEAR(filter.x_.value(1), 0.2, 1e-12);
    EXPECT_NEAR(filter.P_(1, 1), 0.2, 1e-12);
    EXPECT_NEAR(filter.x_.value(3), 0.2, 1e-12);
    EXPECT_NEAR(filter.x_.value(15), 0.2, 1e-12);
    // No direct bias column exists. The valid position/bias prior correlation
    // still produces gain 0.4/(1+0.25) and a consistent variance reduction.
    EXPECT_NEAR(filter.x_.value(24), 0.08, 1e-12);
    EXPECT_NEAR(filter.P_(24, 24), 0.872, 1e-12);
    EXPECT_NEAR(filter.P_(1, 24), 0.08, 1e-12);
    EXPECT_EQ(Eigen::LLT<Matrix30>(filter.P_).info(), Eigen::Success);
}

TEST(LidarEkf, FailedPosteriorLltCannotPartiallyChangeStateOrCovariance)
{
    invalid_information = true;
    esekfom::esekf<LinearState, 30, LinearState> filter;
    filter.init_dyn_share_modified_3h(process, transition, noise, retract,
                                     observation, observation, observation);
    filter.x_.value.setConstant(3.0);
    EXPECT_FALSE(filter.update_iterated_dyn_share_modified());
    EXPECT_TRUE(filter.x_.value.isConstant(3.0));
    EXPECT_TRUE(filter.P_.isIdentity());
    invalid_information = false;
}
} // namespace
