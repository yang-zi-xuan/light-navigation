/*
 *  Copyright (c) 2019--2023, The University of Hong Kong
 *  All rights reserved.
 *
 *  Author: Dongjiao HE <hdj65822@connect.hku.hk>
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Universitaet Bremen nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef ESEKFOM_EKF_HPP
#define ESEKFOM_EKF_HPP


#include <vector>
#include <cstdlib>

#include <boost/bind/bind.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <Eigen/Eigen>
#include <Eigen/Sparse>

#include "../mtk/types/vect.hpp"
#include "../mtk/types/SOn.hpp"
#include "../mtk/types/S2.hpp"
#include "../mtk/types/SEn.hpp"
#include "../mtk/startIdx.hpp"
#include "../mtk/build_manifold.hpp"
#include "util.hpp"

namespace esekfom {

using namespace Eigen;

template<typename T>
struct dyn_share_modified
{
	bool valid;
	bool converge;
	int effect_feat_num;
	Eigen::Matrix<T, 21, 21> H_T_R_inv_H;  // Sigma 矩阵增益 (Hessian)
    Eigen::Matrix<T, 21, 1>  H_T_R_inv_z;  // 信息向量增益
	Eigen::Matrix<T, Eigen::Dynamic, 1> z_IMU;
	Eigen::Matrix<T, Eigen::Dynamic, 1> R_IMU;
	Eigen::Matrix<T, Eigen::Dynamic, 30> h_x_IMU;
	Eigen::Matrix<T, Eigen::Dynamic, 1> z_VEL;
	Eigen::Matrix<T, Eigen::Dynamic, 1> R_VEL;
	Eigen::Matrix<T, Eigen::Dynamic, 30> h_x_VEL;
};

template<typename state, int process_noise_dof, typename input = state, typename measurement=state, int measurement_noise_dof=0>
class esekf{

	typedef esekf self;
	enum{
		n = state::DOF, m = state::DIM, l = measurement::DOF
	};

public:
	
	typedef typename state::scalar scalar_type;
	typedef Matrix<scalar_type, n, n> cov;
	typedef Matrix<scalar_type, m, n> cov_;
	typedef SparseMatrix<scalar_type> spMt;
	typedef Matrix<scalar_type, n, 1> vectorized_state;
	typedef Matrix<scalar_type, m, 1> flatted_state;
	typedef flatted_state processModel(state &, const input &, const double &);
	typedef Matrix<scalar_type, n, n> processNoiseModel(const double &);
	typedef Eigen::Matrix<scalar_type, m, n> processMatrix1(state &, const input &, const double &);
	typedef Eigen::Matrix<scalar_type, m, process_noise_dof> processMatrix2(state &, const input &);
	typedef Eigen::Matrix<scalar_type, process_noise_dof, process_noise_dof> processnoisecovariance(const double &);

	typedef void measurementModel_retractor(Eigen::Matrix<scalar_type, n, 1> &, Eigen::Matrix<scalar_type, n, n> &);
	typedef void measurementModel_dyn_share_modified_cov(state &, Eigen::Matrix3d, Eigen::Matrix3d, dyn_share_modified<scalar_type> &);
	typedef void measurementModel_dyn_share_modified(state &, dyn_share_modified<scalar_type> &);
	typedef Eigen::Matrix<scalar_type ,l, n> measurementMatrix1(state &);
	typedef Eigen::Matrix<scalar_type , Eigen::Dynamic, n> measurementMatrix1_dyn(state &);
	typedef Eigen::Matrix<scalar_type ,l, measurement_noise_dof> measurementMatrix2(state &);
	typedef Eigen::Matrix<scalar_type ,Eigen::Dynamic, Eigen::Dynamic> measurementMatrix2_dyn(state &);
	typedef Eigen::Matrix<scalar_type, measurement_noise_dof, measurement_noise_dof> measurementnoisecovariance;
	typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> measurementnoisecovariance_dyn;

	esekf(const state &x = state(),
		const cov  &P = cov::Identity()): x_(x), P_(P){};
	
	void init_dyn_share_modified_3h(
				processModel f_in, processMatrix1 f_x_in, processnoisecovariance Q_in,
				measurementModel_retractor P_retractor_in,
				measurementModel_dyn_share_modified h_dyn_share_in1,
				measurementModel_dyn_share_modified h_dyn_share_in2, measurementModel_dyn_share_modified h_dyn_share_in3)
	{
		f = f_in;
		f_x = f_x_in;
		Q = Q_in;
		// f_w = f_w_in;
		P_retractor = P_retractor_in;
		h_dyn_share_modified_1 = h_dyn_share_in1;
		h_dyn_share_modified_2 = h_dyn_share_in2;
		h_dyn_share_modified_3 = h_dyn_share_in3;
		maximum_iter = 1;
		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
		x_.build_SEN_state();
	}

	// iterated error state EKF propogation
	void predict(double &dt, const input &i_in, bool predict_state, bool prop_cov){
		if (predict_state && prop_cov){
			flatted_state f_ = f(x_, i_in, dt);
			cov_ f_x_ = f_x(x_, i_in, dt);

			x_.oplus(f_);
			P_ = f_x_ * P_ * (f_x_).transpose() + Q(dt);
			return;
		}
		
		if (predict_state)
		{
			flatted_state f_ = f(x_, i_in, dt);
			x_.oplus(f_);
		}

		if (prop_cov)
		{
			cov_ f_x_ = f_x(x_, i_in, dt);

			P_ = f_x_ * P_ * (f_x_).transpose() + Q(dt);
		}
	}

	bool update_iterated_dyn_share_modified() {
		dyn_share_modified<scalar_type> dyn_share;
		
		const int meas_dim = 21; 

		dyn_share.valid = true;
		
		h_dyn_share_modified_1(x_, dyn_share);
		
		if(!dyn_share.valid) {
			return false;
		}
		
		const Matrix<scalar_type, n, n> I_n = Matrix<scalar_type, n, n>::Identity();
		Eigen::LDLT<Matrix<scalar_type, n, n>> ldlt_P(P_);
		Matrix<scalar_type, n, n> P_inv;
		if (ldlt_P.info() == Eigen::Success) {
			P_inv = ldlt_P.solve(I_n);
		} else {
			P_inv = P_.inverse();
		}

		P_inv.template block<meas_dim, meas_dim>(0, 0) += dyn_share.H_T_R_inv_H;
		P_inv = scalar_type(0.5) * (P_inv + P_inv.transpose());

		Eigen::LDLT<Matrix<scalar_type, n, n>> ldlt_P_inv(P_inv);
		Matrix<scalar_type, n, n> P_new;
		if (ldlt_P_inv.info() == Eigen::Success) {
			P_new = ldlt_P_inv.solve(I_n);
		} else {
			P_new = P_inv.inverse();
		}
		P_new = scalar_type(0.5) * (P_new + P_new.transpose());

		Matrix<scalar_type, n, 1> dx_;
		dx_.noalias() = P_new.template block<n, meas_dim>(0, 0) * dyn_share.H_T_R_inv_z;

		x_.boxplus(dx_);
		P_ = P_new;
		P_retractor(dx_, P_);

		return true;
	}
	
	void update_iterated_dyn_share_IMU() {
		dyn_share_modified<scalar_type> dyn_share;
		dyn_share.valid = true;
		h_dyn_share_modified_2(x_, dyn_share);

		if (dyn_share.z_IMU.rows() == 6) {
			const Matrix<scalar_type, 6, 1> z6 = dyn_share.z_IMU;
			const Matrix<scalar_type, 6, 30> H6 = dyn_share.h_x_IMU;
			Matrix<scalar_type, 30, 6> PHT6;
			PHT6.noalias() = P_ * H6.transpose();
			Matrix<scalar_type, 6, 6> S6;
			S6.noalias() = H6 * PHT6;
			S6.diagonal() += dyn_share.R_IMU;
			S6 = scalar_type(0.5) * (S6 + S6.transpose());
			Eigen::LDLT<Matrix<scalar_type, 6, 6>> ldlt_S6(S6);
			Matrix<scalar_type, 30, 6> K6;
			if (ldlt_S6.info() == Eigen::Success) {
				K6 = ldlt_S6.solve(PHT6.transpose()).transpose();
			} else {
				K6.noalias() = PHT6 * S6.inverse();
			}
			Matrix<scalar_type, 30, 1> dx_;
			dx_.noalias() = K6 * z6;
			x_.boxplus(dx_);
			P_.noalias() -= K6 * PHT6.transpose();
			P_ = scalar_type(0.5) * (P_ + P_.transpose());
			P_retractor(dx_, P_);
			return;
		}

		Matrix<scalar_type, Eigen::Dynamic, 1> z = dyn_share.z_IMU;
		Matrix<scalar_type, Eigen::Dynamic, 30> H = dyn_share.h_x_IMU;
		Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> R = dyn_share.R_IMU.asDiagonal();

		Matrix<scalar_type, 30, Eigen::Dynamic> PHT = P_ * H.transpose();
		Matrix<scalar_type, Eigen::Dynamic, 30> HP = H * P_;
		Matrix<scalar_type, 30, Eigen::Dynamic> K = PHT * (H * PHT + R).inverse();

		Matrix<scalar_type, 30, 1> dx_ = K * z;

		x_.boxplus(dx_);
		P_ -= K * HP;
		P_retractor(dx_, P_);

		return;
	}

	bool update_iterated_dyn_share_VEL(){
		dyn_share_modified<scalar_type> dyn_share;
		dyn_share.valid = true;
		h_dyn_share_modified_3(x_, dyn_share);
		if (!dyn_share.valid) {
			return false;
		}

		Matrix<scalar_type, Eigen::Dynamic, 1> z = dyn_share.z_VEL;
		Matrix<scalar_type, Eigen::Dynamic, 30> H = dyn_share.h_x_VEL;
		Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> R = dyn_share.R_VEL.asDiagonal();

		Matrix<scalar_type, 30, Eigen::Dynamic> PHT = P_ * H.transpose();
		Matrix<scalar_type, Eigen::Dynamic, 30> HP = H * P_;
		Matrix<scalar_type, 30, Eigen::Dynamic> K = PHT * (H * PHT + R).inverse();

		Matrix<scalar_type, 30, 1> dx_ = K * z;

		x_.boxplus(dx_);
		P_ -= K * HP;
		P_retractor(dx_, P_);

		return true;
	}
	
	void change_x(state &input_state)
	{
		x_ = input_state;

		if((!x_.vect_state.size())&&(!x_.SO3_state.size())&&(!x_.S2_state.size())&&(!x_.SEN_state.size()))
		{
			x_.build_S2_state();
			x_.build_SO3_state();
			x_.build_vect_state();
			x_.build_SEN_state();
		}
	}

	void change_P(cov &input_cov)
	{
		P_ = input_cov;
	}

	const state& get_x() const {
		return x_;
	}
	const cov& get_P() const {
		return P_;
	}
	cov P_;
	state x_;
private:
	measurement m_;
	spMt l_;
	spMt f_x_1;
	spMt f_x_2;
	cov F_x1 = cov::Identity();
	cov F_x2 = cov::Identity();
	cov L_ = cov::Identity();

	processModel *f;
	processMatrix1 *f_x;
	processMatrix2 *f_w;
	processnoisecovariance *Q;

	measurementMatrix1 *h_x;
	measurementMatrix2 *h_v;

	measurementMatrix1_dyn *h_x_dyn;
	measurementMatrix2_dyn *h_v_dyn;

	measurementModel_dyn_share_modified *h_dyn_share_modified_1;
	measurementModel_dyn_share_modified *h_dyn_share_modified_2;
	measurementModel_dyn_share_modified *h_dyn_share_modified_3;
	measurementModel_retractor *P_retractor;

	int maximum_iter = 0;
	scalar_type limit[n];
	
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace esekfom

#endif //  ESEKFOM_EKF_HPP
