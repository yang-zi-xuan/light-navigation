#ifndef Estimator_H
#define Estimator_H

#include "common_lib.h"
#include "point_lio_enhance/parameters.h"
#include "point_lio_enhance/stationary_update.h"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
// #include <ikd-Tree/ikd_Tree.h>
#include <pcl/io/pcd_io.h>
#include <unordered_set>
#include <cstdint>

extern PointCloudXYZI::Ptr normvec; //(new PointCloudXYZI(100000, 1));
extern std::vector<int> time_seq;
extern PointCloudXYZI::Ptr feats_down_body;  //(new PointCloudXYZI());
extern PointCloudXYZI::Ptr feats_down_world; //(new PointCloudXYZI());
extern std::vector<PointVector> Nearest_Points;
extern std::shared_ptr<OctVoxMapType> octvox_; // localmap in octvox
extern std::vector<float> pointSearchSqDis;
extern int effct_feat_num;
// Per-scan geometry attempts and accepted plane fits, reduced from TBB locals.
extern std::uint64_t plane_fit_attempts, plane_fit_accepted;
// Sum of accepted world-frame plane-normal information over the current scan.
extern Eigen::Matrix3d lidar_translation_information;
// Full scan pose information, both translation and rotation expressed in world axes.
extern Eigen::Matrix<double, 6, 6> lidar_pose_information;
// Previous complete scan governs every batch in the current scan. The projector
// is in world XYZ. Translation and rotation have independent strong subspaces.
// They restrict observation columns; nuisance states retain joint Kalman updates.
// Unavailable rotational geometry must leave its projector zero.
extern bool lidar_degenerate;
extern Eigen::Matrix3d lidar_strong_translation_projection;
extern Eigen::Matrix3d lidar_strong_rotation_projection_world;
extern double lidar_huber_delta_m;
extern int k;
extern int idx;
extern V3D angvel_avr, acc_avr, acc_avr_norm;
extern V3D chassis_vel_avr, chassis_angvel_avr;
extern int feats_down_size;
// extern std::vector<Eigen::Vector3d> normvec_holder;
// A_wrt_B means pose of frame A expressed in frame B:
//   p_B = R_A_wrt_B * p_A + T_A_wrt_B
extern V3D Lidar_T_wrt_IMU; //(Zero3d);
extern M3D Lidar_R_wrt_IMU; //(Eye3d);
extern V3D IMU_T_wrt_Lidar; //(Zero3d);
extern M3D IMU_R_wrt_Lidar; //(Eye3d);
// Vehicle 即 base_link，与雷达、IMU 刚性连接。
extern V3D IMU_T_wrt_Vehicle;   //(Zero3d);
extern M3D IMU_R_wrt_Vehicle;   //(Eye3d);
extern V3D Vehicle_T_wrt_IMU;   //(Zero3d);
extern M3D Vehicle_R_wrt_IMU;   //(Eye3d);
extern V3D Lidar_T_wrt_Vehicle; //(Zero3d);
extern M3D Lidar_R_wrt_Vehicle; //(Eye3d);
extern double G_m_s2;
extern input_ikfom input_in;
extern double batch_TimeBase_ms;

Eigen::Matrix<double, 30, 30> process_noise_cov_output(const double &dt);

Eigen::Matrix<double, 30, 1> get_f_output(state_output &s, const input_ikfom &in, const double &dt);

Eigen::Matrix<double, 30, 30> df_dx_output(state_output &s, const input_ikfom &in,
                                           const double &dt);

void h_model_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data);

void h_model_IMU_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data);

void h_model_Vel_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data);

void retract_P(Eigen::Matrix<double, 30, 1> &error_state, Eigen::Matrix<double, 30, 30> &P);

void pointBodyToWorld(PointType const *const pi, PointType *const po);

void pointBodyToWorld_TimeTransform(PointType const *const pi, PointType *const po,
                                    double point_time, double time_base);

#endif
