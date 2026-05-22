#pragma once

#include <mujoco/mujoco.h>
#include <Eigen/Dense>
#include <useful_math.h>
#include <memory>
#include <utility>
#include "../math/trajectory_generator.h"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/centroidal.hpp"
#include "pinocchio/algorithm/center-of-mass.hpp"
#include "pinocchio/algorithm/aba.hpp"
#include "pinocchio/spatial/explog.hpp"

const int NUM_JOINTS = 6;

class UR5Controller
{

public:

UR5Controller();

void update(const mjModel* m, mjData* d,Eigen::Matrix<double,7,1> x_des);
void updateWithTrajectory(const mjModel* m, mjData* d, const TrajectoryState& desired);
void setTrajectory(std::shared_ptr<TrajectoryGenerator> traj);
void setKp(const Eigen::Matrix<double,6,1>& kp_diag);
void setKd(const Eigen::Matrix<double,6,1>& kd_diag);
std::pair<Eigen::Vector3d, Eigen::Quaterniond> getEndEffectorPose(const Eigen::VectorXd& q,
                                                                  const Eigen::VectorXd& dq);
void predictState(const mjModel* m, mjData* d,
                  Eigen::VectorXd& q_next,
                  Eigen::VectorXd& dq_next,
                  Eigen::VectorXd& ddq_next);

Eigen::VectorXd lowPassFilter(const Eigen::VectorXd& prev,
                              const Eigen::VectorXd& cur,
                              double alpha = 0.2);

// Estimate the norm of joint displacement required to achieve a Cartesian
// displacement `delta_p` from configuration `q`. Returns the norm of
// estimated delta_q, and writes the smallest singular value of the
// translational Jacobian into `sigma_min` (useful to detect singularities).
double estimateJointDisplacementForCartesian(const Eigen::VectorXd& q,
                                             const Eigen::Vector3d& delta_p,
                                             double& sigma_min);

bool evaluateCartesianPathSafety(const Eigen::VectorXd& q_start,
                                 const Eigen::Vector3d& start_pos,
                                 const Eigen::Quaterniond& start_quat,
                                 const Eigen::Vector3d& end_pos,
                                 const Eigen::Quaterniond& end_quat,
                                 int samples,
                                 const mjModel* mj_model,
                                 double& worst_sigma_min,
                                 double& worst_condition_number,
                                 bool& joint_limit_violation,
                                 bool& reachability_violation,
                                 bool& self_collision_violation,
                                 double& min_self_collision_dist,
                                 double& max_step_delta_q,
                                 Eigen::VectorXd* q_end_est = nullptr);

bool isShoulderSingular(const Eigen::VectorXd& q, double& score);
bool isElbowSingular(const Eigen::VectorXd& q, double& score);
bool isWristSingular(const Eigen::VectorXd& q, double& score);
bool isBoundarySingular(const Eigen::VectorXd& q, double& score, int& joint_index);
private:

pinocchio::Model model;
pinocchio::Data data;


int ee_frame;
Eigen::Matrix<double,6,1> dx_prev;
Eigen::Matrix<double,6,6> Kp;
Eigen::Matrix<double,6,6> Kd;
std::shared_ptr<TrajectoryGenerator> current_trajectory_;
double trajectory_start_time_;
bool tracking_enabled_;
Eigen::VectorXd tau_prev = Eigen::VectorXd::Zero(NUM_JOINTS);
double max_dtau = 0.05;
};

