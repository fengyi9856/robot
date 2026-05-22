#include "controller.hpp"
#include <limits>

Eigen::Matrix<double,6,1> poseError(const Eigen::Matrix3d& R_des,
                                    const Eigen::Vector3d& p_des,
                                    const Eigen::Matrix3d& R_cur,
                                    const Eigen::Vector3d& p_cur) {
    pinocchio::SE3 M_des(R_des, p_des);
    pinocchio::SE3 M_cur(R_cur, p_cur);
    auto err6 = pinocchio::log6(M_cur.actInv(M_des));

    Eigen::Matrix<double,6,1> err;
    err.head<3>() = err6.linear();
    err.tail<3>() = err6.angular();
    return err;
}

UR5Controller::UR5Controller()
{
    pinocchio::urdf::buildModel("/home/fy/ros2Project/src/ctrl_ros2/model/rm_description/urdf/rm_65.urdf", model);
    data = pinocchio::Data(model);

    ee_frame = model.getFrameId("Link6");


    dx_prev = Eigen::Matrix<double,NUM_JOINTS,1>::Zero();
    tracking_enabled_ = false;
    trajectory_start_time_ = 0.0;
}

void UR5Controller::setKp(const Eigen::Matrix<double,6,1>& kp_diag)
{
    Kp = kp_diag.asDiagonal();
}

void UR5Controller::setKd(const Eigen::Matrix<double,6,1>& kd_diag)
{
    Kd = kd_diag.asDiagonal();
}

void UR5Controller::update(const mjModel* m, mjData* d, Eigen::Matrix<double,7,1> x_des)
{
    Eigen::VectorXd q(NUM_JOINTS), dq(NUM_JOINTS);
    for(int i=0;i<NUM_JOINTS;i++){
        q[i] = d->qpos[i];
        dq[i] = d->qvel[i];
    }
    Eigen::Matrix3d R_des;
    R_des = Eigen::Quaterniond(x_des(6), x_des(3), x_des(4), x_des(5)).toRotationMatrix();
    pinocchio::forwardKinematics(model,data,q,dq);
    pinocchio::updateFramePlacements(model,data);

    Eigen::Matrix3d R = data.oMf[ee_frame].rotation();
    Eigen::Vector3d p = data.oMf[ee_frame].translation();


    Eigen::Matrix<double,6,1> err = poseError(R_des, x_des.head<3>(), R, p);

    Eigen::Matrix<double,6,6> J;
    pinocchio::computeFrameJacobian(model,data,q,ee_frame,pinocchio::LOCAL_WORLD_ALIGNED,J);
    Eigen::Matrix<double,6,1> dx = J*dq;
    dx = lowPassFilter(dx_prev, dx, 0.3);
    dx_prev = dx;

    pinocchio::computeMinverse(model, data, q);
    data.Minv.triangularView<Eigen::Lower>() = data.Minv.transpose().triangularView<Eigen::Lower>();
    Eigen::MatrixXd Minv = data.Minv;

    Eigen::Matrix<double,6,1> F = (Kp*err - Kd*dx);
    double Fmax = 50.0;

    for(int i=0;i<6;i++)
    {
        F[i] = std::clamp(F[i], -Fmax, Fmax);
    }
    pinocchio::nonLinearEffects(model,data,q,dq);
    Eigen::VectorXd tau = data.nle ;
    Eigen::VectorXd dtau = tau - tau_prev;

    for(int i=0;i<NUM_JOINTS;i++){
        if (dtau[i] > max_dtau) dtau[i] = max_dtau;
        if (dtau[i] < -max_dtau) dtau[i] = -max_dtau;
    }

    tau = tau_prev + dtau;
    tau_prev = tau;
    double tau_max[NUM_JOINTS] = {60, 60, 30, 10, 10, 10};
    for(int i=0;i<NUM_JOINTS;i++){
        if (tau[i] > tau_max[i]) tau[i] = tau_max[i];
        if (tau[i] < -tau_max[i]) tau[i] = -tau_max[i];
        d->ctrl[i] = tau[i];
    }

}

Eigen::VectorXd UR5Controller::lowPassFilter(const Eigen::VectorXd& prev,
                              const Eigen::VectorXd& cur,
                              double alpha)
{
    return alpha * cur + (1.0 - alpha) * prev;
}

void UR5Controller::predictState(const mjModel* m, mjData* d,
                  Eigen::VectorXd& q_next,
                  Eigen::VectorXd& dq_next,
                  Eigen::VectorXd& ddq_next)
{
    int n = 6; 

    double dt = m->opt.timestep;

    Eigen::VectorXd q(n), dq(n), ddq(n);

    for(int i = 0; i < n; i++)
    {
        q[i]   = d->qpos[i];
        dq[i]  = d->qvel[i];
        ddq[i] = d->qacc[i];
    }

    static Eigen::VectorXd ddq_prev = Eigen::VectorXd::Zero(n);
    ddq = lowPassFilter(ddq_prev, ddq, 0.2);
    ddq_prev = ddq;

    Eigen::MatrixXd A(2*n, 2*n);
    Eigen::MatrixXd B(2*n, n);

    A.setZero();
    B.setZero();


    A.block(0, 0, n, n) = Eigen::MatrixXd::Identity(n, n);
    A.block(0, n, n, n) = dt * Eigen::MatrixXd::Identity(n, n);
    A.block(n, n, n, n) = Eigen::MatrixXd::Identity(n, n);


    B.block(0, 0, n, n) = 0.5 * dt * dt * Eigen::MatrixXd::Identity(n, n);
    B.block(n, 0, n, n) = dt * Eigen::MatrixXd::Identity(n, n);

    // 状态拼接
    Eigen::VectorXd x(2*n);
    x << q, dq;

    // 下一时刻状态
    Eigen::VectorXd x_next = A * x + B * ddq;

    q_next  = x_next.segment(0, n);
    dq_next = x_next.segment(n, n);
    ddq_next = ddq;

}

std::pair<Eigen::Vector3d, Eigen::Quaterniond> UR5Controller::getEndEffectorPose(const Eigen::VectorXd& q,
                                                                                 const Eigen::VectorXd& dq) {
    pinocchio::forwardKinematics(model, data, q, dq);
    pinocchio::updateFramePlacements(model, data);

    Eigen::Vector3d position = data.oMf[ee_frame].translation();
    Eigen::Quaterniond quaternion(data.oMf[ee_frame].rotation());
    quaternion.normalize();  // Ensure quaternion is normalized
    return {position, quaternion};
}

static Eigen::MatrixXd dampedPseudoInverse(const Eigen::MatrixXd& J, double lambda) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::VectorXd s = svd.singularValues();
    int k = static_cast<int>(s.size());
    Eigen::MatrixXd inv_sigma = Eigen::MatrixXd::Zero(k, k);
    for (int i = 0; i < k; ++i) {
        inv_sigma(i, i) = s(i) / (s(i) * s(i) + lambda * lambda);
    }
    return svd.matrixV() * inv_sigma * svd.matrixU().transpose();
}

double UR5Controller::estimateJointDisplacementForCartesian(const Eigen::VectorXd& q,
                                                             const Eigen::Vector3d& delta_p,
                                                             double& sigma_min) {
    // Forward kinematics to ensure data is up-to-date
    pinocchio::forwardKinematics(model, data, q, Eigen::VectorXd::Zero(NUM_JOINTS));
    pinocchio::updateFramePlacements(model, data);

    // Compute frame Jacobian (6xN)
    Eigen::Matrix<double,6,6> J_full;
    pinocchio::computeFrameJacobian(model, data, q, ee_frame, pinocchio::LOCAL_WORLD_ALIGNED, J_full);

    // Use translational part (3xN)
    Eigen::MatrixXd J = J_full.block(0, 0, 3, NUM_JOINTS);

    // SVD-based pseudoinverse with damping for better conditioning
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::VectorXd s = svd.singularValues();
    if (s.size() > 0) sigma_min = s.minCoeff(); else sigma_min = 0.0;

    const double lambda = 1e-2;
    Eigen::MatrixXd J_pinv = dampedPseudoInverse(J, lambda);

    Eigen::VectorXd delta_q = J_pinv * delta_p;
    return delta_q.norm();
}

bool UR5Controller::isShoulderSingular(const Eigen::VectorXd& q, double& score) {
    pinocchio::forwardKinematics(model, data, q, Eigen::VectorXd::Zero(NUM_JOINTS));
    pinocchio::updateFramePlacements(model, data);
    Eigen::Matrix<double,6,6> J;
    pinocchio::computeFrameJacobian(model, data, q, ee_frame, pinocchio::LOCAL_WORLD_ALIGNED, J);
    Eigen::MatrixXd J_shoulder = J.block(0, 0, 3, 3);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_shoulder, Eigen::ComputeThinU | Eigen::ComputeThinV);
    score = svd.singularValues().minCoeff();
    return score < 0.15;
}

bool UR5Controller::isElbowSingular(const Eigen::VectorXd& q, double& score) {
    pinocchio::forwardKinematics(model, data, q, Eigen::VectorXd::Zero(NUM_JOINTS));
    pinocchio::updateFramePlacements(model, data);
    Eigen::Matrix<double,6,6> J;
    pinocchio::computeFrameJacobian(model, data, q, ee_frame, pinocchio::LOCAL_WORLD_ALIGNED, J);
    // Elbow singularity is approximated by the 3-4-5 joint subchain behavior.
    Eigen::MatrixXd J_elbow = J.block(0, 1, 3, 3);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_elbow, Eigen::ComputeThinU | Eigen::ComputeThinV);
    score = svd.singularValues().minCoeff();
    return score < 0.12;
}

bool UR5Controller::isWristSingular(const Eigen::VectorXd& q, double& score) {
    pinocchio::forwardKinematics(model, data, q, Eigen::VectorXd::Zero(NUM_JOINTS));
    pinocchio::updateFramePlacements(model, data);
    Eigen::Matrix<double,6,6> J;
    pinocchio::computeFrameJacobian(model, data, q, ee_frame, pinocchio::LOCAL_WORLD_ALIGNED, J);
    Eigen::MatrixXd J_wrist = J.block(3, 3, 3, 3);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_wrist, Eigen::ComputeThinU | Eigen::ComputeThinV);
    score = svd.singularValues().minCoeff();
    return score < 0.10;
}

bool UR5Controller::isBoundarySingular(const Eigen::VectorXd& q, double& score, int& joint_index) {
    joint_index = -1;
    score = 1.0;
    if (model.lowerPositionLimit.size() != NUM_JOINTS || model.upperPositionLimit.size() != NUM_JOINTS) {
        return false;
    }
    const double limit_margin = 0.12;
    for (int i = 0; i < NUM_JOINTS; ++i) {
        double lower_gap = q[i] - model.lowerPositionLimit[i];
        double upper_gap = model.upperPositionLimit[i] - q[i];
        double min_gap = std::min(lower_gap, upper_gap);
        if (min_gap < score) {
            score = min_gap;
            joint_index = i;
        }
    }
    return score < limit_margin;
}

static bool isRobotGeom(const mjModel* model, int geom_id)
{
    return geom_id >= 0 && geom_id < model->ngeom && model->geom_bodyid[geom_id] > 0;
}

bool UR5Controller::evaluateCartesianPathSafety(const Eigen::VectorXd& q_start,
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
                                                Eigen::VectorXd* q_end_est) {
    Eigen::VectorXd q_est = q_start;
    double singularity_threshold = 0.08;
    double max_step_norm = 0.25;
    double joint_limit_margin = 0.08;

    worst_sigma_min = std::numeric_limits<double>::infinity();
    worst_condition_number = 0.0;
    joint_limit_violation = false;
    reachability_violation = false;
    self_collision_violation = false;
    min_self_collision_dist = std::numeric_limits<double>::infinity();
    max_step_delta_q = 0.0;

    mjData* temp_data = mj_makeData(mj_model);

    for (int i = 1; i <= samples; ++i) {
        double alpha = static_cast<double>(i) / static_cast<double>(samples);
        Eigen::Vector3d target_pos = start_pos + alpha * (end_pos - start_pos);
        Eigen::Quaterniond target_quat = start_quat.slerp(alpha, end_quat);

        pinocchio::forwardKinematics(model, data, q_est, Eigen::VectorXd::Zero(NUM_JOINTS));
        pinocchio::updateFramePlacements(model, data);

        Eigen::Vector3d current_pos = data.oMf[ee_frame].translation();
        Eigen::Quaterniond current_quat(data.oMf[ee_frame].rotation());

        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, NUM_JOINTS);
        pinocchio::computeFrameJacobian(model, data, q_est, ee_frame, pinocchio::LOCAL_WORLD_ALIGNED, J);
        Eigen::JacobiSVD<Eigen::MatrixXd> svd_full(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
        Eigen::VectorXd s_full = svd_full.singularValues();
        double sigma_min = s_full.minCoeff();
        double sigma_max = s_full.maxCoeff();
        double condition = (sigma_min > 1e-9) ? (sigma_max / sigma_min) : std::numeric_limits<double>::infinity();

        worst_sigma_min = std::min(worst_sigma_min, sigma_min);
        worst_condition_number = std::max(worst_condition_number, condition);
        if (sigma_min < singularity_threshold) {
            reachability_violation = true;
        }

        Eigen::Vector3d delta_p = target_pos - current_pos;
        Eigen::Quaterniond dq_quat = current_quat.conjugate() * target_quat;
        if (dq_quat.w() < 0.0) {
            dq_quat.coeffs() = -dq_quat.coeffs();
        }
        Eigen::AngleAxisd aa(dq_quat);
        Eigen::Vector3d delta_phi = Eigen::Vector3d::Zero();
        if (std::abs(aa.angle()) > 1e-6) {
            delta_phi = aa.axis() * aa.angle();
        }

        Eigen::Matrix<double,6,1> x_err;
        x_err.head<3>() = delta_p;
        const double orientation_weight = 0.25;
        x_err.tail<3>() = delta_phi * orientation_weight;

        Eigen::VectorXd inv_s = s_full;
        const double eps = 1e-6;
        for (int j = 0; j < inv_s.size(); ++j) {
            if (inv_s(j) > eps) {
                inv_s(j) = 1.0 / inv_s(j);
            } else {
                inv_s(j) = 0.0;
            }
        }
        Eigen::MatrixXd J_pinv = dampedPseudoInverse(J, 1e-2);
        Eigen::VectorXd dq = J_pinv * x_err;
        double dq_norm = dq.norm();
        max_step_delta_q = std::max(max_step_delta_q, dq_norm);
        if (dq_norm > max_step_norm) {
            reachability_violation = true;
            dq *= (max_step_norm / dq_norm);
        }

        q_est += dq;

        if (temp_data) {
            for (int j = 0; j < mj_model->nq && j < NUM_JOINTS; ++j) {
                temp_data->qpos[j] = q_est[j];
                temp_data->qvel[j] = 0.0;
            }
            mj_forward(mj_model, temp_data);
            mj_collision(mj_model, temp_data);
            for (int c = 0; c < temp_data->ncon; ++c) {
                int geom1 = temp_data->contact[c].geom1;
                int geom2 = temp_data->contact[c].geom2;
                if (!isRobotGeom(mj_model, geom1) || !isRobotGeom(mj_model, geom2)) {
                    continue;
                }
                if (mj_model->geom_bodyid[geom1] == mj_model->geom_bodyid[geom2]) {
                    continue;
                }
                min_self_collision_dist = std::min(min_self_collision_dist,
                                                  static_cast<double>(temp_data->contact[c].dist));
                if (temp_data->contact[c].dist < 0.0) {
                    self_collision_violation = true;
                }
            }
            if (self_collision_violation) {
                mj_deleteData(temp_data);
                return false;
            }
        }

        for (int j = 0; j < NUM_JOINTS; ++j) {
            if (q_est[j] < model.lowerPositionLimit[j] ||
                q_est[j] > model.upperPositionLimit[j]) {
                joint_limit_violation = true;
                break;
            }
            if (q_est[j] < model.lowerPositionLimit[j] + joint_limit_margin ||
                q_est[j] > model.upperPositionLimit[j] - joint_limit_margin) {
                joint_limit_violation = true;
                break;
            }
        }

        if (joint_limit_violation || reachability_violation) {
            if (temp_data) mj_deleteData(temp_data);
            return false;
        }
    }

    if (q_end_est) {
        *q_end_est = q_est;
    }
    if (temp_data) {
        mj_deleteData(temp_data);
    }
    return true;
}

void UR5Controller::setTrajectory(std::shared_ptr<TrajectoryGenerator> traj) {
    current_trajectory_ = traj;
    tracking_enabled_ = (traj != nullptr);
    trajectory_start_time_ = 0.0;  // Will be set when trajectory starts
}

void UR5Controller::updateWithTrajectory(const mjModel* m, mjData* d, const TrajectoryState& desired) {
    Eigen::VectorXd q(NUM_JOINTS), dq(NUM_JOINTS);
    for(int i=0;i<NUM_JOINTS;i++){
        q[i] = d->qpos[i];
        dq[i] = d->qvel[i];
    }

    // Convert desired quaternion to rotation matrix
    Eigen::Matrix3d R_des = desired.quaternion.toRotationMatrix();

    pinocchio::forwardKinematics(model,data,q,dq);
    pinocchio::updateFramePlacements(model,data);

    Eigen::Matrix3d R = data.oMf[ee_frame].rotation();
    Eigen::Vector3d p = data.oMf[ee_frame].translation();

    Eigen::Matrix<double,6,1> err = poseError(R_des, desired.position, R, p);

    Eigen::Matrix<double,6,6> J;
    pinocchio::computeFrameJacobian(model,data,q,ee_frame,pinocchio::LOCAL_WORLD_ALIGNED,J);
    Eigen::Matrix<double,6,1> dx = J*dq;
    dx = lowPassFilter(dx_prev, dx, 0.3);
    dx_prev = dx;

    pinocchio::computeMinverse(model, data, q);
    data.Minv.triangularView<Eigen::Lower>() = data.Minv.transpose().triangularView<Eigen::Lower>();
    Eigen::MatrixXd Minv = data.Minv;

    // Feedforward terms from trajectory
    Eigen::Matrix<double,6,1> dx_des;
    dx_des.head(3) = desired.velocity;
    dx_des.tail(3) = desired.angular_velocity;

    Eigen::Matrix<double,6,1> ddx_des;
    ddx_des.head(3) = desired.acceleration;
    ddx_des.tail(3) = Eigen::Vector3d::Zero();  // Angular acceleration not computed yet

    Eigen::Matrix<double,6,1> F = (Kp*err + Kd*(dx_des-dx));
    double Fmax = 50.0;

    for(int i=0;i<6;i++)
    {
        F[i] = std::clamp(F[i], -Fmax, Fmax);
    }
    pinocchio::nonLinearEffects(model,data,q,dq);
    Eigen::VectorXd tau = data.nle + J.transpose()*F+1*dq;
    Eigen::VectorXd dtau = tau - tau_prev;

    for(int i=0;i<NUM_JOINTS;i++){
        if (dtau[i] > max_dtau) dtau[i] = max_dtau;
        if (dtau[i] < -max_dtau) dtau[i] = -max_dtau;
    }

    tau = tau_prev + dtau;
    tau_prev = tau;
    double tau_max[NUM_JOINTS] = {60, 60, 30, 10, 10, 10};
    for(int i=0;i<NUM_JOINTS;i++){
        if (tau[i] > tau_max[i]) tau[i] = tau_max[i];
        if (tau[i] < -tau_max[i]) tau[i] = -tau_max[i];
        d->ctrl[i] = tau[i];
    }
}