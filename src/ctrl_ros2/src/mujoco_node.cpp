#include "mujoco_node.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <algorithm>
#include <tuple>
#include <vector>

MujocoNode::MujocoNode()
: Node("mujoco_ros2_node")
, active_trajectory_index_(0)
, trajectory_active_(false)
, self_collision_warning_sent_(false)
{
    RCLCPP_INFO(this->get_logger(), "Starting MuJoCo ROS2 Node...");

    // 加载 MuJoCo 模型
    char error[1000] = "Could not load model";
    mj_model_ = mj_loadXML("/home/fy/ros2Project/src/ctrl_ros2/model/scene.xml", nullptr, error, 1000);
    if (!mj_model_) {
        RCLCPP_FATAL(this->get_logger(), "Failed to load MuJoCo model: %s", error);
        throw std::runtime_error("MuJoCo model loading failed");
    }
    mj_data_ = mj_makeData(mj_model_);
    if (!mj_data_) {
        RCLCPP_FATAL(this->get_logger(), "Failed to create MuJoCo data");
        mj_deleteModel(mj_model_);
        throw std::runtime_error("MuJoCo data creation failed");
    }

    // 初始化 UI
    uiController_ = std::make_unique<UIctr>(mj_model_, mj_data_);
    uiController_->iniGLFW();
    uiController_->enableTracking();
    uiController_->createWindow("ROS2 MuJoCo Demo", false);

    // 控制器
    f_controller_ = std::make_unique<UR5Controller>();

    // 默认期望末端位姿：使用当前末端执行器姿态，避免启动时产生大幅度控制指令导致仿真不稳定
    {
        Eigen::VectorXd q(NUM_JOINTS), dq(NUM_JOINTS);
        for (int i = 0; i < NUM_JOINTS; ++i) {
            q[i] = mj_data_->qpos[i];
            dq[i] = mj_data_->qvel[i];
        }
        auto [current_pos, current_quat] = f_controller_->getEndEffectorPose(q, dq);
        x_d_.head<3>() = current_pos;
        x_d_(3) = current_quat.x();
        x_d_(4) = current_quat.y();
        x_d_(5) = current_quat.z();
        x_d_(6) = current_quat.w();
    }

    // 发布关节状态
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    
    // 发布力矩状态
    torque_pub_ = this->create_publisher<ctrl_ros2::msg::TorqueState>("torque_state", 10);

    // 订阅外部期望位姿
    command_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
        "desired_pose", 10,
        std::bind(&MujocoNode::commandCallback, this, std::placeholders::_1)
    );

    // Controller PD parameters (从配置文件读取)
    this->declare_parameter<std::vector<int>>("controller.Kp");
    this->declare_parameter<std::vector<int>>("controller.Kd");
    auto kp_param = this->get_parameter("controller.Kp").as_integer_array();
    auto kd_param = this->get_parameter("controller.Kd").as_integer_array();
    if (kp_param.size() == NUM_JOINTS) {
        Eigen::Matrix<double,NUM_JOINTS,1> kp_diag;
        for (int i = 0; i < NUM_JOINTS; ++i) kp_diag[i] = static_cast<double>(kp_param[i]);
        f_controller_->setKp(kp_diag);
    }
    if (kd_param.size() == NUM_JOINTS) {
        Eigen::Matrix<double,NUM_JOINTS,1> kd_diag;
        for (int i = 0; i < NUM_JOINTS; ++i) kd_diag[i] = static_cast<double>(kd_param[i]);
        f_controller_->setKd(kd_diag);
    }

    auto parameter_callback_handle = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          result.reason = "success";
          for (const auto &p : params) {
              if (p.get_name() == "controller.Kp") {
                  if (p.get_type() != rclcpp::PARAMETER_INTEGER_ARRAY || p.as_integer_array().size() != NUM_JOINTS) {
                      result.successful = false;
                      result.reason = "controller.Kp must be an integer array of size 6";
                      return result;
                  }
                  Eigen::Matrix<double,NUM_JOINTS,1> kp_diag;
                  for (int i = 0; i < NUM_JOINTS; ++i) kp_diag[i] = static_cast<double>(p.as_integer_array()[i]);
                  f_controller_->setKp(kp_diag);
              } else if (p.get_name() == "controller.Kd") {
                  if (p.get_type() != rclcpp::PARAMETER_INTEGER_ARRAY || p.as_integer_array().size() != NUM_JOINTS) {
                      result.successful = false;
                      result.reason = "controller.Kd must be an integer array of size 6";
                      return result;
                  }
                  Eigen::Matrix<double,NUM_JOINTS,1> kd_diag;
                  for (int i = 0; i < NUM_JOINTS; ++i) kd_diag[i] = static_cast<double>(p.as_integer_array()[i]);
                  f_controller_->setKd(kd_diag);
              }
          }
          return result;
      });

    // Trajectory parameters (从配置文件读取)
    this->declare_parameter<double>("trajectory.duration");
    this->declare_parameter<int>("trajectory.order");
    trajectory_duration_ = this->get_parameter("trajectory.duration").as_double();
    trajectory_order_ = this->get_parameter("trajectory.order").as_int();

    // Trajectory tracking initialization
    trajectory_active_ = false;
    trajectory_start_time_ = 0.0;

}

MujocoNode::~MujocoNode()
{
    if (mj_model_) mj_deleteModel(mj_model_);
    if (mj_data_) mj_deleteData(mj_data_);
    if (uiController_) uiController_->Close();
}

void MujocoNode::commandCallback(const geometry_msgs::msg::Pose::SharedPtr msg)
{
    // Read current joint state to compute current EE pose
    Eigen::VectorXd q(NUM_JOINTS), dq(NUM_JOINTS);
    for (int i = 0; i < NUM_JOINTS; ++i) {
        q[i] = mj_data_->qpos[i];
        dq[i] = mj_data_->qvel[i];
    }

    auto [start_pos, start_quat] = f_controller_->getEndEffectorPose(q, dq);
    Eigen::Vector3d end_pos(msg->position.x, msg->position.y, msg->position.z);
    Eigen::Quaterniond end_quat(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);

    if (trajectory_active_) {
        RCLCPP_INFO(this->get_logger(), "Restarting active trajectory to new target pose.");
    }

    bool success = startTrajectory(start_pos, end_pos, start_quat, end_quat, trajectory_duration_, trajectory_order_);
    if (success) {
        x_d_.head<3>() = end_pos;
        x_d_(3) = msg->orientation.x;
        x_d_(4) = msg->orientation.y;
        x_d_(5) = msg->orientation.z;
        x_d_(6) = msg->orientation.w;
    } else {
        RCLCPP_WARN(this->get_logger(), "Straight-line trajectory rejected due to predicted self-collision or unsafe path. Holding current pose.");
    }
}

static Eigen::Vector3d pullTargetInward(const Eigen::Vector3d& start,
                                          const Eigen::Vector3d& target,
                                          double offset) {
    Eigen::Vector3d delta = target - start;
    double dist = delta.norm();
    if (dist < 1e-6) {
        return target;
    }
    return target - delta.normalized() * std::min(offset, dist * 0.25);
}

static Eigen::Quaterniond twistOrientationAroundTool(const Eigen::Quaterniond& quat,
                                                     double angle_rad) {
    Eigen::Vector3d tool_z = quat * Eigen::Vector3d::UnitZ();
    Eigen::AngleAxisd twist(angle_rad, tool_z.normalized());
    return (Eigen::Quaterniond(twist) * quat).normalized();
}

bool MujocoNode::startTrajectory(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& end_pos,
                                const Eigen::Quaterniond& start_quat, const Eigen::Quaterniond& end_quat,
                                double duration, int order) {
    // Read current joint configuration from MuJoCo
    Eigen::VectorXd q(NUM_JOINTS), dq(NUM_JOINTS);
    for (int i = 0; i < NUM_JOINTS; ++i) {
        q[i] = mj_data_->qpos[i];
        dq[i] = mj_data_->qvel[i];
    }

    Eigen::Vector3d adjusted_end_pos = end_pos;
    Eigen::Quaterniond adjusted_end_quat = end_quat;
    double shoulder_score = 0.0;
    double elbow_score = 0.0;
    double wrist_score = 0.0;
    double boundary_score = 0.0;
    int boundary_joint = -1;

    bool shoulder_singular = f_controller_->isShoulderSingular(q, shoulder_score);
    bool elbow_singular = f_controller_->isElbowSingular(q, elbow_score);
    bool wrist_singular = f_controller_->isWristSingular(q, wrist_score);
    bool boundary_singular = f_controller_->isBoundarySingular(q, boundary_score, boundary_joint);

    double adjusted_duration = duration;
    const int base_sample_count = 6;
    int path_samples = std::max(base_sample_count,
        static_cast<int>(std::ceil((adjusted_end_pos - start_pos).norm() / 0.04)) + 2);
    double worst_sigma_min = 1.0;
    double worst_condition_number = 0.0;
    bool joint_limit_violation = false;
    bool reachability_violation = false;
    double max_step_delta_q = 0.0;

    bool self_collision_violation = false;
    double min_self_collision_dist = std::numeric_limits<double>::infinity();
    Eigen::VectorXd q_end_est;
    bool path_safe = f_controller_->evaluateCartesianPathSafety(
        q, start_pos, start_quat, adjusted_end_pos, adjusted_end_quat,
        path_samples, mj_model_, worst_sigma_min, worst_condition_number,
        joint_limit_violation, reachability_violation, self_collision_violation,
        min_self_collision_dist, max_step_delta_q, &q_end_est);

    auto tryCurvedFallback = [&]() -> bool {
        Eigen::Vector3d travel = adjusted_end_pos - start_pos;
        double total_dist = travel.norm();
        if (total_dist < 1e-6) {
            return false;
        }
        Eigen::Vector3d mid = 0.5 * (start_pos + adjusted_end_pos);
        Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
        Eigen::Vector3d side = travel.cross(up);
        if (side.squaredNorm() < 1e-6) {
            side = Eigen::Vector3d::UnitX();
        } else {
            side.normalize();
        }
        up = up - up.dot(travel.normalized()) * travel.normalized();
        if (up.squaredNorm() < 1e-6) {
            up = Eigen::Vector3d::UnitZ();
        } else {
            up.normalize();
        }

        std::vector<Eigen::Vector3d> mid_points;
        mid_points.push_back(mid + up * 0.12);
        mid_points.push_back(mid + up * 0.18);
        mid_points.push_back(mid + side * 0.15);
        mid_points.push_back(mid - side * 0.15);
        mid_points.push_back(mid + up * 0.08 + side * 0.08);
        mid_points.push_back(mid + up * 0.08 - side * 0.08);

        for (const auto& candidate_mid : mid_points) {
            Eigen::VectorXd q_mid_est;
            bool seg1_safe = f_controller_->evaluateCartesianPathSafety(
                q, start_pos, start_quat, candidate_mid, adjusted_end_quat,
                path_samples, mj_model_, worst_sigma_min, worst_condition_number,
                joint_limit_violation, reachability_violation, self_collision_violation,
                min_self_collision_dist, max_step_delta_q, &q_mid_est);
            if (!seg1_safe || self_collision_violation) {
                continue;
            }

            Eigen::VectorXd q_goal_est;
            bool seg2_safe = f_controller_->evaluateCartesianPathSafety(
                q_mid_est, candidate_mid, adjusted_end_quat, adjusted_end_pos, adjusted_end_quat,
                path_samples, mj_model_, worst_sigma_min, worst_condition_number,
                joint_limit_violation, reachability_violation, self_collision_violation,
                min_self_collision_dist, max_step_delta_q, &q_goal_est);
            if (!seg2_safe || self_collision_violation) {
                continue;
            }

            double dist1 = (candidate_mid - start_pos).norm();
            double dist2 = (adjusted_end_pos - candidate_mid).norm();
            double dur1 = adjusted_duration * std::max(0.15, dist1 / (dist1 + dist2));
            double dur2 = adjusted_duration - dur1;
            if (dur2 < 0.15) {
                dur2 = 0.15;
                dur1 = adjusted_duration - dur2;
            }

            clearTrajectorySegments();
            auto first_seg = std::make_shared<TrajectoryGenerator>(dur1, start_pos, candidate_mid, start_quat, adjusted_end_quat, order);
            auto second_seg = std::make_shared<TrajectoryGenerator>(dur2, candidate_mid, adjusted_end_pos, adjusted_end_quat, adjusted_end_quat, order);
            trajectory_segments_.push_back(first_seg);
            trajectory_segments_.push_back(second_seg);
            active_trajectory_index_ = 0;
            current_trajectory_ = first_seg;
            trajectory_start_time_ = mj_data_->time;
            trajectory_active_ = true;
            f_controller_->setTrajectory(current_trajectory_);
            RCLCPP_INFO(this->get_logger(), "Using curved fallback via intermediate point [%.3f, %.3f, %.3f] to reach goal.",
                        candidate_mid.x(), candidate_mid.y(), candidate_mid.z());
            return true;
        }
        return false;
    };

    if (!path_safe) {
        if (tryCurvedFallback()) {
            return true;
        }

        RCLCPP_WARN(this->get_logger(), "Path safety check failed: worst_sigma_min=%.4f, worst_condition=%.1f, max_step_delta_q=%.3f",
                    worst_sigma_min, worst_condition_number, max_step_delta_q);
        if (self_collision_violation) {
            RCLCPP_WARN(this->get_logger(), "Predicted self-collision during straight-line path (min contact dist=%.4f).", min_self_collision_dist);
        }

        if (boundary_singular) {
            adjusted_end_pos = pullTargetInward(start_pos, adjusted_end_pos, 0.10);
            RCLCPP_WARN(this->get_logger(), "Boundary singularity detected near joint %d (margin=%.3f). Pulling target inward.",
                        boundary_joint + 1, boundary_score);
        }
        if (shoulder_singular) {
            adjusted_end_pos.z() += 0.03;
            RCLCPP_WARN(this->get_logger(), "Shoulder singularity detected (score=%.3f). Raising target by 3cm.",
                        shoulder_score);
        }
        if (elbow_singular) {
            adjusted_end_pos = pullTargetInward(start_pos, adjusted_end_pos, 0.05);
            RCLCPP_WARN(this->get_logger(), "Elbow singularity detected (score=%.3f). Shortening reach by 5cm.",
                        elbow_score);
        }
        if (wrist_singular) {
            adjusted_end_quat = twistOrientationAroundTool(adjusted_end_quat, 0.17);
            RCLCPP_WARN(this->get_logger(), "Wrist singularity detected (score=%.3f). Twisting orientation by 10 degrees.",
                        wrist_score);
        }

        if (reachability_violation) {
            adjusted_duration = std::max(adjusted_duration, duration * 1.4);
            RCLCPP_WARN(this->get_logger(), "Path check detected reachability risk. Increasing duration to %.2f s.", adjusted_duration);
        }
        if (joint_limit_violation) {
            adjusted_duration = std::max(adjusted_duration, duration * 1.4);
            RCLCPP_WARN(this->get_logger(), "Path check detected joint limit risk. Increasing duration to %.2f s.", adjusted_duration);
        }
        if (!reachability_violation && !joint_limit_violation) {
            adjusted_duration = std::max(adjusted_duration, duration * 1.3);
            RCLCPP_WARN(this->get_logger(), "Path check detected singularity/condition issues. Increasing duration to %.2f s.", adjusted_duration);
        }

        path_samples = std::max(base_sample_count,
            static_cast<int>(std::ceil((adjusted_end_pos - start_pos).norm() / 0.04)) + 2);
        bool second_pass_safe = f_controller_->evaluateCartesianPathSafety(
            q, start_pos, start_quat, adjusted_end_pos, adjusted_end_quat,
            path_samples, mj_model_, worst_sigma_min, worst_condition_number,
            joint_limit_violation, reachability_violation, self_collision_violation,
            min_self_collision_dist, max_step_delta_q, &q_end_est);
        if (!second_pass_safe) {
            adjusted_duration = std::max(adjusted_duration, duration * 1.8);
            RCLCPP_WARN(this->get_logger(), "Second path check still risky. Further increasing duration to %.2f s.", adjusted_duration);
        }
        RCLCPP_WARN(this->get_logger(), "Final path safety: worst_sigma_min=%.4f, worst_condition=%.1f, max_step_delta_q=%.3f",
                    worst_sigma_min, worst_condition_number, max_step_delta_q);
    }

    // Basic reachability/singularity check: estimate required joint displacement
    Eigen::Vector3d delta_p = adjusted_end_pos - start_pos;
    double sigma_min = 0.0;
    double est_delta_q = f_controller_->estimateJointDisplacementForCartesian(q, delta_p, sigma_min);

    const double max_joint_speed = 0.8; // rad/s (heuristic)
    const double joint_disp_threshold = 1.2; // rad
    const double singularity_threshold = 1e-3;

    if (!std::isfinite(est_delta_q) || est_delta_q > 10.0) {
        RCLCPP_WARN(this->get_logger(), "Estimated joint displacement is invalid (%.3f). Clamping target.", est_delta_q);
        double max_move = 0.6; // meters
        if (delta_p.norm() > 1e-6) {
            adjusted_end_pos = start_pos + delta_p.normalized() * std::min(delta_p.norm(), max_move);
        }
    }

    if (est_delta_q > joint_disp_threshold) {
        double needed = est_delta_q / max_joint_speed;
        adjusted_duration = std::max(adjusted_duration, needed);
        RCLCPP_WARN(this->get_logger(), "Large required joint displacement %.3f rad; increasing duration from %.2f to %.2f s",
                    est_delta_q, duration, adjusted_duration);
    }

    if (sigma_min < singularity_threshold) {
        adjusted_duration = std::max(adjusted_duration, duration * 2.0);
        RCLCPP_WARN(this->get_logger(), "Near-singular Jacobian detected (sigma_min=%.6f). Doubling duration to %.2f s.",
                    sigma_min, adjusted_duration);
    }

    current_trajectory_ = std::make_shared<TrajectoryGenerator>(
        adjusted_duration, start_pos, adjusted_end_pos, start_quat, adjusted_end_quat, order);

    trajectory_start_time_ = mj_data_->time;
    trajectory_active_ = true;

    f_controller_->setTrajectory(current_trajectory_);

    RCLCPP_INFO(this->get_logger(), "Started trajectory from [%.3f, %.3f, %.3f] to [%.3f, %.3f, %.3f] in %.2f seconds (requested %.2f)",
                start_pos.x(), start_pos.y(), start_pos.z(),
                adjusted_end_pos.x(), adjusted_end_pos.y(), adjusted_end_pos.z(), adjusted_duration, duration);
    return true;
}

bool MujocoNode::isRobotGeom(int geom_id) const
{
    if (geom_id < 0 || geom_id >= mj_model_->ngeom) {
        return false;
    }
    int body_id = mj_model_->geom_bodyid[geom_id];
    return body_id > 0;
}

bool MujocoNode::hasSelfCollision() const
{
    for (int i = 0; i < mj_data_->ncon; ++i) {
        int geom1 = mj_data_->contact[i].geom1;
        int geom2 = mj_data_->contact[i].geom2;
        if (geom1 < 0 || geom2 < 0) {
            continue;
        }
        if (!isRobotGeom(geom1) || !isRobotGeom(geom2)) {
            continue;
        }
        if (mj_model_->geom_bodyid[geom1] == mj_model_->geom_bodyid[geom2]) {
            continue;
        }
        if (mj_data_->contact[i].dist < 0.0) {
            return true;
        }
    }
    return false;
}

void MujocoNode::clearTrajectorySegments()
{
    trajectory_segments_.clear();
    current_trajectory_.reset();
    active_trajectory_index_ = 0;
    trajectory_active_ = false;
}

void MujocoNode::stepSimulation()
{
    const double render_dt = 1.0/60.0;
    double t_render = 0.0;
    auto next_step_time = std::chrono::steady_clock::now();
    auto last = std::chrono::steady_clock::now();

    while(rclcpp::ok() && uiController_->runSim && !glfwWindowShouldClose(uiController_->window))
    {
        double sim_dt = mj_model_->opt.timestep;
        next_step_time = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(sim_dt));
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last).count();
        last = now;
        t_render += dt;

        // Control update before physics step
        if (trajectory_active_ && current_trajectory_ &&
            mj_data_->time >= trajectory_start_time_) {

            double t = mj_data_->time - trajectory_start_time_;
            if (!current_trajectory_->isFinished(t)) {
                TrajectoryState desired = current_trajectory_->evaluate(t);
                f_controller_->updateWithTrajectory(mj_model_, mj_data_, desired);
            } else {
                if (active_trajectory_index_ + 1 < trajectory_segments_.size()) {
                    active_trajectory_index_++;
                    current_trajectory_ = trajectory_segments_[active_trajectory_index_];
                    trajectory_start_time_ = mj_data_->time;
                    trajectory_active_ = true;
                } else {
                    trajectory_active_ = false;
                    current_trajectory_.reset();
                    trajectory_segments_.clear();
                    active_trajectory_index_ = 0;
                    f_controller_->update(mj_model_, mj_data_, x_d_);
                }
            }
        } else {
            f_controller_->update(mj_model_, mj_data_, x_d_);
        }
        
        auto step_start = std::chrono::steady_clock::now();
        mj_step(mj_model_, mj_data_);

        if (trajectory_active_ && hasSelfCollision()) {
            if (!self_collision_warning_sent_) {
                RCLCPP_ERROR(this->get_logger(), "Self-collision detected during trajectory. Straight-line path is blocked by robot self-collision. Motion is stopped and current pose is held.");
                self_collision_warning_sent_ = true;
            }
            trajectory_active_ = false;
            Eigen::VectorXd q_curr(NUM_JOINTS), dq_curr(NUM_JOINTS);
            for (int i = 0; i < NUM_JOINTS; ++i) {
                q_curr[i] = mj_data_->qpos[i];
                dq_curr[i] = mj_data_->qvel[i];
            }
            auto [current_pos, current_quat] = f_controller_->getEndEffectorPose(q_curr, dq_curr);
            x_d_.head<3>() = current_pos;
            x_d_(3) = current_quat.x();
            x_d_(4) = current_quat.y();
            x_d_(5) = current_quat.z();
            x_d_(6) = current_quat.w();
        } else if (!trajectory_active_) {
            self_collision_warning_sent_ = false;
        }

        // 清除上一步的施加力（在mj_step之后）
        mju_zero(mj_data_->qfrc_applied, mj_model_->nv);


        Eigen::VectorXd q_next(NUM_JOINTS), dq_next(NUM_JOINTS), ddq_next(NUM_JOINTS);

        f_controller_->predictState(mj_model_, mj_data_, q_next, dq_next, ddq_next);
        
        // 发布关节状态
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = this->get_clock()->now();
        for(int i=0;i<mj_model_->njnt;i++){
            js_msg.name.push_back(mj_model_->names + mj_model_->name_jntadr[i]);
            js_msg.position.push_back(mj_data_->qpos[mj_model_->jnt_qposadr[i]]);
            js_msg.velocity.push_back(mj_data_->qvel[mj_model_->jnt_dofadr[i]]);
            js_msg.effort.push_back(mj_data_->qfrc_applied[mj_model_->jnt_dofadr[i]]);
        }
        joint_pub_->publish(js_msg);
        
        // 发布力矩状态
        Eigen::VectorXd tau(NUM_JOINTS);
        for(int i = 0; i < NUM_JOINTS; i++){
            tau[i] = mj_data_->ctrl[i];
        }
        
        ctrl_ros2::msg::TorqueState torque_msg;
        torque_msg.timestamp = mj_data_->time;
        for(int i = 0; i < NUM_JOINTS; i++){
            torque_msg.torques.push_back(tau[i]);
        }
        torque_pub_->publish(torque_msg);
        torque_buffer_.addTorque(mj_data_->time, tau);

        // 渲染低频
        if(t_render >= render_dt){
            glfwPollEvents();
            uiController_->updateScene();
            t_render = 0;
        }

        // ROS2 回调
        rclcpp::spin_some(this->shared_from_this());
        std::this_thread::sleep_until(next_step_time);
    }

    rclcpp::shutdown();
}