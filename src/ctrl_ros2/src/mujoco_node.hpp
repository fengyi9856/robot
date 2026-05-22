#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <mujoco/mujoco.h>
#include "controller.hpp"
#include "GLFW_callbacks.h"
#include "../math/trajectory_generator.h"
#include "ctrl_ros2/msg/torque_state.hpp"
#include "torque_buffer.hpp"

extern const int NUM_JOINTS;

class MujocoNode : public rclcpp::Node
{
public:
    MujocoNode();
    ~MujocoNode();
    void stepSimulation();

    // Trajectory control methods
    bool startTrajectory(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& end_pos,
                        const Eigen::Quaterniond& start_quat, const Eigen::Quaterniond& end_quat,
                        double duration, int order = 5);

private:

    void commandCallback(const geometry_msgs::msg::Pose::SharedPtr msg);

    mjModel* mj_model_;
    mjData* mj_data_;
    std::unique_ptr<UIctr> uiController_;
    std::unique_ptr<UR5Controller> f_controller_;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<ctrl_ros2::msg::TorqueState>::SharedPtr torque_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    TorqueBuffer torque_buffer_;

    Eigen::Matrix<double,7,1> x_d_;

    // Trajectory tracking
    std::shared_ptr<TrajectoryGenerator> current_trajectory_;
    std::vector<std::shared_ptr<TrajectoryGenerator>> trajectory_segments_;
    size_t active_trajectory_index_;
    double trajectory_start_time_;
    bool trajectory_active_;
    bool self_collision_warning_sent_;

    double trajectory_duration_;
    int trajectory_order_;

    bool isRobotGeom(int geom_id) const;
    bool hasSelfCollision() const;
    void clearTrajectorySegments();
};
