#ifndef TRAJECTORY_GENERATOR_H
#define TRAJECTORY_GENERATOR_H

#include "polynomial_trajectory.h"
#include "quaternion_interpolation.h"
#include <Eigen/Dense>
#include <array>

struct TrajectoryState {
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    Eigen::Vector3d acceleration;
    Eigen::Quaterniond quaternion;
    Eigen::Vector3d angular_velocity;
};

class TrajectoryGenerator {
public:
    TrajectoryGenerator(double duration,
                       const Eigen::Vector3d& p_start,
                       const Eigen::Vector3d& p_end,
                       const Eigen::Quaterniond& q_start,
                       const Eigen::Quaterniond& q_end,
                       int order = 5);  // 3 or 5

    TrajectoryState evaluate(double t) const;
    bool isFinished(double t) const;
    double getDuration() const { return duration_; }

private:
    double duration_;
    PolynomialTrajectory scale_trajectory_;  // scalar time scaling for straight-line motion
    Eigen::Vector3d p_start_;
    Eigen::Vector3d direction_;  // p_end - p_start
    Eigen::Quaterniond q_start_;
    Eigen::Quaterniond q_end_;
    int order_;  // 3 or 5
};

#endif // TRAJECTORY_GENERATOR_H