#include "trajectory_generator.h"
#include <algorithm>

TrajectoryGenerator::TrajectoryGenerator(double duration,
                                       const Eigen::Vector3d& p_start,
                                       const Eigen::Vector3d& p_end,
                                       const Eigen::Quaterniond& q_start,
                                       const Eigen::Quaterniond& q_end,
                                       int order)
    : duration_(duration),
      scale_trajectory_(duration),
      p_start_(p_start),
      direction_(p_end - p_start),
      q_start_(q_start),
      q_end_(q_end),
      order_(order) {

    double q0 = 0.0;
    double qf = 1.0;
    double v0 = 0.0;  // zero initial velocity scaling
    double vf = 0.0;  // zero final velocity scaling

    if (order == 5) {
        double a0 = 0.0;  // zero initial acceleration scaling
        double af = 0.0;  // zero final acceleration scaling
        scale_trajectory_.computeCoefficients5(q0, qf, v0, vf, a0, af);
    } else if (order == 3) {
        scale_trajectory_.computeCoefficients3(q0, qf, v0, vf);
    }
}

TrajectoryState TrajectoryGenerator::evaluate(double t) const {
    TrajectoryState state;

    // Clamp t to [0, duration]
    t = std::max(0.0, std::min(t, duration_));

    // Straight-line Cartesian translation using scalar time scaling
    double s = scale_trajectory_.position(t);
    double s_dot = scale_trajectory_.velocity(t);
    state.position = p_start_ + direction_ * s;
    state.velocity = direction_ * s_dot;
    state.acceleration = direction_ * scale_trajectory_.acceleration(t);

    // Evaluate quaternion interpolation using the same time scaling
    state.quaternion = QuaternionInterpolation::slerp(q_start_, q_end_, s);

    // Compute angular velocity consistent with s(t)
    state.angular_velocity = QuaternionInterpolation::slerpAngularVelocity(q_start_, q_end_, s, s_dot);

    return state;
}

bool TrajectoryGenerator::isFinished(double t) const {
    return t >= duration_;
}