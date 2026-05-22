#ifndef QUATERNION_INTERPOLATION_H
#define QUATERNION_INTERPOLATION_H

#include <Eigen/Dense>

class QuaternionInterpolation {
public:
    // SLERP: Spherical Linear Interpolation
    // Returns interpolated quaternion at parameter s ∈ [0,1]
    static Eigen::Quaterniond slerp(const Eigen::Quaterniond& q0,
                                     const Eigen::Quaterniond& q1,
                                     double s);

    // NLERP: Normalized Linear Interpolation (faster approximation)
    static Eigen::Quaterniond nlerp(const Eigen::Quaterniond& q0,
                                     const Eigen::Quaterniond& q1,
                                     double s);

    // Angular velocity for SLERP with time-scaled interpolation
    // s is the interpolation parameter, s_dot is ds/dt
    static Eigen::Vector3d slerpAngularVelocity(const Eigen::Quaterniond& q0,
                                                 const Eigen::Quaterniond& q1,
                                                 double s,
                                                 double s_dot);
};

#endif // QUATERNION_INTERPOLATION_H