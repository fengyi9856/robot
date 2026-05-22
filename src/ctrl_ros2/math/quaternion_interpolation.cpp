#include "quaternion_interpolation.h"
#include <cmath>

static Eigen::Quaterniond normalizeQuat(const Eigen::Quaterniond& q) {
    Eigen::Quaterniond qn = q;
    qn.normalize();
    return qn;
}

Eigen::Quaterniond QuaternionInterpolation::slerp(const Eigen::Quaterniond& q0,
                                                   const Eigen::Quaterniond& q1,
                                                   double s) {
    Eigen::Quaterniond q0n = normalizeQuat(q0);
    Eigen::Quaterniond q1n = normalizeQuat(q1);

    double dot = q0n.dot(q1n);
    Eigen::Quaterniond q1_adj = q1n;
    if (dot < 0.0) {
        q1_adj.coeffs() *= -1.0;
        dot = -dot;
    }

    dot = std::max(-1.0, std::min(1.0, dot));
    double theta_0 = std::acos(dot);
    double theta = theta_0 * s;

    if (std::abs(theta_0) < 1e-6) {
        Eigen::Quaterniond result;
        result.coeffs() = (1.0 - s) * q0n.coeffs() + s * q1_adj.coeffs();
        return result.normalized();
    }

    Eigen::Quaterniond q_perp;
    q_perp.coeffs() = q1_adj.coeffs() - dot * q0n.coeffs();
    q_perp.normalize();

    Eigen::Quaterniond result;
    result.coeffs() = std::cos(theta) * q0n.coeffs() + std::sin(theta) * q_perp.coeffs();
    return result.normalized();
}

Eigen::Quaterniond QuaternionInterpolation::nlerp(const Eigen::Quaterniond& q0,
                                                   const Eigen::Quaterniond& q1,
                                                   double s) {
    Eigen::Quaterniond q0n = normalizeQuat(q0);
    Eigen::Quaterniond q1n = normalizeQuat(q1);

    double dot = q0n.dot(q1n);
    Eigen::Quaterniond q1_adj = q1n;
    if (dot < 0.0) {
        q1_adj.coeffs() *= -1.0;
    }

    Eigen::Quaterniond result;
    result.coeffs() = (1.0 - s) * q0n.coeffs() + s * q1_adj.coeffs();
    return result.normalized();
}

Eigen::Vector3d QuaternionInterpolation::slerpAngularVelocity(const Eigen::Quaterniond& q0,
                                                               const Eigen::Quaterniond& q1,
                                                               double s,
                                                               double s_dot) {
    Eigen::Quaterniond q0n = normalizeQuat(q0);
    Eigen::Quaterniond q1n = normalizeQuat(q1);

    double dot = q0n.dot(q1n);
    Eigen::Quaterniond q1_adj = q1n;
    if (dot < 0.0) {
        q1_adj.coeffs() *= -1.0;
        dot = -dot;
    }

    dot = std::max(-1.0, std::min(1.0, dot));
    Eigen::Quaterniond q_diff = q1_adj * q0n.conjugate();
    q_diff.normalize();

    Eigen::AngleAxisd aa(q_diff);
    double angle = aa.angle();
    if (std::abs(angle) < 1e-6 || std::abs(s_dot) < 1e-12) {
        return Eigen::Vector3d::Zero();
    }

    Eigen::Vector3d axis = aa.axis();
    return axis * (angle * s_dot);
}