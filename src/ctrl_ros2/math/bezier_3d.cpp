#include "bezier_3d.h"
#include <algorithm>

Bezier3D::Bezier3D(const std::vector<Eigen::Vector3d>& control_points)
    : control_points_(control_points), degree_(control_points.size() - 1) {
}

Eigen::Vector3d Bezier3D::evaluate(double s) const {
    return deCasteljau(control_points_, s);
}

Eigen::Vector3d Bezier3D::evaluateDerivative(double s) const {
    if (degree_ < 1) return Eigen::Vector3d::Zero();

    std::vector<Eigen::Vector3d> derivative_points;
    for (size_t i = 0; i < control_points_.size() - 1; ++i) {
        derivative_points.push_back(degree_ * (control_points_[i+1] - control_points_[i]));
    }

    return deCasteljau(derivative_points, s);
}

Eigen::Vector3d Bezier3D::evaluateSecondDerivative(double s) const {
    if (degree_ < 2) return Eigen::Vector3d::Zero();

    std::vector<Eigen::Vector3d> first_derivative_points;
    for (size_t i = 0; i < control_points_.size() - 1; ++i) {
        first_derivative_points.push_back(degree_ * (control_points_[i+1] - control_points_[i]));
    }

    std::vector<Eigen::Vector3d> second_derivative_points;
    for (size_t i = 0; i < first_derivative_points.size() - 1; ++i) {
        second_derivative_points.push_back((degree_ - 1) * (first_derivative_points[i+1] - first_derivative_points[i]));
    }

    return deCasteljau(second_derivative_points, s);
}

Eigen::Vector3d Bezier3D::deCasteljau(const std::vector<Eigen::Vector3d>& points, double s) const {
    std::vector<Eigen::Vector3d> temp = points;

    for (size_t k = 1; k < temp.size(); ++k) {
        for (size_t i = 0; i < temp.size() - k; ++i) {
            temp[i] = (1.0 - s) * temp[i] + s * temp[i+1];
        }
    }

    return temp[0];
}

Eigen::Vector3d Bezier3D::deCasteljauDerivative(const std::vector<Eigen::Vector3d>& points, double s) const {
    if (points.size() < 2) return Eigen::Vector3d::Zero();

    std::vector<Eigen::Vector3d> temp = points;

    for (size_t k = 1; k < temp.size(); ++k) {
        for (size_t i = 0; i < temp.size() - k; ++i) {
            temp[i] = (1.0 - s) * temp[i] + s * temp[i+1];
        }
    }

    return temp[0];
}

Eigen::Vector3d Bezier3D::deCasteljauSecondDerivative(const std::vector<Eigen::Vector3d>& points, double s) const {
    if (points.size() < 3) return Eigen::Vector3d::Zero();

    std::vector<Eigen::Vector3d> temp = points;

    for (size_t k = 1; k < temp.size(); ++k) {
        for (size_t i = 0; i < temp.size() - k; ++i) {
            temp[i] = (1.0 - s) * temp[i] + s * temp[i+1];
        }
    }

    return temp[0];
}

std::vector<Eigen::Vector3d> Bezier3D::adjustForObstacleAvoidance(
    const std::vector<Eigen::Vector3d>& original_points,
    const std::vector<Obstacle>& obstacles,
    double safety_margin) {

    if (original_points.size() < 2) return original_points;

    std::vector<Eigen::Vector3d> adjusted_points = original_points;

    // Simple obstacle avoidance: push control points away from obstacles
    for (auto& point : adjusted_points) {
        for (const auto& obstacle : obstacles) {
            Eigen::Vector3d to_obstacle = point - obstacle.center;
            double distance = to_obstacle.norm();

            if (distance < obstacle.radius + safety_margin && distance > 1e-6) {
                // Push point away from obstacle
                Eigen::Vector3d push_direction = to_obstacle.normalized();
                double push_distance = obstacle.radius + safety_margin - distance;
                point += push_direction * push_distance;
            }
        }
    }

    return adjusted_points;
}

bool Bezier3D::checkCollision(const std::vector<Obstacle>& obstacles, int num_samples) const {
    for (int i = 0; i <= num_samples; ++i) {
        double s = static_cast<double>(i) / num_samples;
        Eigen::Vector3d point = evaluate(s);

        for (const auto& obstacle : obstacles) {
            double distance = (point - obstacle.center).norm();
            if (distance < obstacle.radius) {
                return true;  // Collision detected
            }
        }
    }

    return false;  // No collision
}