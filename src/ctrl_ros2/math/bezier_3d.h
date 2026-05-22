#ifndef BEZIER_3D_H
#define BEZIER_3D_H

#include <vector>
#include <Eigen/Dense>

struct Obstacle {
    Eigen::Vector3d center;
    double radius;
};

class Bezier3D {
public:
    Bezier3D(const std::vector<Eigen::Vector3d>& control_points);

    // Evaluate curve at parameter s ∈ [0,1]
    Eigen::Vector3d evaluate(double s) const;

    // Evaluate first derivative (velocity)
    Eigen::Vector3d evaluateDerivative(double s) const;

    // Evaluate second derivative (acceleration)
    Eigen::Vector3d evaluateSecondDerivative(double s) const;

    // Modify control points to avoid obstacles
    static std::vector<Eigen::Vector3d> adjustForObstacleAvoidance(
        const std::vector<Eigen::Vector3d>& original_points,
        const std::vector<Obstacle>& obstacles,
        double safety_margin = 0.1);

    // Check if curve collides with obstacles
    bool checkCollision(const std::vector<Obstacle>& obstacles, int num_samples = 100) const;

private:
    std::vector<Eigen::Vector3d> control_points_;
    int degree_;

    // De Casteljau algorithm for evaluation
    Eigen::Vector3d deCasteljau(const std::vector<Eigen::Vector3d>& points, double s) const;
    Eigen::Vector3d deCasteljauDerivative(const std::vector<Eigen::Vector3d>& points, double s) const;
    Eigen::Vector3d deCasteljauSecondDerivative(const std::vector<Eigen::Vector3d>& points, double s) const;
};

#endif // BEZIER_3D_H