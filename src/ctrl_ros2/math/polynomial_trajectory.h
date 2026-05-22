#ifndef POLYNOMIAL_TRAJECTORY_H
#define POLYNOMIAL_TRAJECTORY_H

#include <array>
#include <vector>
#include <Eigen/Dense>

class PolynomialTrajectory {
public:
    struct Coefficients {
        std::array<double, 6> a;  // a[0..5] for 5th order
    };

    PolynomialTrajectory(double duration);

    // Compute coefficients for 5th-order polynomial
    // Boundary conditions: q0, qf, v0, vf, a0, af
    void computeCoefficients5(double q0, double qf, double v0, double vf, double a0, double af);

    // Compute coefficients for 3rd-order polynomial (cubic)
    // Boundary conditions: q0, qf, v0, vf
    void computeCoefficients3(double q0, double qf, double v0, double vf);

    // Evaluate at time t (0 <= t <= duration)
    double position(double t) const;
    double velocity(double t) const;
    double acceleration(double t) const;
    double jerk(double t) const;

    double getDuration() const { return duration_; }

private:
    double duration_;
    Coefficients coeff_;
};

#endif // POLYNOMIAL_TRAJECTORY_H