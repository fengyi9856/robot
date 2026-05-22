#include "polynomial_trajectory.h"
#include <Eigen/Dense>

PolynomialTrajectory::PolynomialTrajectory(double duration) : duration_(duration) {
    coeff_.a.fill(0.0);
}

void PolynomialTrajectory::computeCoefficients5(double q0, double qf, double v0, double vf, double a0, double af) {
    double T = duration_;   
    coeff_.a[0] = q0;
    coeff_.a[1] = v0;
    coeff_.a[2] = a0 / 2;

    coeff_.a[3] = (20*(qf - q0) - (8*vf + 12*v0)*T - (3*a0 - af)*T*T) / (2*T*T*T);
    coeff_.a[4] = (30*(q0 - qf) + (14*vf + 16*v0)*T + (3*a0 - 2*af)*T*T) / (2*T*T*T*T);
    coeff_.a[5] = (12*(qf - q0) - (6*vf + 6*v0)*T - (a0 - af)*T*T) / (2*T*T*T*T*T);

}

void PolynomialTrajectory::computeCoefficients3(double q0, double qf, double v0, double vf) {
    double T = duration_;
    double T2 = T * T;
    double T3 = T2 * T;

    if (T <= 1e-6) {
        throw std::runtime_error("Duration too small");
    }

    coeff_.a[0] = q0;
    coeff_.a[1] = v0;

    coeff_.a[2] = (3*(qf - q0) - (2*v0 + vf)*T) / T2;
    coeff_.a[3] = (2*(q0 - qf) + (v0 + vf)*T) / T3;

    coeff_.a[4] = 0.0;
    coeff_.a[5] = 0.0;
}

double PolynomialTrajectory::position(double t) const {
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    return coeff_.a[0] + coeff_.a[1]*t + coeff_.a[2]*t2 + coeff_.a[3]*t3 + coeff_.a[4]*t4 + coeff_.a[5]*t5;
}

double PolynomialTrajectory::velocity(double t) const {
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;

    return coeff_.a[1] + 2*coeff_.a[2]*t + 3*coeff_.a[3]*t2 + 4*coeff_.a[4]*t3 + 5*coeff_.a[5]*t4;
}

double PolynomialTrajectory::acceleration(double t) const {
    double t2 = t * t;
    double t3 = t2 * t;

    return 2*coeff_.a[2] + 6*coeff_.a[3]*t + 12*coeff_.a[4]*t2 + 20*coeff_.a[5]*t3;
}

double PolynomialTrajectory::jerk(double t) const {
    double t2 = t * t;

    return 6*coeff_.a[3] + 24*coeff_.a[4]*t + 60*coeff_.a[5]*t2;
}