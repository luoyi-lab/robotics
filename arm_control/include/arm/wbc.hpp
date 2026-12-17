#pragma once

#include <Eigen/Dense>

namespace arm {

struct WBCResult {
    Eigen::Vector2d tau;
    bool ok;
};

// 两连杆关节空间质量矩阵 M(q)
Eigen::Matrix2d mass_matrix2link(const Eigen::Vector2d& q,
                                 double L1, double L2,
                                 double m1, double m2,
                                 double r1, double r2,
                                 double I1, double I2);

// 重力力矩 g(q)（重力沿 -y）
Eigen::Vector2d gravity2link(const Eigen::Vector2d& q,
                             double L1, double L2,
                             double m1, double m2,
                             double r1, double r2,
                             double g);

// 科氏/离心项 C(q,qd)*qd
Eigen::Vector2d coriolis2link(const Eigen::Vector2d& q,
                              const Eigen::Vector2d& qd,
                              double L1,
                              double m2,
                              double r2);

// Jdot * qd
Eigen::Vector2d jdot_qd2link(const Eigen::Vector2d& q,
                             const Eigen::Vector2d& qd,
                             double L1, double L2);

// WBC QP：min ||J M^-1 (tau - h) + Jdot*qd - a_des||^2 + eps||tau||^2
// s.t. -tau_max <= tau <= tau_max
WBCResult wbc_solve(const Eigen::Vector2d& q,
                    const Eigen::Vector2d& qd,
                    const Eigen::Vector2d& a_des,
                    double tau_max = 50.0,
                    double eps = 1e-8);

} // namespace arm