#include "arm/wbc.hpp"
#include "arm/kinematics.hpp"   // 复用 jacobian2link
#include "osqp.h"
#include <cmath>
#include <vector>
#include <cstdlib>

namespace arm {

// 默认物理参数
static constexpr double L1 = 1.0;
static constexpr double L2 = 1.0;
static constexpr double M1 = 1.0;
static constexpr double M2 = 1.0;
static constexpr double R1 = 0.5;
static constexpr double R2 = 0.5;
static constexpr double I1 = 0.08363333333333334;
static constexpr double I2 = 0.08363333333333334;
static constexpr double G  = 9.81;

Eigen::Matrix2d mass_matrix2link(const Eigen::Vector2d& q,
                                 double L1, double L2,
                                 double m1, double m2,
                                 double r1, double r2,
                                 double I1, double I2) {
    (void)L2;   // 两连杆的质量矩阵只通过 r2 依赖第二根杆（L2 用不到）
    const double c2 = std::cos(q(1));
    const double M11 = I1 + I2 + m1*r1*r1
                     + m2*(L1*L1 + r2*r2 + 2.0*L1*r2*c2);
    const double M12 = I2 + m2*(r2*r2 + L1*r2*c2);
    const double M22 = I2 + m2*r2*r2;
    Eigen::Matrix2d M;
    M << M11, M12,
         M12, M22;
    return M;
}

Eigen::Vector2d gravity2link(const Eigen::Vector2d& q,
                             double L1, double L2,
                             double m1, double m2,
                             double r1, double r2,
                             double g) {
    (void)L2;   // 重力也只依赖质心距离 r2
    const double q1 = q(0), q2 = q(1);
    const double c1 = std::cos(q1);
    const double c12 = std::cos(q1 + q2);
    const double G1 = m1*g*r1*c1 + m2*g*(L1*c1 + r2*c12);
    const double G2 = m2*g*r2*c12;
    return Eigen::Vector2d(G1, G2);
}

Eigen::Vector2d coriolis2link(const Eigen::Vector2d& q,
                              const Eigen::Vector2d& qd,
                              double L1,
                              double m2,
                              double r2) {
    const double q2 = q(1);
    const double dq1 = qd(0), dq2 = qd(1);
    const double s2 = std::sin(q2);
    const double h1 = -m2*L1*r2*s2*(2.0*dq1*dq2 + dq2*dq2);
    const double h2 =  m2*L1*r2*s2*(dq1*dq1);
    return Eigen::Vector2d(h1, h2);
}

Eigen::Vector2d jdot_qd2link(const Eigen::Vector2d& q,
                             const Eigen::Vector2d& qd,
                             double L1, double L2) {
    const double q1 = q(0), q2 = q(1);
    const double dq1 = qd(0), dq2 = qd(1);
    const double c1 = std::cos(q1), s1 = std::sin(q1);
    const double c12 = std::cos(q1 + q2);
    const double s12 = std::sin(q1 + q2);
    const double jd1 = -L1*c1*dq1*dq1 - L2*c12*(dq1+dq2)*(dq1+dq2);
    const double jd2 = -L1*s1*dq1*dq1 - L2*s12*(dq1+dq2)*(dq1+dq2);
    return Eigen::Vector2d(jd1, jd2);
}

// 便捷函数：手动填一个 2x2 CSC 矩阵
static OSQPCscMatrix make_csc_2x2(OSQPInt n,
                                  OSQPInt nnz,
                                  OSQPFloat* x,
                                  OSQPInt* i,
                                  OSQPInt* p) {
    OSQPCscMatrix m;
    m.n = n;
    m.m = n;
    m.nzmax = nnz;
    m.nz = -1;
    m.x = x;
    m.i = i;
    m.p = p;
    m.owned = 0;          // 数组是外面传进来的，OSQP 不要替我们 free
    return m;
}

WBCResult wbc_solve(const Eigen::Vector2d& q,
                    const Eigen::Vector2d& qd,
                    const Eigen::Vector2d& a_des,
                    double tau_max,
                    double eps) {
    const Eigen::Matrix2d M = mass_matrix2link(q, L1, L2, M1, M2, R1, R2, I1, I2);
    const Eigen::Vector2d g = gravity2link(q, L1, L2, M1, M2, R1, R2, G);
    const Eigen::Vector2d Cqd = coriolis2link(q, qd, L1, M2, R2);
    const Eigen::Vector2d h = Cqd + g;
    const Eigen::Matrix2d J = jacobian2link(q(0), q(1), L1, L2);
    const Eigen::Vector2d jdqd = jdot_qd2link(q, qd, L1, L2);
    const Eigen::Matrix2d M_inv = M.inverse();

    // B = J*M^-1 ; c = a_des - Jdot*qd + J*M^-1*h
    const Eigen::Matrix2d B = J * M_inv;
    const Eigen::Vector2d c = a_des - jdqd + B * h;

    // 目标: ||B tau - c||^2 + eps||tau||^2
    // = tau^T (B^T B + eps I) tau - 2 c^T B tau + const
    // 对应 OSQP: 0.5 tau^T P tau + q_osqp^T tau
    Eigen::Matrix2d Pmat = 2.0 * (B.transpose()*B + eps*Eigen::Matrix2d::Identity());
    Eigen::Vector2d qvec = -2.0 * (B.transpose()*c);

    // OSQP 只读 P 的上三角（按列主序 CSC）
    OSQPFloat P_x[3] = {
        static_cast<OSQPFloat>(Pmat(0,0)),
        static_cast<OSQPFloat>(Pmat(0,1)),
        static_cast<OSQPFloat>(Pmat(1,1))
    };
    OSQPInt P_i[3] = {0, 0, 1};
    OSQPInt P_p[3] = {0, 1, 3};
    OSQPCscMatrix P = make_csc_2x2(2, 3, P_x, P_i, P_p);

    // 约束: -tau_max <= tau <= tau_max => A = I
    OSQPFloat A_x[2] = {1.0, 1.0};
    OSQPInt A_i[2] = {0, 1};
    OSQPInt A_p[3] = {0, 1, 2};
    OSQPCscMatrix A = make_csc_2x2(2, 2, A_x, A_i, A_p);

    OSQPFloat l[2] = {static_cast<OSQPFloat>(-tau_max), static_cast<OSQPFloat>(-tau_max)};
    OSQPFloat u[2] = {static_cast<OSQPFloat>( tau_max), static_cast<OSQPFloat>( tau_max)};

    // OSQP 1.x: settings 用 OSQPSettings_new() 在堆上分配（会顺手设好默认值）
    OSQPSettings* settings = OSQPSettings_new();
    // 关键坑：默认 eps_abs=1e-3 太粗，必须收紧
    settings->eps_abs = 1e-10;
    settings->eps_rel = 1e-10;
    settings->verbose = 0;

    // OSQP 1.x 的求解器类型叫 OSQPSolver（0.6 叫 OSQPWorkspace）
    OSQPSolver* solver = nullptr;
    OSQPInt exitflag = osqp_setup(&solver, &P, qvec.data(), &A, l, u, 2, 2, settings);
    if (exitflag != 0 || solver == nullptr) {
        OSQPSettings_free(settings);
        return {Eigen::Vector2d::Zero(), false};
    }

    osqp_solve(solver);
    bool ok = (solver->info->status_val == OSQP_SOLVED);
    Eigen::Vector2d tau;
    if (ok) {
        tau << solver->solution->x[0], solver->solution->x[1];
    } else {
        tau.setZero();
    }

    osqp_cleanup(solver);
    OSQPSettings_free(settings);      // 1.x: settings 是我们 new 出来的，要自己 free
    return {tau, ok};
}

} // namespace arm