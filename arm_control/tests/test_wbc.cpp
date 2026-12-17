// W10 Day 4 · WBC QP 测试
//
// 对账对象：Day 3 的 cvxpy 结果（Python）
//   q = (0.5, 0.7), qd = 0, a_des = (1.0, -0.5), eps = 1e-8
//   tau_max=50 → [13.7058607392, 1.3854830682]
//   tau_max=10 → [10.0,           0.8034645871]
//   tau_max= 5 → [ 5.0,           0.0181969772]
//   tau_max= 2 → [ 2.0,          -0.4529635887]
//
//   动态：q = (0.5,0.7), qd = (1.3,-0.8), a_des = (1.0,-0.5)
//   tau_max=50 → [16.1878160664, 1.8712982269]
//   tau_max=10 → [10.0,          0.8994799203]

#include "arm/wbc.hpp"
#include <cstdio>
#include <cmath>

static int g_fail = 0;

static void EXPECT_NEAR(double got, double want, double tol, const char* what) {
    if (std::fabs(got - want) > tol) {
        std::printf("[FAIL] %-44s got %14.9f  want %14.9f\n", what, got, want);
        ++g_fail;
    } else {
        std::printf("[ ok ] %-44s %14.9f\n", what, got);
    }
}

static void EXPECT_TRUE(bool c, const char* what) {
    if (!c) { std::printf("[FAIL] %-44s\n", what); ++g_fail; }
    else    { std::printf("[ ok ] %-44s\n", what); }
}

int main() {
    std::printf("--- WBC QP Tests ---\n");

    const double L1 = 1.0, L2 = 1.0;
    const double m1 = 1.0, m2 = 1.0;
    const double r1 = 0.5, r2 = 0.5;
    const double I1 = 0.08363333333333334, I2 = I1;

    const Eigen::Vector2d q(0.5, 0.7);

    // ==========================================
    // Test 1 · 四个动力学函数
    // ==========================================
    std::printf("\n[Test 1] M / g / C·qd / Jdot·qd\n");
    {
        const Eigen::Matrix2d M = arm::mass_matrix2link(q, L1, L2, m1, m2, r1, r2, I1, I2);
        EXPECT_NEAR(M(0,0), 2.432108854, 1e-8, "1a M(0,0)");
        EXPECT_NEAR(M(0,1), 0.716054427, 1e-8, "1b M(0,1)");
        EXPECT_NEAR(M(1,1), 0.333633333, 1e-8, "1c M(1,1)");

        const Eigen::Vector2d g = arm::gravity2link(q, L1, L2, m1, m2, r1, r2, 9.81);
        EXPECT_NEAR(g(0), 14.690992184, 1e-8, "1d g(0)");
        EXPECT_NEAR(g(1),  1.777364786, 1e-8, "1e g(1)");

        const Eigen::Vector2d qd(1.3, -0.8);
        const Eigen::Vector2d Cqd = arm::coriolis2link(q, qd, L1, m2, r2);
        EXPECT_NEAR(Cqd(0), 0.463836735, 1e-8, "1f C*qd (0)");
        EXPECT_NEAR(Cqd(1), 0.544363946, 1e-8, "1g C*qd (1)");

        const Eigen::Vector2d jd = arm::jdot_qd2link(q, qd, L1, L2);
        EXPECT_NEAR(jd(0), -1.573703968, 1e-7, "1h Jdot*qd (0)");
        EXPECT_NEAR(jd(1), -1.043238932, 1e-7, "1i Jdot*qd (1)");
    }

    // ==========================================
    // Test 2 · 静态 QP 对 cvxpy
    // ==========================================
    std::printf("\n[Test 2] 静态 QP vs cvxpy (qd=0)\n");
    {
        const Eigen::Vector2d qd(0.0, 0.0);
        const Eigen::Vector2d a_des(1.0, -0.5);

        const arm::WBCResult r = arm::wbc_solve(q, qd, a_des, 50.0, 1e-8);
        EXPECT_TRUE(r.ok, "2a wbc_solve ok");
        EXPECT_NEAR(r.tau(0), 13.7058607392, 1e-6, "2b tau(0) vs cvxpy");
        EXPECT_NEAR(r.tau(1),  1.3854830682, 1e-6, "2c tau(1) vs cvxpy");
    }

    // ==========================================
    // Test 3 · 收紧 tau_max（约束真的顶到）
    // ==========================================
    std::printf("\n[Test 3] 收紧 tau_max\n");
    {
        const Eigen::Vector2d qd(0.0, 0.0);
        const Eigen::Vector2d a_des(1.0, -0.5);

        const arm::WBCResult r10 = arm::wbc_solve(q, qd, a_des, 10.0, 1e-8);
        EXPECT_NEAR(r10.tau(0), 10.0,           1e-6, "3a tau_max=10 -> tau(0)=10");
        EXPECT_NEAR(r10.tau(1),  0.8034645871, 1e-6, "3b tau_max=10 -> tau(1)");

        const arm::WBCResult r5 = arm::wbc_solve(q, qd, a_des, 5.0, 1e-8);
        EXPECT_NEAR(r5.tau(0), 5.0,           1e-6, "3c tau_max=5 -> tau(0)=5");
        EXPECT_NEAR(r5.tau(1), 0.0181969772, 1e-6, "3d tau_max=5 -> tau(1)");

        const arm::WBCResult r2 = arm::wbc_solve(q, qd, a_des, 2.0, 1e-8);
        EXPECT_NEAR(r2.tau(0),  2.0,          1e-6, "3e tau_max=2 -> tau(0)=2");
        EXPECT_NEAR(r2.tau(1), -0.4529635887, 1e-6, "3f tau_max=2 -> tau(1)");
    }

    // ==========================================
    // Test 4 · 动态（qd ≠ 0）
    // ==========================================
    std::printf("\n[Test 4] 动态 QP vs cvxpy (qd=(1.3,-0.8))\n");
    {
        const Eigen::Vector2d qd(1.3, -0.8);
        const Eigen::Vector2d a_des(1.0, -0.5);

        const arm::WBCResult r = arm::wbc_solve(q, qd, a_des, 50.0, 1e-8);
        EXPECT_TRUE(r.ok, "4a wbc_solve ok");
        EXPECT_NEAR(r.tau(0), 16.1878160664, 1e-6, "4b tau(0) vs cvxpy");
        EXPECT_NEAR(r.tau(1),  1.8712982269, 1e-6, "4c tau(1) vs cvxpy");

        const arm::WBCResult r10 = arm::wbc_solve(q, qd, a_des, 10.0, 1e-8);
        EXPECT_NEAR(r10.tau(0), 10.0,          1e-6, "4d tau_max=10 -> tau(0)=10");
        EXPECT_NEAR(r10.tau(1),  0.8994799203, 1e-6, "4e tau_max=10 -> tau(1)");
    }

    std::printf("\n=== %s ===\n", g_fail == 0 ? "ALL PASS" : "FAILURES");
    return g_fail == 0 ? 0 : 1;
}
