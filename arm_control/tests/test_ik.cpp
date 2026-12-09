#include "arm/ik.hpp"
#include "arm/kinematics.hpp"
#include <iostream>
#include <iomanip>
#include <cmath>
#include <random>
#include <cstdio>   // 用std::printf 必须要包含这个头文件

static int g_fail = 0;

void EXPECT_NEAR(double got, double want, double tol, const char* what) {
    if (std::fabs(got - want) > tol) {
        std::printf("[FAIL] %-42s got %12.6f want %12.6f\n", what, got, want);
        ++g_fail;
    } else {
        std::printf("[ ok ] %-42s %12.6f\n", what, got);
    }
}

void EXPECT_TRUE(bool c, const char* what) {
    if (!c) { std::printf("[FAIL] %-42s\n", what); ++g_fail; }
    else    { std::printf("[ ok ] %-42s\n", what); }
}

int main() {
    std::printf("--- IK (Inverse Kinematics) Tests ---\n");

    // ==========================================
    // 用例 1：正常目标能收敛
    // ==========================================
    std::printf("\n[Test 1] 正常目标收敛\n");
    {
        const arm::IKResult r = arm::ik2link_dls({0.5, 0.8}, {0.1, 0.1}, 1.0, 1.0, 0.01);
        EXPECT_TRUE(r.converged, "1a 正常目标收敛");
        EXPECT_TRUE(r.err < 1e-9, "1b 末端误差 < 1e-9");
        EXPECT_TRUE(r.iters >= 5 && r.iters <= 10, "1c 迭代次数在 5~10 之间");
    }

    // ==========================================
    // 用例 2：λ 扫描
    // ==========================================
    std::printf("\n[Test 2] Lambda 扫描 (目标 {0.5, 0.8})\n");
    {
        // 先打印数据（仅供参考）
        double lambdas[] = {0.0, 0.001, 0.01, 0.1, 1.0};
        for (double lam : lambdas) {
            const arm::IKResult r = arm::ik2link_dls({0.5, 0.8}, {0.1, 0.1}, 1.0, 1.0, lam);
            std::printf("  lambda = %.3f | 收敛: %d | 迭代次数: %d | 误差: %.2e\n", 
                        lam, r.converged, r.iters, r.err);
        }

        // 【修正问题 2】：光打印没用，必须加上断言“锁死”结果！
        std::printf("  (下面执行断言检查：)\n");
        const arm::IKResult r0 = arm::ik2link_dls({0.5, 0.8}, {0.1, 0.1}, 1.0, 1.0, 0.0);
        const arm::IKResult r10 = arm::ik2link_dls({0.5, 0.8}, {0.1, 0.1}, 1.0, 1.0, 1.0);
        
        EXPECT_TRUE(r0.iters >= 5 && r0.iters <= 8, "2a lambda=0 迭代 6±2");
        EXPECT_TRUE(r10.iters >= 50 && r10.iters <= 62, "2b lambda=1 迭代 56±6");
    }

    // ==========================================
    // 用例 3：从奇异点出发
    // ==========================================
    std::printf("\n[Test 3] 从奇异点出发 (q0 = {0.0, 0.0})\n");
    {
        const arm::IKResult bad = arm::ik2link_dls({0.5, 0.8}, {0.0, 0.0}, 1.0, 1.0, 0.0);
        EXPECT_TRUE(!bad.converged, "3a lambda=0 从奇异出发【不收敛】");

        const arm::IKResult good = arm::ik2link_dls({0.5, 0.8}, {0.0, 0.0}, 1.0, 1.0, 0.01);
        EXPECT_TRUE(good.converged, "3b lambda=0.01 从奇异出发【收敛】");
        EXPECT_TRUE(good.iters >= 5 && good.iters <= 10, "3c 迭代次数约 7 步");
    }

    // ==========================================
    // 用例 4：100 组随机
    // ==========================================
    std::printf("\n[Test 4] 100 组随机测试 (纯 DLS, lambda=0.01)\n");
    {
        std::mt19937 rng(19937); 
        std::uniform_real_distribution<double> dist_r(0.1, 1.9);
        std::uniform_real_distribution<double> dist_th(0.0, 2 * M_PI);
        std::uniform_real_distribution<double> dist_q(-M_PI, M_PI);

        int success_dls = 0;
        int success_lm = 0;
        const int N_TESTS = 100;

        for (int i = 0; i < N_TESTS; ++i) {
            double r = dist_r(rng);
            double th = dist_th(rng);
            Eigen::Vector2d target(r * std::cos(th), r * std::sin(th));
            Eigen::Vector2d q0(dist_q(rng), dist_q(rng));

            const arm::IKResult res_dls = arm::ik2link_dls(target, q0, 1.0, 1.0, 0.01);
            if (res_dls.converged) success_dls++;

            const arm::IKResult res_lm = arm::ik2link_lm(target, q0, 1.0, 1.0, 0.01);
            if (res_lm.converged) success_lm++;
        }

        std::printf("  纯 DLS 收敛率: %d%% (期望 90%%)\n", success_dls);
        std::printf("  LM 算法收敛率: %d%% (期望 100%%)\n", success_lm);
        
        EXPECT_TRUE(success_dls < 100, "4a 纯 DLS 有失败案例 (极限环 Bug)");
        EXPECT_TRUE(success_lm == 100, "4b LM 算法修复了 Bug，100% 收敛");
    }

    std::printf("\n");
    if (g_fail == 0) {
        std::printf("All IK tests passed!\n");
        return 0;
    }
    std::printf("IK tests failed: %d\n", g_fail);
    return 1;
}