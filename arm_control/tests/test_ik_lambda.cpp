#include "arm/ik.hpp"
#include <iostream>
#include <iomanip>
#include <cmath>
#include <random>
#include <vector>
#include <cstdio>

int main() {
    // Part A: 100组随机测试 × 6个 Lambda
    std::printf("=== Part A: 100组随机测试扫描 ===\n");
    std::vector<double> lambdas = {0.0, 0.0001, 0.001, 0.01, 0.1, 1.0};
    
    std::printf("%-8s | %-8s | %-10s | %-10s\n", "Lambda", "收敛率", "平均迭代", "最大迭代");
    std::printf("----------------------------------------------------\n");

    const int N_SEEDS = 10;      // ← 新增
    const int N_CASES = 100;     // ← 新增

    for (double lam : lambdas) {
        int success = 0;
        int total_iters = 0;
        int max_iters = 0;

        for (int seed = 0; seed < N_SEEDS; ++seed) {        // ← 新增这层
            std::mt19937 rng(42 + seed);                    // ← 种子变化
            std::uniform_real_distribution<double> dist_r(0.1, 1.9);
            std::uniform_real_distribution<double> dist_th(0.0, 2 * M_PI);
            std::uniform_real_distribution<double> dist_q(-M_PI, M_PI);

            for (int i = 0; i < N_CASES; ++i) {
                double r  = dist_r(rng);
                double th = dist_th(rng);
                Eigen::Vector2d target(r * std::cos(th), r * std::sin(th));
                Eigen::Vector2d q0(dist_q(rng), dist_q(rng));

                auto res = arm::ik2link_dls(target, q0, 1.0, 1.0, lam, 200);
                if (res.converged) {
                    success++;
                    total_iters += res.iters;
                    if (res.iters > max_iters) max_iters = res.iters;
                }
            }
        }

        double success_rate = 100.0 * success / (N_SEEDS * N_CASES);   // ← 改分母
        double avg_iters = success > 0 ? (double)total_iters / success : 0;
        std::printf("%-8.4f | %7.1f%% | %10.1f | %10d\n",
                    lam, success_rate, avg_iters, max_iters);
    }


    // Part B: 目标沿 +x 轴逼近奇异点 (r -> 2.0)
    std::printf("\n=== Part B: 目标逼近奇异点 (q0=(0.5, 0.5)) ===\n");
    std::vector<double> target_rs = {1.5, 1.9, 1.99, 1.999, 1.9999};
    std::vector<double> test_lambdas = {0.0, 0.001, 0.01, 0.1, 1.0};

    std::printf("%-8s | ", "Target");
    for (double lam : test_lambdas) std::printf("lam=%-6.3f | ", lam);
    std::printf("\n----------------------------------------------------\n");

    for (double r : target_rs) {
        Eigen::Vector2d target(r, 0.0);
        Eigen::Vector2d q0(0.5, 0.5);
        std::printf("r=%-6.4f | ", r);

        for (double lam : test_lambdas) {
            auto res = arm::ik2link_dls(target, q0, 1.0, 1.0, lam, 200);
            if (res.converged) {
                std::printf("OK %-3d    | ", res.iters);
            } else {
                std::printf("FAIL     | ");
            }
        }
        std::printf("\n");
    }

    // Part C: 证明 Lambda 影响的是“速度”而非“精度”
    std::printf("\n=== Part C: 目标 (2.0, 0) 的收敛速度 ===\n");
    Eigen::Vector2d target_c(2.0, 0.0);
    Eigen::Vector2d q0_c(0.5, 0.5);
    std::vector<int> iter_limits = {200, 2000, 20000};
    std::vector<double> lambdas_c = {0.0, 0.001, 0.01, 0.1};

    std::printf("%-8s | ", "Lambda");
    for (int lim : iter_limits) std::printf("max_%-6d | ", lim);
    std::printf("\n----------------------------------------------------\n");

    for (double lam : lambdas_c) {
        std::printf("%-8.3f | ", lam);
        for (int lim : iter_limits) {
            auto res = arm::ik2link_dls(target_c, q0_c, 1.0, 1.0, lam, lim);
            std::printf("%.1e | ", res.err);
        }
        std::printf("\n");
    }
    std::printf("\n");
    return 0;
}