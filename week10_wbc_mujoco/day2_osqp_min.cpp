// W10 Day 2 · OSQP 最小 QP 验证（C++）
//
//   min  ½‖x − 3‖²
//   s.t. x ≥ 1        →  预期 x = 3
//
//   把约束改成 x ≤ 2  →  预期 x = 2
//
// 第二个答案变成 2，才说明【约束真的接管了】（见 W9 的教训：先确认旋钮连着没有）
//
// 编译（注意三个路径，缺一个都会失败）:
//   g++ -std=c++17 day2_osqp_min.cpp \
//       -I ~/.local/include/osqp \
//       -L ~/.local/lib -losqp -Wl,-rpath,$HOME/.local/lib -lm \
//       -o day2_osqp_min
//
// 运行:
//   ./day2_osqp_min

#include "osqp.h"
#include <cstdio>
#include <cmath>

// 解一个 1 维 QP:  min ½‖x−3‖²  s.t.  l ≤ x ≤ u
// 返回解出来的 x
static double solve_1d(double l, double u) {
    // ½‖x−3‖² = ½x² − 3x + 4.5
    // OSQP 的标准形式:  min ½ xᵀ P x + qᵀ x  s.t.  l ≤ A x ≤ u
    //   ⇒  P = [1],  q = [−3]
    OSQPFloat P_x[1] = {1.0};
    OSQPInt   P_i[1] = {0};
    OSQPInt   P_p[2] = {0, 1};      // CSC 列指针，n+1 个

    OSQPFloat q[1]   = {-3.0};

    OSQPFloat A_x[1] = {1.0};       // A = [1]  ⇒  约束就是 l ≤ x ≤ u
    OSQPInt   A_i[1] = {0};
    OSQPInt   A_p[2] = {0, 1};

    OSQPFloat ll[1] = {l};
    OSQPFloat uu[1] = {u};

    OSQPInt n = 1, m = 1;

    OSQPSettings*  settings = OSQPSettings_new();
    OSQPSolver*    solver   = nullptr;
    OSQPCscMatrix* P = OSQPCscMatrix_new(n, n, 1, P_x, P_i, P_p);
    OSQPCscMatrix* A = OSQPCscMatrix_new(m, n, 1, A_x, A_i, A_p);

    osqp_setup(&solver, P, q, A, ll, uu, m, n, settings);
    osqp_solve(solver);

    double x  = solver->solution->x[0];
    int    st = (int)solver->info->status_val;

    osqp_cleanup(solver);
    OSQPCscMatrix_free(A);
    OSQPCscMatrix_free(P);
    OSQPSettings_free(settings);

    std::printf("  约束 [%g, %g]  ->  x = %.6f   status = %d\n", l, u, x, st);
    return x;
}

int main() {
    std::printf("=== OSQP 最小 QP 验证 ===\n");
    std::printf("min 1/2 (x-3)^2\n\n");

    double x1 = solve_1d(1.0, 1e20);    // x ≥ 1
    double x2 = solve_1d(-1e20, 2.0);   // x ≤ 2

    std::printf("\n");
    std::printf("  情况1 (x>=1) 期望 3, 实际 %.6f  ->  %s\n",
                x1, std::fabs(x1 - 3.0) < 1e-2 ? "PASS" : "FAIL");
    std::printf("  情况2 (x<=2) 期望 2, 实际 %.6f  ->  %s\n",
                x2, std::fabs(x2 - 2.0) < 1e-2 ? "PASS" : "FAIL");

    // 两个都对才说明：OSQP 能用 + 约束真的在起作用
    return 0;
}
