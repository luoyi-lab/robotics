#include "arm/kinematics.hpp"
#include <cmath>
#include <cstdio>
#include <iostream>

static int g_fail = 0;

static void EXPECT_NEAR(double got, double want, double tol, const char* what) {
    if (std::fabs(got - want) > tol) {
        std::printf("[FAIL] %-42s got %.12f want %.12f\n", what, got, want);
        ++g_fail;
    } else {
        std::printf("[ ok ] %-42s %.12f\n", what, got);
    }
}

static void EXPECT_TRUE(bool c, const char* what) {
    if (!c) { std::printf("[FAIL] %-42s\n", what); ++g_fail; }
    else    { std::printf("[ ok ] %-42s\n", what); }
}
// 2x2 行列式：ad - bc
static double det2(const Eigen::Matrix2d& M) {
    return M(0, 0) * M(1, 1) - M(0, 1) * M(1, 0);
}
// 数值雅可比：中心差分。和解析解是完全独立的实现，用来对账。
static Eigen::Matrix2d numeric_jacobian(double t1, double t2,
                                        double L1, double L2, double h) {
    Eigen::Matrix2d Jn;
    double q[2] = {t1, t2};

    for (int j = 0; j < 2; ++j) {
        const double save = q[j];

        q[j] = save + h;
        const Eigen::Matrix4d Tp = arm::fk2link(q[0], q[1], L1, L2);
        const Eigen::Vector2d xp(Tp(0, 3), Tp(1, 3));

        q[j] = save - h;
        const Eigen::Matrix4d Tm = arm::fk2link(q[0], q[1], L1, L2);
        const Eigen::Vector2d xm(Tm(0, 3), Tm(1, 3));

        q[j] = save;                                  // ← 恢复，别忘了
        Jn.col(j) = (xp - xm) / (2.0 * h);            // ← 一次写一整列
    }
    return Jn;
}

int main() {
    std::printf("--- kinematics ---\n");

    // 0) 先验「这确实是个合法齐次变换」—— 最后一行必须是 [0 0 0 1]
    {
        const Eigen::Matrix4d T = arm::fk2link(0.3, 0.7, 1.0, 1.0);
        EXPECT_TRUE(T(3, 3) == 1.0, "0a 齐次矩阵右下角 = 1");
        EXPECT_TRUE(T.row(3).head<3>().norm() == 0.0, "0b 最后一行前三项 = 0");
    }

    // 1) 两连杆正运动学
    const Eigen::Matrix4d T = arm::dh(0.3, 0.0, 1.0, 0.0) * arm::dh(0.7, 0.0, 1.0, 0.0);
    EXPECT_NEAR(T(0, 3), 1.495639, 1e-6, "1a 末端 x");
    EXPECT_NEAR(T(1, 3), 1.136991, 1e-6, "1b 末端 y");
    EXPECT_NEAR(T(2, 3), 0.0,      1e-12, "1c 末端 z");
    EXPECT_NEAR(std::atan2(T(1, 0), T(0, 0)), 1.0, 1e-12, "1d 末端角度");

    // 2) 负角度
    {
        const Eigen::Matrix4d A = arm::dh(-0.3, 0.0, 1.0, 0.0);
        EXPECT_NEAR(A(0, 0),  0.955336, 1e-6, "2a cos(-0.3)");
        EXPECT_NEAR(A(1, 0), -0.295520, 1e-6, "2b sin(-0.3) 是负的");
    }

    // 3) 3D: alpha = pi/2
    {
        const Eigen::Matrix4d B = arm::dh(0.5, 0.2, 0.8, M_PI / 2);
        EXPECT_NEAR(B(0, 0), 0.877583, 1e-6, "3a 3D: R00");
        EXPECT_NEAR(B(0, 2), 0.479426, 1e-6, "3b 3D: R02 = sin(th)sin(al)");
        EXPECT_NEAR(B(1, 2), -0.877583, 1e-6, "3c 3D: R12");
        EXPECT_NEAR(B(2, 3), 0.2,      1e-12, "3d 3D: z 平移 = d");
    }

    // 4) 闭式逆: T * T^-1 = I
    {
        const Eigen::Matrix4d Ti = arm::fast_inverse(T);
        EXPECT_NEAR((T * Ti - Eigen::Matrix4d::Identity()).norm(), 0.0, 1e-12, "4a T * T^-1 = I");
    }

    // 5) 闭式逆和通用逆一致
    {
        const Eigen::Matrix4d Ti = arm::fast_inverse(T);
        EXPECT_NEAR((Ti - T.inverse()).norm(), 0.0, 1e-9, "5 闭式逆 = 通用逆");
    }

    // 6) 二次求逆回到原矩阵
    {
        const Eigen::Matrix4d Ti = arm::fast_inverse(T);
        EXPECT_NEAR((arm::fast_inverse(Ti) - T).norm(), 0.0, 1e-9, "6 inv(inv(T)) = T");
    }

    // 7) 全零参数 = 单位阵
    {
        const Eigen::Matrix4d I0 = arm::dh(0.0, 0.0, 0.0, 0.0);
        EXPECT_NEAR((I0 - Eigen::Matrix4d::Identity()).norm(), 0.0, 1e-15, "7 dh(0,0,0,0) = I");
    }
    
    // ===== fk2link（两连杆正运动学）=====
    // 8) 老熟人：0.3 / 0.7，等长连杆
    {
        const Eigen::Matrix4d T = arm::fk2link(0.3, 0.7, 1.0, 1.0);
        EXPECT_NEAR(T(0, 3), 1.495639, 1e-6, "8a fk2link 末端 x");
        EXPECT_NEAR(T(1, 3), 1.136991, 1e-6, "8b fk2link 末端 y");
        EXPECT_NEAR(T(2, 3), 0.0,      1e-12, "8c fk2link 末端 z");
        EXPECT_NEAR(std::atan2(T(1, 0), T(0, 0)), 1.0, 1e-12, "8d 末端角度 = θ1+θ2");
    }

    // 9) 全零：伸直，末端在 (L1+L2, 0)
    {
        const Eigen::Matrix4d T = arm::fk2link(0.0, 0.0, 1.0, 1.0);
        EXPECT_NEAR(T(0, 3), 2.0, 1e-12, "9a 伸直 x = L1+L2");
        EXPECT_NEAR(T(1, 3), 0.0, 1e-12, "9b 伸直 y = 0");
    }

    // 10) 竖直：θ1 = π/2, θ2 = 0 → 末端在 (0, 2)
    {
        const Eigen::Matrix4d T = arm::fk2link(M_PI / 2.0, 0.0, 1.0, 1.0);
        EXPECT_NEAR(T(0, 3), 0.0, 1e-12, "10a 竖直 x = 0");
        EXPECT_NEAR(T(1, 3), 2.0, 1e-12, "10b 竖直 y = L1+L2");
    }

    // 11) 不等长连杆 + 非特殊角
    {
        const Eigen::Matrix4d T = arm::fk2link(0.3, 0.7, 2.0, 0.5);
        EXPECT_NEAR(T(0, 3), 2.180824, 1e-6, "11a L1=2 L2=0.5 末端 x");
        EXPECT_NEAR(T(1, 3), 1.011776, 1e-6, "11b L1=2 L2=0.5 末端 y");
    }

    // 12) 折返奇异位形：θ2 = π 时末端回到原点（L1 = L2 才成立）
    {
        const Eigen::Matrix4d T = arm::fk2link(0.0, M_PI, 1.0, 1.0);
        EXPECT_NEAR(T(0, 3), 0.0, 1e-12, "12a 折返时 x = 0");
        EXPECT_NEAR(T(1, 3), 0.0, 1e-12, "12b 折返时 y = 0");
    }

    // 13) 和 dh() 拼出来的结果必须完全一致（交叉验证）
    {
        const Eigen::Matrix4d A = arm::fk2link(0.3, 0.7, 1.0, 1.0);
        const Eigen::Matrix4d B = arm::dh(0.3, 0.0, 1.0, 0.0) * arm::dh(0.7, 0.0, 1.0, 0.0);
        EXPECT_NEAR((A - B).norm(), 0.0, 1e-15, "13 fk2link == dh1*dh2");
    }

    // 14) 雅可比解析解：三组参考值（我这边已实测）
    {
    Eigen::Matrix2d J = arm::jacobian2link(0.3, 0.7, 1.0, 1.0);
    EXPECT_NEAR(J(0, 0), -1.136991, 1e-6, "14a J00 (0.3,0.7,1,1)");
    EXPECT_NEAR(J(0, 1), -0.841471, 1e-6, "14b J01");
    EXPECT_NEAR(J(1, 0),  1.495639, 1e-6, "14c J10");
    EXPECT_NEAR(J(1, 1),  0.540302, 1e-6, "14d J11");
    }
    {
    Eigen::Matrix2d J = arm::jacobian2link(0.0, 0.0, 1.0, 1.0);
    EXPECT_NEAR(J(0, 0),  0.0, 1e-12, "14e 伸直 J00 = 0");
    EXPECT_NEAR(J(0, 1),  0.0, 1e-12, "14f 伸直 J01 = 0");
    EXPECT_NEAR(J(1, 0),  2.0, 1e-12, "14g 伸直 J10 = L1+L2");
    EXPECT_NEAR(J(1, 1),  1.0, 1e-12, "14h 伸直 J11 = L2");
    }
    {
    Eigen::Matrix2d J = arm::jacobian2link(1.2, -0.5, 2.0, 0.5);
    EXPECT_NEAR(J(0, 0), -2.186187, 1e-6, "14i J00 (1.2,-0.5,2,0.5)");
    EXPECT_NEAR(J(0, 1), -0.322109, 1e-6, "14j J01");
    EXPECT_NEAR(J(1, 0),  1.107137, 1e-6, "14k J10");
    EXPECT_NEAR(J(1, 1),  0.382421, 1e-6, "14l J11");
    }

    // 15) 解析解 vs 数值差分（第一组参数）
    {
    const double h = 1e-6;
    const Eigen::Matrix2d Ja = arm::jacobian2link(0.3, 0.7, 1.0, 1.0);
    const Eigen::Matrix2d Jn = numeric_jacobian(0.3, 0.7, 1.0, 1.0, h);
    std::printf("     解析 = [[%.9f, %.9f], [%.9f, %.9f]]\n", Ja(0,0), Ja(0,1), Ja(1,0), Ja(1,1));
    std::printf("     数值 = [[%.9f, %.9f], [%.9f, %.9f]]\n", Jn(0,0), Jn(0,1), Jn(1,0), Jn(1,1));
    EXPECT_NEAR((Ja - Jn).norm(), 0.0, 1e-9, "15 解析 == 数值差分 (0.3,0.7,1,1)");
    }
    // 16) 第二组参数（L1=2，误差会大一倍，所以容差还是 1e-9）
    {
    const double h = 1e-6;
    const Eigen::Matrix2d Ja = arm::jacobian2link(1.2, -0.5, 2.0, 0.5);
    const Eigen::Matrix2d Jn = numeric_jacobian(1.2, -0.5, 2.0, 0.5, h);
    std::printf("     解析 = [[%.9f, %.9f], [%.9f, %.9f]]\n", Ja(0,0), Ja(0,1), Ja(1,0), Ja(1,1));
    std::printf("     数值 = [[%.9f, %.9f], [%.9f, %.9f]]\n", Jn(0,0), Jn(0,1), Jn(1,0), Jn(1,1));
    EXPECT_NEAR((Ja - Jn).norm(), 0.0, 1e-9, "16 第二组参数也对上");
    }
    // 17) h 不是越小越好 —— 打一张误差表，看 U 形
    {
    const Eigen::Matrix2d Ja = arm::jacobian2link(0.3, 0.7, 1.0, 1.0);
    std::printf("        h      |  |J_数值 - J_解析|_F\n");
    std::printf("     ----------+---------------------\n");
    for (double h : {1e-3, 1e-4, 1e-5, 1e-6, 1e-8, 1e-10, 1e-12}) {
        const Eigen::Matrix2d Jn = numeric_jacobian(0.3, 0.7, 1.0, 1.0, h);
        std::printf("      %8.1e |  %.4e\n", h, (Ja - Jn).norm());
    }
    const Eigen::Matrix2d J_ok    = numeric_jacobian(0.3, 0.7, 1.0, 1.0, 1e-6);
    const Eigen::Matrix2d J_small = numeric_jacobian(0.3, 0.7, 1.0, 1.0, 1e-12);
    EXPECT_TRUE((Ja - J_small).norm() > (Ja - J_ok).norm() * 100.0,
                "17 h=1e-12 比 h=1e-6 差 100 倍以上");
    }

    // 18) Eigen 两件套：block 取子块 + Map 映射裸数组
    {
    const Eigen::Matrix4d T = arm::fk2link(0.3, 0.7, 1.0, 1.0);

    // ① block<行,列>(起始行, 起始列) —— 模板参数用尖括号
    const Eigen::Matrix2d R = T.block<2, 2>(0, 0);
    EXPECT_NEAR(R(0, 0), std::cos(1.0), 1e-12, "18a block 左上 2x2 = 旋转 R00");
    EXPECT_NEAR(R(0, 1), -std::sin(1.0), 1e-12, "18b block R01");
    }
    {
    // ② Map：把裸数组当成矩阵来用（不拷贝，直接指向）
    double raw[4] = {1.0, 2.0, 3.0, 4.0};
    Eigen::Map<Eigen::Matrix2d> M(raw);

    EXPECT_NEAR(M(0, 0), 1.0, 0.0, "18c M00 = raw[0]");
    EXPECT_NEAR(M(1, 0), 2.0, 0.0, "18d M10 = raw[1]  ← 列主序！不是 M01");
    EXPECT_NEAR(M(0, 1), 3.0, 0.0, "18e M01 = raw[2]");
    EXPECT_NEAR(M(1, 1), 4.0, 0.0, "18f M11 = raw[3]");

    // ③ 改 Map 就是改原数组（它俩是同一块内存）
    M(1, 1) = 99.0;
    EXPECT_TRUE(raw[3] == 99.0, "18g 改 Map = 改原数组");
    }

    // 19) det(J) = L1·L2·sin(θ2) —— 三组参数交叉验证
    {
    const Eigen::Matrix2d J = arm::jacobian2link(0.3, 0.7, 1.0, 1.0);
    EXPECT_NEAR(det2(J), 1.0 * 1.0 * std::sin(0.7), 1e-12, "19a det=0.644218 (0.3,0.7,1,1)");
    }
    {
    const Eigen::Matrix2d J = arm::jacobian2link(1.2, -0.5, 2.0, 0.5);
    EXPECT_NEAR(det2(J), 2.0 * 0.5 * std::sin(-0.5), 1e-12, "19b det=-0.479426 (1.2,-0.5,2,0.5)");
    }
    {
    const Eigen::Matrix2d J = arm::jacobian2link(0.5, 2.0, 1.5, 0.8);
    EXPECT_NEAR(det2(J), 1.5 * 0.8 * std::sin(2.0), 1e-12, "19c det=1.091157 (0.5,2.0,1.5,0.8)");
    }

    // 20) 伸直奇异：θ2 = 0 时 det = 0，且两列共线
    {
    const Eigen::Matrix2d J = arm::jacobian2link(0.3, 0.0, 1.0, 1.0);
    EXPECT_NEAR(det2(J), 0.0, 1e-15, "20a θ2=0 伸直 → det = 0");

    const Eigen::Vector2d c0 = J.col(0);
    const Eigen::Vector2d c1 = J.col(1);
    EXPECT_NEAR((c1 - 0.5 * c0).norm(), 0.0, 1e-15,
                "20b θ2=0 两列共线：col1 = L2/(L1+L2)·col0");
    }

    // 21) 折返奇异：θ2 = π 时 det = 0
    {
    const Eigen::Matrix2d J = arm::jacobian2link(0.3, M_PI, 1.0, 1.0);
    EXPECT_NEAR(det2(J), 0.0, 1e-15, "21 θ2=π 折返 → det = 0");
    }

    // 22) θ2 → 0 时 J⁻¹ 放大倍数按 1/θ2 发散
    {
    const Eigen::Vector2d dx(0.001, 0.0);     // 末端只想动 1 mm

    const double g1 = (arm::jacobian2link(0.3, 1e-1, 1.0, 1.0).inverse() * dx).norm() / dx.norm();
    const double g2 = (arm::jacobian2link(0.3, 1e-3, 1.0, 1.0).inverse() * dx).norm() / dx.norm();
    const double g3 = (arm::jacobian2link(0.3, 1e-5, 1.0, 1.0).inverse() * dx).norm() / dx.norm();

    std::printf("     θ2=1e-1 → 放大 %10.1f 倍\n", g1);
    std::printf("     θ2=1e-3 → 放大 %10.1f 倍\n", g2);
    std::printf("     θ2=1e-5 → 放大 %10.1f 倍\n", g3);

    EXPECT_NEAR(g1, 20.9,     1.0,    "22a θ2=1e-1 ≈ 20.9 倍");
    EXPECT_NEAR(g2, 2135.8,   50.0,   "22b θ2=1e-3 ≈ 2136 倍");
    EXPECT_NEAR(g3, 213619.3, 5000.0, "22c θ2=1e-5 ≈ 213619 倍");
    EXPECT_TRUE(g2 > g1 * 50.0, "22d 缩小 100 倍 → 放大至少 50 倍");
    EXPECT_TRUE(g3 > g2 * 50.0, "22e 再缩小 100 倍 → 再放大至少 50 倍");
    }

    std::printf("\n");
    if (g_fail == 0) { std::printf("All kinematics tests passed!\n"); return 0; }
    std::printf("kinematics: %d failed\n", g_fail);
    return 1;
}