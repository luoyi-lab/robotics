#pragma once

#include <Eigen/Dense> // 必须包含，因为用到了 Eigen::Vector2d / Matrix2d

namespace arm {

// 数值 IK 一次求解的结果
struct IKResult {
    Eigen::Vector2d q;      // 解出来的关节角
    int iters;              // 实际迭代次数
    bool converged;         // 是否在 max_iters 内达到 tol
    double err;             // 最终末端误差 ‖fk(q) - target‖
};

// 两连杆数值逆运动学：阻尼最小二乘（DLS）
//   Δq = (JᵀJ + λ²I)⁻¹ Jᵀ · (target - fk(q))
//   λ = 0 退化为普通最小二乘；θ2 = 0 时 JᵀJ 奇异，必须靠 λ > 0
IKResult ik2link_dls(const Eigen::Vector2d& target,
                     const Eigen::Vector2d& q0,
                     double L1, double L2,
                     double lambda = 0.01,
                     int max_iters = 200,
                     double tol = 1e-9);

// 加分项：Levenberg-Marquardt (自适应 DLS)
IKResult ik2link_lm(const Eigen::Vector2d& target, 
                    const Eigen::Vector2d& q0, 
                    double L1, double L2,
                    double lambda = 0.01, 
                    int max_iters = 200, 
                    double tol = 1e-9);                 
} // namespace arm