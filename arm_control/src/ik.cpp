#include "arm/ik.hpp"
#include "arm/kinematics.hpp"
#include <cmath>

namespace arm {

IKResult ik2link_dls(const Eigen::Vector2d& target, const Eigen::Vector2d& q0,
                     double L1, double L2, double lambda, int max_iters, double tol) {
    Eigen::Vector2d q = q0;
    
    for (int it = 0; it <= max_iters; ++it) 
    {
        // 1) 正解
        const Eigen::Matrix4d T = fk2link(q(0), q(1), L1, L2);  // q(0), q(1)是关节角度 L1L2是关节长度
        const Eigen::Vector2d x(T(0, 3), T(1, 3));  // 取出末端xy坐标
        
        // 2) 误差
        const Eigen::Vector2d e = target - x;
        const double n = e.norm();
        
        if (n < tol) return {q, it, true, n};
        if (it == max_iters) break;
        
        // 3) 雅可比
        const Eigen::Matrix2d J = jacobian2link(q(0), q(1), L1, L2);
        
        // 4) DLS 一步
        const Eigen::Matrix2d A = J.transpose() * J + (lambda * lambda) * Eigen::Matrix2d::Identity();
        q += A.inverse() * J.transpose() * e;
    }
    
    // 失败返回，重新算一次最终误差
    const Eigen::Matrix4d T = fk2link(q(0), q(1), L1, L2);
    const Eigen::Vector2d x_final(T(0, 3), T(1, 3));
    return {q, max_iters, false, (target - x_final).norm()};
}

// 加分项：LM 算法
IKResult ik2link_lm(const Eigen::Vector2d& target, const Eigen::Vector2d& q0,
                    double L1, double L2, double lambda, int max_iters, double tol) 
{
    Eigen::Vector2d q = q0;
    double current_lambda = lambda;

    for (int it = 0; it <= max_iters; ++it) 
    {
        Eigen::Matrix4d T = fk2link(q(0), q(1), L1, L2);
        Eigen::Vector2d x(T(0, 3), T(1, 3));
        Eigen::Vector2d e = target - x;
        double n = e.norm();

        if (n < tol) return {q, it, true, n};
        if (it == max_iters) break;

        Eigen::Matrix2d J = jacobian2link(q(0), q(1), L1, L2);
        Eigen::Matrix2d A = J.transpose() * J + (current_lambda * current_lambda) * Eigen::Matrix2d::Identity();
        Eigen::Vector2d dq = A.inverse() * J.transpose() * e;
        
        Eigen::Vector2d q_new = q + dq;
        
        // 评估新误差
        Eigen::Matrix4d T_new = fk2link(q_new(0), q_new(1), L1, L2);
        Eigen::Vector2d e_new = target - Eigen::Vector2d(T_new(0, 3), T_new(1, 3));
        double n_new = e_new.norm();

        if (n_new < n) {
            // 变好了 即误差变小了：接受新步，减小阻尼（下次大胆点）
            q = q_new;
            current_lambda /= 2.0;   // 阻尼除2
        } else {
            // 变差了：拒绝新步，增大阻尼（下次稳一点）
            current_lambda *= 2.0;  // 阻尼乘2
            if (current_lambda > 1e6) break; 
            /*当目标点超出机械臂的物理工作空间（比如目标为 (2.01, 0)，而总长只有 2.0，且受限于奇异点），控制器无论怎么走都走不到。
            此时，n_new < n 永远不成立，它会疯狂进入 else 分支，把 current_lambda 无限翻倍，直到膨胀到10^58
            这种天文数字。然后白白跑完 max_iters=200 次循环，浪费 CPU 算力。
            加 cap 的意义：如果λ>10^6，意味着步长已经小到几乎静止了，系统明白“我永远也走不到了”。直接 break 退出循环
            */
        }
    }

    Eigen::Matrix4d T = fk2link(q(0), q(1), L1, L2);
    Eigen::Vector2d x_final(T(0, 3), T(1, 3));
    return {q, max_iters, false, (target - x_final).norm()};
}

} // namespace arm