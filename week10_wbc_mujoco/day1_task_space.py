import numpy as np
import pybullet as p
import os

URDF = os.path.expanduser('~/robotics/week09_constraint_ik/arm2link.urdf')
# ======================================================
# Part 1 · 质量矩阵M
# ======================================================
# ============ 路 A：你手推的公式 ============
def mass_matrix_analytic(q1, q2, L1, L2, m1, m2, I1, I2, r1, r2):
    """r1/r2 = 质心到各自关节的距离（这里都是 L/2）"""
    c2 = np.cos(q2)
    M11 = I1 + I2 + m1*r1**2 + m2*(L1**2 + r2**2 + 2*L1*r2*c2)
    M12 = I2 + m2*(r2**2 + L1*r2*c2)
    M22 = I2 + m2*r2**2
    return np.array([[M11, M12], [M12, M22]])

# ============ 起环境 ============
p.connect(p.DIRECT)
arm = p.loadURDF(URDF, useFixedBase=True)

# 参数从引擎读，不假设
d1 = p.getDynamicsInfo(arm, 0)  # d1是12组参数的返回值
# d1[ 0] = 1.0                                    ← 质量
# d1[ 1] = 0.5                                    ← 侧向摩擦系数
# d1[ 2] = (0.0006, 0.083633, 0.083633)           ← 绕自身三轴的转动惯量 (ixx, iyy, izz)
# d1[ 3] = (0.5, 0.0, 0.0)                        ← 质心相对连杆坐标系的偏移
# d1[ 4] = (0.0, 0.0, 0.0, 1.0)                   ← 惯量主轴朝向（四元数）
# d1[ 5] = 0.0                                    ← 恢复系数
# d1[ 6] = 0.0                                    ← 滚动摩擦
# d1[ 7] = 0.0                                    ← 自旋摩擦
# d1[ 8] = -1.0                                   ← 接触阻尼
# d1[ 9] = -1.0                                   ← 接触刚度
# d1[10] = 2                                      ← body 类型
# d1[11] = 0.001                                  ← 碰撞 margin
m1, I1, r1 = d1[0], d1[2][2], d1[3][0]      # 质量、绕z转动惯量、质心x
d2 = p.getDynamicsInfo(arm, 1)
m2, I2, r2 = d2[0], d2[2][2], d2[3][0]
L1, L2 = 1.0, 1.0
# ============ 路 B + 对账 ============
rng = np.random.default_rng(0)
worst = 0.0
for i in range(100):
    q = rng.uniform(-np.pi, np.pi, 2)                  # 随机一个关节角
    M_a = mass_matrix_analytic(q[0], q[1], L1, L2, m1, m2, I1, I2, r1, r2)  # 路A算出来的M
    M_b = np.array(p.calculateMassMatrix(arm, [q[0], q[1]])).reshape(2, 2)  # 路B算出来的M
    worst = max(worst, np.abs(M_a - M_b).max())

print(f'Part1 最大误差: {worst:.3e}')


# ======================================================
# Part 2 · 操作空间惯量
# ======================================================
def jacobian(q1, q2):
    """ẋ = J·q̇   —— W8 Day 5 推过，2×2"""
    s1, c1 = np.sin(q1), np.cos(q1)
    s12, c12 = np.sin(q1 + q2), np.cos(q1 + q2)
    return np.array([[-L1*s1 - L2*s12, -L2*s12],
                     [ L1*c1 + L2*c12,  L2*c12]])


def task_space_inertia(q1, q2):
    """Λ = (J·M⁻¹·Jᵀ)⁻¹     纯 numpy，不需要 pybullet"""
    J = jacobian(q1, q2)
    M = mass_matrix_analytic(q1, q2, L1, L2, m1, m2, I1, I2, r1, r2)
    return np.linalg.inv(J @ np.linalg.inv(M) @ J.T)


print()
print('=' * 62)
print('Part 2 · 操作空间惯量 Λ 随 q2 的变化')
print('=' * 62)
print(f'{"q2":>8} | {"cond(Λ)":>12} | {"λ_min":>10} | {"λ_max":>14}')
print('-' * 56)
q2s = np.linspace(0.001, np.pi, 50)
for i, q2 in enumerate(q2s):
    Lam = task_space_inertia(0.5, q2)
    ev = np.linalg.eigvalsh(Lam)
    c = np.linalg.cond(Lam)
    # 每隔 5 个打印一次，但第一行和最后一行一定打印
    if i % 5 == 0 or i == len(q2s) - 1:
        print(f'{q2:8.4f} | {c:12.3e} | {ev[0]:10.4f} | {ev[-1]:14.4f}')
print()
print('  读法：')
print('    q2 -> 0    手臂伸直  ->  lambda_max 爆到 1e5 量级')
print('    q2 ~ 1.5   最舒服    ->  lambda_max ~ 1.4')
print('    q2 -> pi   完全折返  ->  lambda_max 爆到 1e15 量级')
print()

# ---- 2b: 两种写法是不是一样 ----
print('=' * 62)
print('Part 2b · 验证 (JM⁻¹Jᵀ)⁻¹ = J⁻ᵀ·M·J⁻¹')
print('=' * 62)
q1, q2 = 0.5, 0.7
J = jacobian(q1, q2)
M = mass_matrix_analytic(q1, q2, L1, L2, m1, m2, I1, I2, r1, r2)
A = np.linalg.inv(J @ np.linalg.inv(M) @ J.T)
B = np.linalg.inv(J).T @ M @ np.linalg.inv(J)
print(f'  最大差 = {np.abs(A - B).max():.3e}')
print()

# ---- 2c: 对称性 + 正定性 ----
print('=' * 62)
print('Part 2c · Λ 对称性与正定性（200 组，跳过奇异附近）')
print('=' * 62)
worst_sym = 0.0
min_eig = np.inf
n_ok = 0
for i in range(200):
    q1, q2 = rng.uniform(-np.pi, np.pi, 2)
    if abs(np.sin(q2)) < 0.05:          # 奇异附近 Λ 没有有限值，测特征值没意义
        continue
    Lam = task_space_inertia(q1, q2)
    worst_sym = max(worst_sym, np.abs(Lam - Lam.T).max())
    min_eig = min(min_eig, np.linalg.eigvalsh(Lam).min())
    n_ok += 1
print(f'  有效样本 {n_ok} 组')
print(f'  最大不对称度 = {worst_sym:.3e}')
print(f'  最小特征值   = {min_eig:.6f}   (>0 即正定)')

p.disconnect()