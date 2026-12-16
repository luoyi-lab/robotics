import numpy as np
import cvxpy as cp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


# 参数（与 W9/W10 保持一致）
L1 = L2 = 1.0
m1 = m2 = 1.0
r1 = r2 = 0.5
I1 = I2 = 0.08363333333333334   # 惯量取PyBullet用碰撞盒算出的真实值
G = 9.81


# 基础函数：FK / J / M / g / C / Jdot*qd
def fk(q):
    q1, q2 = q
    c1, s1 = np.cos(q1), np.sin(q1)
    c12, s12 = np.cos(q1+q2), np.sin(q1+q2)
    return np.array([
        L1*c1 + L2*c12,
        L1*s1 + L2*s12
    ])

def jacobian(q):
    q1, q2 = q
    s1, c1 = np.sin(q1), np.cos(q1)
    s12, c12 = np.sin(q1+q2), np.cos(q1+q2)
    return np.array([
        [-L1*s1 - L2*s12, -L2*s12],
        [ L1*c1 + L2*c12,  L2*c12]
    ])

def mass_matrix(q):
    q1, q2 = q
    c2 = np.cos(q2)
    M11 = I1 + I2 + m1*r1**2 + m2*(L1**2 + r2**2 + 2*L1*r2*c2)
    M12 = I2 + m2*(r2**2 + L1*r2*c2)
    M22 = I2 + m2*r2**2
    return np.array([[M11, M12], [M12, M22]])  # M(q)质量/惯性矩阵

def gravity(q):   # 重力项
    q1, q2 = q
    c1, c12 = np.cos(q1), np.cos(q1+q2)
    G1 = m1*G*r1*c1 + m2*G*(L1*c1 + r2*c12)
    G2 = m2*G*r2*c12
    return np.array([G1, G2])

def coriolis(q, qd):   # 科氏/离心项
    q1, q2 = q
    dq1, dq2 = qd
    s2 = np.sin(q2)
    # C(q,qd)*qd
    h1 = -m2*L1*r2*s2*(2*dq1*dq2 + dq2**2)
    h2 =  m2*L1*r2*s2*(dq1**2)
    return np.array([h1, h2])

def jdot_qd(q, qd):    # J̇·q̇项
    q1, q2 = q
    dq1, dq2 = qd
    c1, s1 = np.cos(q1), np.sin(q1)
    c12, s12 = np.cos(q1+q2), np.sin(q1+q2)
    return np.array([
        -L1*c1*dq1**2 - L2*c12*(dq1+dq2)**2,
        -L1*s1*dq1**2 - L2*s12*(dq1+dq2)**2
    ])


# 求解 QP
def solve_wbc_qp(q, qd, a_des, tau_max=50.0, eps=1e-8):
    M = mass_matrix(q)
    g = gravity(q)
    Cqd = coriolis(q, qd)
    h = Cqd + g
    J = jacobian(q)
    jdqd = jdot_qd(q, qd)
    
    M_inv = np.linalg.inv(M)
    
    tau = cp.Variable(2)
    # J * M^-1 * (tau - h) + Jdot*qdot - a_des
    acc_err = J @ M_inv @ (tau - h) + jdqd - a_des   # acc_err 是“实际末端加速度 − 期望加速度”的残差；
    cost = cp.sum_squares(acc_err) + eps * cp.sum_squares(tau)   # 代价函数
    cons = [tau >= -tau_max, tau <= tau_max]   # 条件限制
    
    prob = cp.Problem(cp.Minimize(cost), cons)
    prob.solve()
    if prob.status != "optimal":
        raise RuntimeError(f"WBC QP failed: {prob.status}")
    return np.array(tau.value).flatten()


# Part A：静态 QP vs 解析解   
# 在无约束 静止的情况下 理论上有解析解 用QP解出来的τ 去和解析解对账
def part_a():
    print("=== Part A: 静态 QP vs 解析解 ===")
    q = np.array([0.5, 0.7])
    qd = np.zeros(2)
    a_des = np.array([1.0, -0.5])
    
    M = mass_matrix(q)
    g = gravity(q)
    J = jacobian(q)
    M_inv = np.linalg.inv(M)
    
    # 解析解
    Lambda = np.linalg.inv(J @ M_inv @ J.T)
    tau_analytic = J.T @ Lambda @ a_des + g
    
    print(f"解析解: {tau_analytic}")
    
    for eps in [1e-8, 1e-10, 0.0]:   # ε·‖τ‖² 无约束时设ε 0 最精确
        tau_qp = solve_wbc_qp(q, qd, a_des, tau_max=50.0, eps=eps)
        diff = np.max(np.abs(tau_qp - tau_analytic))
        print(f"eps={eps:.1e}: tau={tau_qp}, max diff={diff:.3e}")

# ==========================================
# Part B：收紧 tau_max  解决“有约束后解析解为什么失效
# ==========================================
def part_b():
    print("\n=== Part B: 收紧 tau_max ===")
    q = np.array([0.5, 0.7])
    qd = np.zeros(2)
    a_des = np.array([1.0, -0.5])
    
    for tau_max in [50, 10, 5, 2]:  
        tau = solve_wbc_qp(q, qd, a_des, tau_max=tau_max, eps=1e-8)
        print(f"tau_max={tau_max:>3}: tau=[{tau[0]:.3f}, {tau[1]:.3f}]")
    # 根据Part A   tau=[13.70586074  1.38548307]  所以会发现tau_max从10开始 第一个关节被锁死了
    # 而且第二个关节也是在变化的 不是保持1.38548307不变

# Part C：动态闭环（进阶）  真实机械臂动起来之后 运动是什么样子的 约束怎么影响跟踪的
def part_c():
    print("\n=== Part C: 动态闭环（含科氏力/离心力） ===")
    q = np.array([0.2, -0.5])   # 初始位置
    qd = np.zeros(2)  # qd：初始关节角速度 [q̇1, q̇2] = [0, 0]，从静止开始。
    target = np.array([0.8, 0.6])  # 末端要去的目标位置 (0.8, 0.6)（世界坐标系）
    
    Kp = 25.0  # 任务空间 P 增益
    Kd = 10.0  # 任务空间 D 增益
    dt = 0.005
    steps = 2000
    
    for tau_max in [50.0, 10.0, 5.0, 2.0]:
        q = np.array([0.2, -0.5])
        qd = np.zeros(2)
        # 每次实验必须重置 q 和 qd 回初始状态，否则上一次的终点会污染下一次
        errs = []  # 记录每一步的末端误差范围
        taus = []  # 记录每一步求解出的关节力矩
        
        for _ in range(steps):  # 内层时间步循环
            x = fk(q)  # 当前末端位置（正运动学）
            J = jacobian(q)  # 当前雅可比矩阵
            xd = J @ qd  # 当前末端速度
            
            e = target - x  # 位置误差
            ed = np.zeros(2) - xd  # 速度误差
            a_des = Kp * e + Kd * ed  # 任务空间 PD 算出的期望末端加速度
            
            tau = solve_wbc_qp(q, qd, a_des, tau_max=tau_max, eps=1e-8)
            # 调用 WBC QP：输入当前状态 (q, qd) 、a_des、约束、ε 解出tau 加到taus = []里面
            taus.append(tau)
            
            M = mass_matrix(q)
            h = coriolis(q, qd) + gravity(q)
            qdd = np.linalg.inv(M) @ (tau - h)
            # q̈ = M⁻¹·(τ − h)  上述三行公式 根据电机实际出力和动力学算出来真实关节角加速度qdd

            qd = qd + qdd * dt
            q = q + qd * dt
            # 欧拉积分：先更新角速度，再用新角速度更新角度 真的让机械臂动起来
            
            errs.append(np.linalg.norm(target - fk(q)))
            # 用新的 q 算一次真实末端位置 fk(q)，记录到目标的距离
            
        print(f"tau_max={tau_max:>4}: 最终末端误差={errs[-1]:.4f}, max|tau|={np.max(np.abs(taus)):.3f}")

if __name__ == "__main__":
    part_a()
    part_b()
    part_c()