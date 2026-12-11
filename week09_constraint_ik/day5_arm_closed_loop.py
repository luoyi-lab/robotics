import numpy as np
import pybullet as p
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import os


# 全局参数与物理常量
L1 = L2 = 1.0  # 杆长度
M1 = M2 = 1.0  # 杆质量
G = 9.81
DT = 0.005
N_STEPS = 4000  # 总步长 也确定了总时间
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."  # 获取当前文件路径 用来保存图片


# Part 1: Python 版运动学
def fk_py(q):
    t1, t2 = q[0], q[1]   # t1 t2是两个关节角
    x = L1 * np.cos(t1) + L2 * np.cos(t1 + t2)
    y = L1 * np.sin(t1) + L2 * np.sin(t1 + t2)
    return np.array([x, y])  # 通过关节角算出末端坐标

def jacobian_py(q):
    t1, t2 = q[0], q[1]
    J = np.zeros((2, 2))
    J[0, 0] = -L1 * np.sin(t1) - L2 * np.sin(t1 + t2)
    J[0, 1] = -L2 * np.sin(t1 + t2)
    J[1, 0] = L1 * np.cos(t1) + L2 * np.cos(t1 + t2)
    J[1, 1] = L2 * np.cos(t1 + t2)
    return J
# 上述定义雅可比矩阵 关节动一点点 末端怎么动？

def ik_dls(target, q0, lam=0.01, max_iters=50, tol=1e-9):
    q = np.array(q0, dtype=float)
    for _ in range(max_iters):
        e = target - fk_py(q)
        if np.linalg.norm(e) < tol: break
        J = jacobian_py(q)
        A = J.T @ J + (lam**2) * np.eye(2)  
        dq = np.linalg.inv(A) @ J.T @ e  # 这一行是DLS
        q += dq
    return q
# 上述是DLS阻尼最小二乘法逆运动学

# Part 2: 建 PyBullet 两连杆模型
def create_arm():
    p.connect(p.DIRECT)
    p.setTimeStep(DT)
    c1 = p.createCollisionShape(p.GEOM_BOX, halfExtents=[L1/2, 0.02, 0.02])
    c2 = p.createCollisionShape(p.GEOM_BOX, halfExtents=[L2/2, 0.02, 0.02])
    arm = p.createMultiBody(
        baseMass=0, baseCollisionShapeIndex=-1,
        linkMasses=[M1, M2], linkCollisionShapeIndices=[c1, c2], linkVisualShapeIndices=[-1, -1],
        linkPositions=[[0,0,0], [L1,0,0]], linkOrientations=[[0,0,0,1], [0,0,0,1]],
        linkInertialFramePositions=[[L1/2,0,0], [L2/2,0,0]], linkInertialFrameOrientations=[[0,0,0,1], [0,0,0,1]],
        linkParentIndices=[0, 1], linkJointTypes=[p.JOINT_REVOLUTE, p.JOINT_REVOLUTE], linkJointAxis=[[0,0,1], [0,0,1]]
    )
    for j in range(2):
        p.setJointMotorControl2(arm, j, p.VELOCITY_CONTROL, force=0)  # 关掉默认电机
    return arm

def get_ee_pos(arm):
    ls = p.getLinkState(arm, 1, computeForwardKinematics=True)
    com = np.array(ls[0])
    R = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)
    # 修复维度错误：只取 x, y
    return (com + R @ np.array([L2/2, 0, 0]))[:2] 
# ls[0] 返回的是质心坐标，不是末端。
# 用旋转矩阵 R 乘以从质心到末端的偏移量 [L2/2, 0, 0] 获得真实末端位置


# Part 3: 重力前馈
def gravity_ff(q):
    t1, t2 = q[0], q[1]
    l1, l2 = L1/2, L2/2
    G1 = M1 * G * l1 * np.cos(t1) + M2 * G * (L1 * np.cos(t1) + l2 * np.cos(t1 + t2))
    G2 = M2 * G * l2 * np.cos(t1 + t2)
    return np.array([G1, G2])
# 上述是重力前馈 用物理公式算好G1 G2

# Part 4: 核心仿真跑分引擎
def run_simulation(use_gravity, is_online, use_ff, use_pid_no_ff, target, q0):  # 是否加重力、是否在线 IK、是否加前馈、是否纯 PID
    arm = create_arm()
    p.setGravity(0, -G if use_gravity else 0, 0)
    
    q_ref_offline = ik_dls(target, q0)
    
    KP, KD = 200.0, 20.0
    KI = 100.0 if use_pid_no_ff else 0.0
    integral = np.zeros(2)
    
    P_history = []
    
    for j in range(2):
        p.resetJointState(arm, j, q0[j])
        
    for k in range(N_STEPS):
        st = [p.getJointState(arm, j) for j in range(2)]
        q = np.array([s[0] for s in st])
        qd = np.array([s[1] for s in st])
        # 时间步循环。从物理引擎读取真实关节角度 q 和角速度 qd
        if is_online:
            q_ref = ik_dls(target, q)
        else:
            q_ref = q_ref_offline
        # 计算目标关节角 q_ref。如果是在线 IK，就把当前真实状态喂给 DLS 重新算一次
        error = q_ref - q
        
        if use_pid_no_ff:
            integral += error * DT
            integral = np.clip(integral, -50, 50) # 简单抗饱和
        # 如果选的是 PID 模式，就累积误差，并做防爆钳位
        tau_ff = gravity_ff(q) if use_ff else np.zeros(2)  # 前馈 靠物理公式
        tau_fb = KP * error + KI * integral - KD * qd  # 反馈 靠PD或PID修正
        tau = tau_ff + tau_fb  # 最终相加得到的力矩
        
        p.setJointMotorControlArray(arm, [0, 1], p.TORQUE_CONTROL, forces=tau)
        p.stepSimulation()
        
        P_history.append(get_ee_pos(arm))
        # 给两个关节施加力矩，推进物理时间一步，记录末端轨迹。
    p.disconnect()
    ee_final = P_history[-1]
    error = np.linalg.norm(target - ee_final)
    return np.array(P_history), error


# Part 5: 主程序 (全英文图例 + 外置图例)
if __name__ == "__main__":
    target = np.array([0.5, 0.8])
    q0 = [0.1, 0.1]
    # 上述设置目标和初始位置
    # 将图例文字全部设置为英文
    scenarios = [
        ("1. No Gravity + Offline IK", False, False, False, False),
        ("2. No Gravity + Online IK", False, True, False, False),
        ("3. Gravity + Offline IK, No FF", True, False, False, False),
        ("4. Gravity + Online IK, No FF", True, True, False, False),
        ("5. Gravity + Online IK + FF", True, True, True, False),
        ("6. Gravity + Online IK + PID", True, True, False, True),
    ]
    
    print(f"{'Scenario':<32} | {'End-Effector Error':<15}")
    print("-" * 55)
    
    # 稍微把图放宽一点，给右侧图例留空间
    plt.figure(figsize=(10, 6)) 
    plt.plot(target[0], target[1], 'k*', markersize=15, label='Target')
    
    for name, g, online, ff, pid_only in scenarios:
        path, err = run_simulation(g, online, ff, pid_only, target, q0)
        print(f"{name:<29} | {err:.2e}")
        
        if pid_only:
            plt.plot(path[:, 0], path[:, 1], label=name, linestyle='--', linewidth=2)
        else:
            plt.plot(path[:, 0], path[:, 1], label=name, alpha=0.8)
        
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.title('End-Effector Trajectory: 6 Scenarios')
    plt.grid(True)
    
    # 【修改点 2】：把图例移到图表右侧外部
    # bbox_to_anchor=(1.05, 1) 表示图例左上角在图表右侧边缘外，顶部对齐
    # loc='upper left' 表示以图例的左上角为对齐点
    plt.legend(bbox_to_anchor=(1.05, 1), loc='upper left', borderaxespad=0.)
    
    # 保存时要用 bbox_inches='tight'，防止图例被裁切掉
    save_path = os.path.join(HERE, "day5_ee_compare_6.png")
    plt.savefig(save_path, dpi=150, bbox_inches='tight')
    print(f"\n✅ 图像已保存至: {save_path}")