import numpy as np
import pybullet as p
import os
from PIL import Image

# ==========================================
# 1. 基础参数
# ==========================================
L1 = L2 = 1.0
M1 = M2 = 1.0
G = 9.81
DT = 0.005
N_STEPS = 2000
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."

# ==========================================
# 2. 数学函数
# ==========================================
def fk_py(q):
    t1, t2 = q[0], q[1]
    return np.array([L1*np.cos(t1) + L2*np.cos(t1+t2), L1*np.sin(t1) + L2*np.sin(t1+t2)])

def jacobian_py(q):
    t1, t2 = q[0], q[1]
    J = np.zeros((2, 2))
    J[0, 0] = -L1*np.sin(t1) - L2*np.sin(t1+t2)
    J[0, 1] = -L2*np.sin(t1+t2)
    J[1, 0] = L1*np.cos(t1) + L2*np.cos(t1+t2)
    J[1, 1] = L2*np.cos(t1+t2)
    return J

def jacobian_pinv(q, lam=0.01):
    """阻尼伪逆 (JᵀJ + λ²I)⁻¹Jᵀ：把末端速度映射到关节速度，奇异处也不炸"""
    J = jacobian_py(q)
    return np.linalg.inv(J.T @ J + (lam**2) * np.eye(2)) @ J.T

def ik_dls(target, q0, lam=0.01, max_iters=50, tol=1e-9):
    q = np.array(q0, dtype=float)
    for _ in range(max_iters):
        e = target - fk_py(q)
        if np.linalg.norm(e) < tol: break
        q += jacobian_pinv(q, lam) @ e
    return q

def wrap_near(q_ref, q):
    """把 q_ref 折算到离 q 最近的 2π 等价角（IK 可能解出 ±2πk 的等价解）"""
    return q + np.arctan2(np.sin(q_ref - q), np.cos(q_ref - q))

def gravity_ff(q):
    t1, t2 = q[0], q[1]
    l1, l2 = L1/2, L2/2
    G1 = M1 * G * l1 * np.cos(t1) + M2 * G * (L1 * np.cos(t1) + l2 * np.cos(t1 + t2))
    G2 = M2 * G * l2 * np.cos(t1 + t2)
    return np.array([G1, G2])

# ==========================================
# 3. 辅助函数：创建纯视觉夹爪（拆分版，绝不报错）
# ==========================================
def create_visual_gripper():
    # 1. 基座
    vis_base = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02, 0.06, 0.02], rgbaColor=[0.3, 0.3, 0.3, 1])
    body_base = p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis_base, baseCollisionShapeIndex=-1)
    
    # 2. 左手指
    vis_f1 = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.06, 0.015, 0.015], rgbaColor=[0.5, 0.5, 0.5, 1])
    body_f1 = p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis_f1, baseCollisionShapeIndex=-1)
    
    # 3. 右手指
    vis_f2 = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.06, 0.015, 0.015], rgbaColor=[0.5, 0.5, 0.5, 1])
    body_f2 = p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis_f2, baseCollisionShapeIndex=-1)
    
    return body_base, body_f1, body_f2

# ==========================================
# 4. 主程序
# ==========================================
if __name__ == "__main__":
    p.connect(p.DIRECT)
    p.setGravity(0, -G, 0)
    p.setTimeStep(DT)

    # 加载 URDF
    URDF_PATH = os.path.join(HERE, "arm2link.urdf") 
    arm = p.loadURDF(URDF_PATH, useFixedBase=True)
    for j in range(2):
        p.setJointMotorControl2(arm, j, p.VELOCITY_CONTROL, force=0)

    # 创建视觉美化部件
    # 关节球
    joint_ball_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.08, rgbaColor=[0.2, 0.2, 0.2, 1])
    joint_ball_id = p.createMultiBody(baseMass=0, baseVisualShapeIndex=joint_ball_vis, baseCollisionShapeIndex=-1)
    
    # 夹爪的三个零件
    base_id, f1_id, f2_id = create_visual_gripper()

    # 目标绿球：纯视觉体，不能带 collision —— 否则每步被瞬移进连杆里，会把机械臂顶偏
    ball_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.06, rgbaColor=[0.10, 0.75, 0.30, 1])
    ball = p.createMultiBody(baseMass=0, baseVisualShapeIndex=ball_vis,
                             baseCollisionShapeIndex=-1, basePosition=[0, 0, 0])

    # 相机设置（俯视，画面框住工作空间 x∈[-0.3,1.8] y∈[-0.3,1.3]）
    proj = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.1, farVal=50)
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0.70, 0.40, 0],
        distance=1.9, yaw=0, pitch=-89, roll=0, upAxisIndex=2)

    # 背景板 + 网格（相机在上方 z>0 俯视，背板必须放在 z<0，否则会挡住机械臂）
    bg_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[1.6, 1.2, 0.01],
                                 rgbaColor=[0.94, 0.95, 0.97, 1])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=bg_vis,
                      basePosition=[0.75, 0.50, -0.10])
    grid_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.002, 1.2, 0.002],
                                   rgbaColor=[0.82, 0.84, 0.88, 1])
    for gx in np.arange(-0.5, 2.01, 0.5):
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=grid_vis,
                          basePosition=[gx, 0.50, -0.085])
    grid_vis_h = p.createVisualShape(p.GEOM_BOX, halfExtents=[1.6, 0.002, 0.002],
                                     rgbaColor=[0.82, 0.84, 0.88, 1])
    for gy in np.arange(-0.5, 1.51, 0.5):
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=grid_vis_h,
                          basePosition=[0.75, gy, -0.085])

    KP, KD = 400.0, 30.0
    q0 = [0.2, 0.7]                                     # 末端落在 (1.60, 0.98)，整段都在画面内
    for j in range(2):
        p.resetJointState(arm, j, q0[j])

    ee_start = fk_py(q0)                                # 缓动阶段的起点

    frames = []
    print("正在跑仿真并录制 GIF...")

    # 轨迹：前 EASE 步从末端当前位置平滑滑到 T0，之后绕 T0 下方 R 处为圆心画圆
    # 两段在 k=EASE 处位置、速度都连续：圆心取 T0 - [0, R]，θ=0 正好落在 T0
    EASE, R_ORBIT, OMEGA, SPINUP = 800, 0.2, 2.0, 0.5
    T0 = np.array([0.5, 1.0])
    CENTER = T0 - np.array([0.0, R_ORBIT])

    errs = []
    for k in range(N_STEPS):
        if k < EASE:
            a = 0.5 - 0.5 * np.cos(np.pi * k / EASE)      # 余弦缓动 0→1
            ad = 0.5 * np.pi / EASE * np.sin(np.pi * k / EASE)
            target = ee_start * (1 - a) + T0 * a
            tdot = (T0 - ee_start) * ad
        else:
            tt = (k - EASE) * DT
            if tt < SPINUP:                                # θ̇ 从 0 匀加速，保证速度连续
                theta, thetadot = OMEGA * tt**2 / (2 * SPINUP), OMEGA * tt / SPINUP
            else:
                theta, thetadot = OMEGA * (tt - SPINUP / 2), OMEGA
            target = CENTER + R_ORBIT * np.array([np.sin(theta), np.cos(theta)])
            tdot = R_ORBIT * thetadot * np.array([np.cos(theta), -np.sin(theta)])

        p.resetBasePositionAndOrientation(ball, [target[0], target[1], 0], [0, 0, 0, 1])

        # 读取状态
        st = [p.getJointState(arm, j) for j in range(2)]
        q = np.array([s[0] for s in st])
        qd = np.array([s[1] for s in st])

        # 控制律：重力前馈 + 参考位置 + 参考速度，三项前馈
        q_ref = wrap_near(ik_dls(target, q), q)
        qd_ref = jacobian_pinv(q_ref) @ tdot            # J⁺ ẋ，把末端速度换成关节速度
        tau = gravity_ff(q) + KP * (q_ref - q) + KD * (qd_ref - qd)

        p.setJointMotorControlArray(arm, [0, 1], p.TORQUE_CONTROL, forces=tau)
        p.stepSimulation()

        q_now = np.array([p.getJointState(arm, j)[0] for j in range(2)])
        errs.append(np.linalg.norm(target - fk_py(q_now)))

        # ==========================================
        # 更新视觉部件位置
        # ==========================================
        ls1 = p.getLinkState(arm, 1)
        com2 = np.array(ls1[0])                      
        orn2 = ls1[1]                                
        R2 = np.array(p.getMatrixFromQuaternion(orn2)).reshape(3, 3)
        
        # 1. 更新关节球
        joint_pos = com2 - R2 @ np.array([L2/2, 0, 0])
        p.resetBasePositionAndOrientation(joint_ball_id, joint_pos, [0, 0, 0, 1])
        
        # 2. 更新夹爪
        end_pos = com2 + R2 @ np.array([L2/2, 0, 0])
        
        # 基座中心偏移 (0.02, 0, 0)
        pos_base = end_pos + R2 @ np.array([0.02, 0, 0])
        p.resetBasePositionAndOrientation(base_id, pos_base, orn2)
        
        # 左手指中心偏移 (0.08, 0.04, 0)
        pos_f1 = end_pos + R2 @ np.array([0.08, 0.04, 0])
        p.resetBasePositionAndOrientation(f1_id, pos_f1, orn2)
        
        # 右手指中心偏移 (0.08, -0.04, 0)
        pos_f2 = end_pos + R2 @ np.array([0.08, -0.04, 0])
        p.resetBasePositionAndOrientation(f2_id, pos_f2, orn2)

        # 截图
        if k % 4 == 0:
            _, _, rgb, _, _ = p.getCameraImage(800, 800, view, proj)
            frames.append(rgb[100:700, :, :3])          # 裁成 800x600，去掉上下的空白

    p.disconnect()

    # 保存 GIF（量化到 64 色，体积从 2.6 MB 降到 2.0 MB，肉眼无差别）
    print(f"抓取了 {len(frames)} 帧，正在合成 GIF...")
    images = [Image.fromarray(f).quantize(colors=64, dither=Image.NONE) for f in frames]
    gif_path = os.path.join(HERE, "project_a_demo.gif")

    images[0].save(gif_path, save_all=True, append_images=images[1:],
                   duration=50, loop=0, optimize=True, disposal=1)

    print(f"✅ 动画已保存至: {gif_path}")

    errs = np.array(errs)
    print(f"末端跟踪误差（{N_STEPS} 步）: "
          f"均值 {errs.mean():.3e} m   最大 {errs.max():.3e} m   "
          f"末帧 {errs[-1]:.3e} m")