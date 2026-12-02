import numpy as np
import cvxpy as cp
import pybullet as p
import pybullet_data
import matplotlib
matplotlib.use('Agg')  # 防止 WSL 环境卡死
import matplotlib.pyplot as plt
import os
from PIL import Image

# ==========================================
# 0. 全局参数
# ==========================================
DT = 0.1
U_LIM = 2.0
QP_W = 1.0
R_W = 0.1
MASS = 1.0

# ==========================================
# 1. 轨迹生成器
# ==========================================
def make_ref(n_steps):
    t = np.arange(n_steps + 1) * DT
    A, w = 3.0, 0.5
    p_ref = A * np.sin(w * t)
    v_ref = A * w * np.cos(w * t)
    return p_ref, v_ref

# ==========================================
# 2. MPC 核心
# ==========================================
def mpc_track(p_now, v_now, p_ref, v_ref, N, qv=1.0):
    a = cp.Variable(N)
    ps, vs = [p_now], [v_now]
    for k in range(N):
        ps.append(ps[k] + DT * vs[k] + (DT**2 / 2) * a[k])
        vs.append(vs[k] + DT * a[k])

    cost = sum(QP_W * cp.square(ps[k] - p_ref[k]) for k in range(1, N + 1))
    if qv > 0:
        cost += sum(qv * cp.square(vs[k] - v_ref[k]) for k in range(1, N + 1))
    cost += R_W * cp.sum_squares(a)

    cons = [a >= -U_LIM, a <= U_LIM]
    prob = cp.Problem(cp.Minimize(cost), cons)
    prob.solve()
    return float(a.value[0]) if prob.status == "optimal" else 0.0

# ==========================================
# 3. 纯 Python 模型仿真（对照组）
# ==========================================
def run_python_model(N=10, steps=200, qv=1.0):
    p_ref, v_ref = make_ref(steps + N + 10)
    p_now, v_now = p_ref[0], v_ref[0]
    P_actual = []

    for k in range(steps):
        p_win = p_ref[k : k+1+N]
        v_win = v_ref[k : k+1+N]
        a0 = mpc_track(p_now, v_now, p_win, v_win, N, qv=qv)

        P_actual.append(p_now)
        # 纯 Python 模型：精确离散化公式（解析解）
        p_now = p_now + DT * v_now + (DT**2 / 2) * a0
        v_now = v_now + DT * a0

    return np.array(P_actual), p_ref[:steps]

# ==========================================
# 4. PyBullet 物理引擎仿真（实验组）
# ==========================================
def run_pybullet(N=10, steps=200, qv=1.0, record_gif=False):
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, 0) # 零重力
    p.setTimeStep(DT)

    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1, 0.1, 0.1])
    body = p.createMultiBody(baseMass=MASS, baseCollisionShapeIndex=col, basePosition=[0, 0, 0])

    p_ref, v_ref = make_ref(steps + N + 10)
    p.resetBasePositionAndOrientation(body, [p_ref[0], 0, 0], [0, 0, 0, 1])
    p.resetBaseVelocity(body, [v_ref[0], 0, 0], [0, 0, 0])

    P_actual = []
    frames = []

    # 相机矩阵（录 GIF 用）
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0, 0, 0], distance=5, yaw=45, pitch=-30, roll=0, upAxisIndex=2)
    proj = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.1, farVal=100)

    for k in range(steps):
        # ① 读：从物理引擎读真实状态
        pos, _ = p.getBasePositionAndOrientation(body)
        lin, _ = p.getBaseVelocity(body)
        p_now, v_now = pos[0], lin[0]

        # ② 算：MPC 求解
        p_win = p_ref[k : k+1+N]
        v_win = v_ref[k : k+1+N]
        a0 = mpc_track(p_now, v_now, p_win, v_win, N, qv=qv)

        # ③ 给：施加力
        p.applyExternalForce(body, -1, [MASS * a0, 0, 0], [0, 0, 0], p.WORLD_FRAME)

        # ④ 进：引擎步进
        p.stepSimulation()
        P_actual.append(p_now)

        if record_gif and k % 5 == 0:
            _, _, rgbImg, _, _ = p.getCameraImage(640, 640, view, proj)
            frames.append(rgbImg[:, :, :3])

    p.disconnect()

    if record_gif:
        gif_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "day3_track.gif")
        images = [Image.fromarray(img) for img in frames]
        images[0].save(gif_path, save_all=True, append_images=images[1:], duration=100, loop=0)
        print(f"✅ GIF 已保存至: {gif_path}")

    return np.array(P_actual), p_ref[:steps]

# ==========================================
# 5. 主程序：对比与画图
# ==========================================
if __name__ == "__main__":
    N = 10
    STEPS = 200
    SKIP = 50  # 跳过前 50 步瞬态

    print("1. 正在跑纯 Python 模型...")
    P_py, R_ref = run_python_model(N, STEPS)

    print("2. 正在跑 PyBullet 物理引擎...")
    P_bullet, _ = run_pybullet(N, STEPS, record_gif=True)

    # --- 计算误差数据 ---
    err_py = np.abs(P_py[SKIP:] - R_ref[SKIP:])
    err_bullet = np.abs(P_bullet[SKIP:] - R_ref[SKIP:])

    print("\n" + "="*40)
    print(f"纯 Python 平均误差: {err_py.mean():.6f}")
    print(f"纯 Python 最大误差: {err_py.max():.6f}")
    print(f"PyBullet 平均误差:  {err_bullet.mean():.6f}")
    print(f"PyBullet 最大误差:  {err_bullet.max():.6f}")
    print("="*40 + "\n")

    # --- 画图 1：位置轨迹对比 ---
    t = np.arange(STEPS) * DT
    plt.figure(figsize=(10, 5))
    plt.plot(t, R_ref, 'k--', label='Reference', linewidth=2)
    plt.plot(t, P_py, 'tab:green', label='Pure Python', alpha=0.8)
    plt.plot(t, P_bullet, 'tab:red', label='PyBullet Physics', alpha=0.8)
    plt.xlabel("Time (s)")
    plt.ylabel("Position")
    plt.title("Position Tracking: Python Model vs PyBullet")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    img_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "day3_pos_compare.png")
    plt.savefig(img_path, dpi=150)
    plt.close()

    # --- 画图 2：绝对误差曲线对比 ---
    plt.figure(figsize=(10, 5))
    plt.plot(t[SKIP:], err_py, 'tab:green', label='Pure Python Error', alpha=0.8)
    plt.plot(t[SKIP:], err_bullet, 'tab:red', label='PyBullet Error', alpha=0.8)
    plt.xlabel("Time (s)")
    plt.ylabel("Absolute Error (|p - p_ref|)")
    plt.title("Tracking Error Comparison")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    err_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "day3_err_compare.png")
    plt.savefig(err_path, dpi=150)
    plt.close()

    print(f"✅ 图像已保存至:\n 1. {img_path}\n 2. {err_path}")