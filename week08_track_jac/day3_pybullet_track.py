import numpy as np
import cvxpy as cp
import pybullet as p
import pybullet_data
import os
from PIL import Image

# 参数
DT = 0.1
U_LIM = 2.0
QP_W = 1.0
R_W = 0.1
MASS = 1.0

def make_ref(n_steps):
    t = np.arange(n_steps + 1) * DT
    A, w = 3.0, 0.5
    return A * np.sin(w * t), A * w * np.cos(w * t)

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

def run_fixed(N=10, steps=200, record_gif=False):
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, 0)
    p.setTimeStep(DT)

    # 🚨 发现6修正：地面只留视觉，不参与碰撞
    # 箱子原本陷进地面 0.1 m，引擎的穿透修正把它一路弹到 z=2.43，后期直接飞出画面
    # setCollisionFilterGroupMask(0, 0) = 不跟任何 collision group 碰
    plane = p.loadURDF("plane.urdf")
    p.setCollisionFilterGroupMask(plane, -1, 0, 0)

    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1, 0.1, 0.1])
    body = p.createMultiBody(baseMass=MASS, baseCollisionShapeIndex=col, basePosition=[0, 0, 0.1])
    p.changeVisualShape(body, -1, rgbaColor=[1.0, 0.2, 0.2, 1.0])   # 红色，和地面棋盘格区分开

    # 🚨 发现4修正：关掉阻尼
    p.changeDynamics(body, -1, linearDamping=0.0, angularDamping=0.0)

    p_ref, v_ref = make_ref(steps + N + 10)
    p.resetBasePositionAndOrientation(body, [p_ref[0], 0, 0.1], [0, 0, 0, 1])
    p.resetBaseVelocity(body, [v_ref[0], 0, 0], [0, 0, 0])

    P_actual = []
    frames = []

    # 🚨 发现5修正：拉近相机，调整视角
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0, 0, 0.1],
        distance=2.5,
        yaw=45, pitch=-40, roll=0, upAxisIndex=2)
    proj = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.1, farVal=100)

    for k in range(steps):
        pos, _ = p.getBasePositionAndOrientation(body)
        lin, _ = p.getBaseVelocity(body)
        p_now, v_now = pos[0], lin[0]

        p_win = p_ref[k : k+1+N]
        v_win = v_ref[k : k+1+N]
        a0 = mpc_track(p_now, v_now, p_win, v_win, N, qv=1.0)

        # ⚠️ posObj 在 WORLD_FRAME 下是【世界坐标】：必须给箱子当前质心，
        #    给 [0,0,0] 就是在世界原点施力 → 力臂产生力矩 → 箱子一直翻滚
        p.applyExternalForce(body, -1, [MASS * a0, 0, 0], [pos[0], 0, 0.1], p.WORLD_FRAME)
        p.stepSimulation()

        P_actual.append(p_now)

        if record_gif and k % 5 == 0:
            # 把相机目标对准当前方块，确保始终在画面中心
            view = p.computeViewMatrixFromYawPitchRoll(
                cameraTargetPosition=[p_now, 0, 0.1],
                distance=2.5, yaw=45, pitch=-40, roll=0, upAxisIndex=2)
            _, _, rgbImg, _, _ = p.getCameraImage(640, 640, view, proj)
            frames.append(rgbImg[:, :, :3])

    p.disconnect()

    if record_gif:
        gif_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "day3_track_fixed.gif")
        images = [Image.fromarray(img) for img in frames]
        images[0].save(gif_path, save_all=True, append_images=images[1:], duration=100, loop=0)
        print(f"✅ 修正后的 GIF 已保存至: {gif_path}")

    return np.array(P_actual), p_ref[:steps]

if __name__ == "__main__":
    P_bullet, R_ref = run_fixed(N=10, steps=200, record_gif=True)
    SKIP = 50
    err = np.abs(P_bullet[SKIP:] - R_ref[SKIP:])
    print(f"✅ 修正阻尼后，PyBullet 闭环平均误差: {err.mean():.4f}")