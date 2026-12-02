import numpy as np
import pybullet as p
import pybullet_data

# ==========================================
# 1. 你的纯 Python 物理模型
# ==========================================
def run_python_model(steps=20, a=1.0, dt=0.1):
    p_now, v_now = 0.0, 0.0
    history = []
    for _ in range(steps):
        history.append((p_now, v_now))
        # 精确积分
        p_now = p_now + dt * v_now + (dt**2 / 2) * a
        v_now = v_now + dt * a
    return history

# ==========================================
# 2. PyBullet 物理引擎（修正阻尼后）
# ==========================================
def run_pybullet(steps=20, a=1.0, dt=0.1, mass=1.0):
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, 0)
    p.setTimeStep(dt)

    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1, 0.1, 0.1])
    body = p.createMultiBody(baseMass=mass, baseCollisionShapeIndex=col, basePosition=[0, 0, 0])
    
    # 🚨 核心修正：关掉引擎默认的阻尼
    p.changeDynamics(body, -1, linearDamping=0.0, angularDamping=0.0)
    
    history = []
    for _ in range(steps):
        pos, _ = p.getBasePositionAndOrientation(body)
        lin, _ = p.getBaseVelocity(body)
        history.append((pos[0], lin[0]))
        
        # 施加力 F = m * a，作用点在箱子当前质心（WORLD_FRAME 下 posObj 是世界坐标）
        p.applyExternalForce(body, -1, [mass * a, 0, 0], [pos[0], pos[1], pos[2]], p.WORLD_FRAME)
        p.stepSimulation()

    p.disconnect()
    return history

# ==========================================
# 3. 对比与打印
# ==========================================
if __name__ == "__main__":
    py_hist = run_python_model()
    bullet_hist = run_pybullet()

    print(f"{'k':>2} | {'纯Python p':>10} | {'PyBullet p':>10} | {'位置差':>8} | {'PyBullet v':>10} | {'解析 0.5*a*t^2':>15}")
    print("-" * 80)
    
    # 打印 1, 2, 5, 10, 19 步的数据
    for k in [1, 2, 5, 10, 19]:
        p_py, v_py = py_hist[k]
        p_bul, v_bul = bullet_hist[k]
        t = k * 0.1          # history[k] 是走完 k 步的状态，时刻就是 k·dt
        ana_p = 0.5 * 1.0 * t**2
        
        print(f"{k:>2} | {p_py:>10.5f} | {p_bul:>10.5f} | {p_bul-p_py:>+8.5f} | {v_bul:>10.5f} | {ana_p:>15.5f}")