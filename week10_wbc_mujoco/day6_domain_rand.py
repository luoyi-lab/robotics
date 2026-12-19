import os
os.environ["MUJOCO_GL"] = "egl"  # 走 EGL 离屏渲染 必须在import mujoco之前

import numpy as np
import mujoco
from collections import deque   # 固定长度队列，用来实现控制延迟

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "day5_arm2link.xml")
# 上述两行用来固定地址 放在脚本所在目录底下

L1 = L2 = 1.0
DT = 0.005
KP, KD = 200.0, 20.0

def fk(q):
    q1, q2 = q
    return np.array([
        L1*np.cos(q1) + L2*np.cos(q1+q2),
        L1*np.sin(q1) + L2*np.sin(q1+q2)
    ])

def jacobian(q):
    q1, q2 = q
    s1, c1 = np.sin(q1), np.cos(q1)
    s12, c12 = np.sin(q1+q2), np.cos(q1+q2)
    return np.array([
        [-L1*s1 - L2*s12, -L2*s12],
        [ L1*c1 + L2*c12,  L2*c12]
    ])

def ik_dls(target, q0, lam=0.01, iters=50, tol=1e-9):   # 阻尼最小二乘逆运动学DLS
    q = np.array(q0, dtype=float)
    for _ in range(iters):
        e = target - fk(q)
        if np.linalg.norm(e) < tol:
            break
        J = jacobian(q)
        q += np.linalg.inv(J.T @ J + lam*lam*np.eye(2)) @ J.T @ e
    return q

def wrap(q):  
    """把角度折到 (-pi, pi]  ik_dls 会解出 (-12.6, 27.3) 这种等价解，超出关节限位"""
    return (q + np.pi) % (2*np.pi) - np.pi


def gravity_ff(model, data, q, base_g=9.81):
    # 用名义质量算前馈（控制器不知道随机化后的真实质量）
    q1, q2 = q
    m1, m2 = 1.0, 1.0
    r1, r2 = 0.5, 0.5
    c1, c12 = np.cos(q1), np.cos(q1+q2)
    G1 = m1*base_g*r1*c1 + m2*base_g*(L1*c1 + r2*c12)
    G2 = m2*base_g*r2*c12
    return np.array([G1, G2])

def randomize(model, rng):   # 输入 model 是 MjModel，rng 是 NumPy 随机生成器   直接修改 model 里的物理参数数组
    """每次 reset 随机化参数，直接改 model 数组。"""
    # 1) 连杆质量 ±20%（base 质量固定）
    for i in range(2, model.nbody):   # 0=world, 1=base_link（固定）→ 从 2 开始
        base_mass = 1.0
        model.body_mass[i] = base_mass * rng.uniform(0.8, 1.2)
    # 2) 关节阻尼 0~0.5 N·m·s/rad    关节阻尼 = 关节处的黏性阻尼（力矩）：与角速度成正比，方向始终与运动方向相反。 τ_damping = − b · q̇
    for j in range(model.nv):
        # MuJoCo 默认阻尼是 0（名义值），所以这里直接给 0~0.5 的范围
        model.dof_damping[j] = rng.uniform(0.0, 0.5)
    # 3) 摩擦系数 ±30%
    for i in range(model.ngeom):
        # MuJoCo 摩擦是 3 维 [slide, spin, roll]
        f0 = 1.0
        model.geom_friction[i, 0] = f0 * rng.uniform(0.7, 1.3)
    # 4) 控制延迟 1~3 拍
    delay = int(rng.integers(1, 4))
    return delay

def run_one(model, data, target, rng, steps=1500, skip=200):   # 单次实验
    delay = randomize(model, rng)
    mujoco.mj_resetData(model, data)   # 清空运行状态
    data.qpos[:2] = [0.1, 0.1]  # 初始位置
    data.qvel[:2] = [0.0, 0.0]  # 初始速度 
    mujoco.mj_forward(model, data)  # 更新派生量

    q_ref = wrap(ik_dls(target, np.array([0.1, 0.1])))  # 用 IK 算出到目标末端的关节角 q_ref 并折到 −π,π
    buf = deque([np.zeros(2) for _ in range(delay + 1)], maxlen=delay + 1)   # +1：否则实际只延 delay-1 步
    # 用固定长度队列保存过去几拍的力矩 以实现延迟
    errs = []
    for _ in range(steps):
        q = data.qpos[:2].copy()
        qd = data.qvel[:2].copy()

        # 名义重力前馈 + 关节 PD 反馈算出当前希望施加的力矩
        tau_ff = gravity_ff(model, data, q)
        tau_fb = KP*(q_ref - q) - KD*qd
        tau_now = tau_ff + tau_fb

        # 控制延迟：把当前 tau 入队，用延迟后的旧 tau 施加
        buf.append(tau_now)
        tau_apply = buf[0]

        data.ctrl[:2] = tau_apply
        mujoco.mj_step(model, data)

        ee = data.site_xpos[model.site("ee").id][:2]
        errs.append(np.linalg.norm(target - ee))
        # 读取末端 site 世界坐标前两维，计算与目标的距离，记录误差

    return np.mean(errs[skip:]), delay

if __name__ == "__main__":
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    model.opt.timestep = DT
    data = mujoco.MjData(model)

    rng = np.random.default_rng(20251219)
    target = np.array([0.5, 0.8])

    results = []
    delays = []
    for i in range(20):
        mean_err, delay = run_one(model, data, target, rng)
        results.append(mean_err)
        delays.append(delay)
        print(f"trial {i+1:2d}: delay={delay}, mean_err={mean_err:.4e}")

    results = np.array(results)
    print("\n=== 域随机化统计（20 组） ===")
    print(f"mean = {results.mean():.4e}")
    print(f"std  = {results.std():.4e}")
    print(f"min  = {results.min():.4e}")
    print(f"max  = {results.max():.4e}")