import os
os.environ["MUJOCO_GL"] = "egl"

import numpy as np
import mujoco
import pybullet as p
import pybullet_data
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "day5_arm2link.xml")
URDF_PATH = os.path.join(HERE, "../week09_constraint_ik/arm2link.urdf")

L1 = L2 = 1.0
M1 = M2 = 1.0
R1 = R2 = 0.5
I1 = I2 = 0.084
G = 9.81
DT = 0.005
KP, KD = 200.0, 20.0

# ---------------- 共用数学与控制 ----------------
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

def ik_dls(target, q0, lam=0.01, max_iters=50, tol=1e-9):
    q = np.array(q0, dtype=float)
    for _ in range(max_iters):
        e = target - fk(q)
        if np.linalg.norm(e) < tol:
            break
        J = jacobian(q)
        A = J.T @ J + (lam**2) * np.eye(2)
        q += np.linalg.inv(A) @ J.T @ e
    return q

def wrap(q):
    """把关节角折到 (-pi, pi]（ik_dls 会给出 +-2pi 的等价解，超出关节限位）"""
    return (q + np.pi) % (2*np.pi) - np.pi


def gravity_ff(q):
    q1, q2 = q
    c1, c12 = np.cos(q1), np.cos(q1+q2)
    G1 = M1*G*R1*c1 + M2*G*(L1*c1 + R2*c12)
    G2 = M2*G*R2*c12
    return np.array([G1, G2])

def control_tau(q, qd, q_ref):
    tau_ff = gravity_ff(q)
    tau_fb = KP*(q_ref - q) - KD*qd
    return tau_ff + tau_fb

# ---------------- MuJoCo 引擎 ----------------
class MuJoCoArm:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(XML_PATH)
        self.model.opt.timestep = DT
        self.data = mujoco.MjData(self.model)
        self.site_id = self.model.site("ee").id

    def reset(self, q0=(0.1, 0.1), qd0=(0.0, 0.0)):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:2] = q0
        self.data.qvel[:2] = qd0
        mujoco.mj_forward(self.model, self.data)

    def read(self):
        return self.data.qpos[:2].copy(), self.data.qvel[:2].copy()

    def ee_pos(self):
        return self.data.site_xpos[self.site_id][:2].copy()

    def step(self, tau):
        self.data.ctrl[:2] = tau
        mujoco.mj_step(self.model, self.data)

# ---------------- PyBullet 引擎 ----------------
class PyBulletArm:
    def __init__(self):
        p.connect(p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, -G, 0)
        p.setTimeStep(DT)
        self.arm = p.loadURDF(URDF_PATH, useFixedBase=True,
                              flags=p.URDF_USE_INERTIA_FROM_FILE)   # 默认 PyBullet 会用碰撞盒重算惯量(0.083633) 和 MuJoCo(0.084) 不一致
        for j in range(2):
            p.setJointMotorControl2(self.arm, j, p.VELOCITY_CONTROL, force=0)
            # 对齐 MuJoCo：显式关掉默认阻尼，否则会和 MuJoCo 产生系统性差异
            p.changeDynamics(self.arm, j, linearDamping=0.0, angularDamping=0.0)

    def reset(self, q0=(0.1, 0.1), qd0=(0.0, 0.0)):
        for j in range(2):
            p.resetJointState(self.arm, j, q0[j], qd0[j])

    def read(self):
        st = [p.getJointState(self.arm, j) for j in range(2)]
        q = np.array([s[0] for s in st])
        qd = np.array([s[1] for s in st])
        return q, qd

    def ee_pos(self):
        ls = p.getLinkState(self.arm, 1, computeForwardKinematics=True)
        com = np.array(ls[0])
        R = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)
        return (com + R @ np.array([L2/2, 0, 0]))[:2]

    def step(self, tau):
        p.setJointMotorControlArray(self.arm, [0, 1], p.TORQUE_CONTROL, forces=list(tau))
        p.stepSimulation()

    def close(self):
        p.disconnect()

# ---------------- 实验 1：跟踪误差 ----------------
def exp_tracking(engine, target=np.array([0.5, 0.8]), steps=1500, skip=200):
    engine.reset()
    q_ref = wrap(ik_dls(target, np.array([0.1, 0.1])))   # 不 wrap 会得到 (-12.6, 27.3)，关节限位卡死
    errs = []
    for _ in range(steps):
        q, qd = engine.read()
        tau = control_tau(q, qd, q_ref)
        engine.step(tau)
        ee = engine.ee_pos()
        errs.append(np.linalg.norm(target - ee))
    errs = np.array(errs[skip:])
    return errs.mean(), errs.max(), q_ref

# ---------------- 实验 2：自由落体 ----------------
def exp_free_fall(engine, q0=(0.5, 0.7), steps=1000):
    engine.reset(q0=q0, qd0=(0.0, 0.0))
    q_hist = []
    for _ in range(steps):
        q, qd = engine.read()
        engine.step(np.zeros(2))   # 不加任何力矩
        q_hist.append(q.copy())
    return np.array(q_hist)

# ---------------- 实验 3：接触穿透 ----------------
def exp_contact(engine_name, drop_height=0.1, steps=500):
    if engine_name == "mujoco":
        xml = f"""
        <mujoco>
          <option timestep="{DT}" gravity="0 -9.81 0"/>
          <worldbody>
            <geom type="box" size="2 0.1 2" pos="0 -0.5 0" rgba="0.7 0.7 0.7 1"/>
            <body pos="0 0 0">
              <freejoint/>
              <geom type="sphere" size="0.05" rgba="1 0.2 0.2 1"/>
              <inertial pos="0 0 0" mass="1.0" diaginertia="0.001 0.001 0.001"/>
            </body>
          </worldbody>
        </mujoco>
        """
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        data.qpos[0:3] = [0.0, 0.5, 0.0]  # 自由下落，y 朝下
        mujoco.mj_forward(model, data)
        min_pen = 0.0
        for _ in range(steps):
            mujoco.mj_step(model, data)
            # 地面顶面在 y=-0.4（box 中心 -0.5 + 半厚 0.1），球半径 0.05 → 接触时球心 y 应 <= -0.35
            pen = max(0.0, (-0.35) - data.qpos[1])   # 顶面 -0.4 + 球半径 0.05
            min_pen = max(min_pen, pen)
        return min_pen
    else:
        p.connect(p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, -9.81, 0)
        p.setTimeStep(DT)
        plane = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=[2, 0.1, 2]),
            basePosition=[0, -0.5, 0]
        )
        ball = p.createMultiBody(
            baseMass=1.0,
            baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_SPHERE, radius=0.05),
            basePosition=[0, 0.5, 0]
        )
        min_pen = 0.0
        for _ in range(steps):
            p.stepSimulation()
            pos, _ = p.getBasePositionAndOrientation(ball)
            pen = max(0.0, (-0.35) - pos[1])   # 顶面 -0.4 + 球半径 0.05
            min_pen = max(min_pen, pen)
        p.disconnect()
        return min_pen

if __name__ == "__main__":
    mj = MuJoCoArm()
    pb = PyBulletArm()

    print("=== 1. 跟踪误差 ===")
    m_mean, m_max, q_ref = exp_tracking(mj)
    p_mean, p_max, _ = exp_tracking(pb)
    print(f"MuJoCo  : mean={m_mean:.4e}, max={m_max:.4e}")
    print(f"PyBullet: mean={p_mean:.4e}, max={p_max:.4e}")
    print(f"q_ref = {q_ref}")

    print("\n=== 2. 自由落体 q(t) ===")
    q_mj = exp_free_fall(mj)
    q_pb = exp_free_fall(pb)
    diff = np.max(np.abs(q_mj - q_pb))
    print(f"q(t) 最大差异: {diff:.4e}")
    print("第 0/100/500/999 步:")
    for i in [0, 100, 500, 999]:
        print(f"  step {i:4d} | MJ={q_mj[i]} | PB={q_pb[i]}")

    print("\n=== 3. 接触穿透深度 ===")
    pen_mj = exp_contact("mujoco")
    pen_pb = exp_contact("pybullet")
    print(f"MuJoCo  最大穿透: {pen_mj:.4e} m")
    print(f"PyBullet 最大穿透: {pen_pb:.4e} m")