"""W11 Day 3 · 四足站立（初版）：带接触力的 WBC QP

模型：quadruped.xml（nq = 15, nv = 14, nu = 8；初始 4 只脚刚好贴地，ncon = 4）

每个控制拍（500 Hz）解一次 QP：
    变量： τ (8) + f (12)
    动力学：   M ν̇ + h = Sᵀτ + Jcᵀ f      →   ν̇ = M⁻¹(Sᵀτ + Jcᵀf − h)
    接触不滑： Jc ν̇ + J̇c ν = 0                 (12 个等式)
    摩擦锥：   |f_ix| ≤ μ f_iz, |f_iy| ≤ μ f_iz, f_iz ≥ 0
    力矩限幅： |τ| ≤ 20
    目标：     min ‖ν̇ − ν̇_des‖² + ετ‖τ‖² + εf‖f‖²

ν̇_des 用 PD 稳到站姿：trunk 位置 (0, 0, 0.42) / 姿态竖直 / 8 关节 → 0

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day3_stand.py
    （10 s = 5000 步，cvxpy 每步 ~15 ms → 约 70 s，别以为卡死）
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import numpy as np
import mujoco
import cvxpy as cp

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "quadruped.xml")

# ---------------- 常量 ----------------
DT = 0.002
T_SIM = 10.0   # 总仿真时长
NSTEPS = int(round(T_SIM / DT))      # 5000步

FEET = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]  # 四只脚对应的 site 名，按顺序用于拼接触雅可比
# 每只脚的速度都能写成一个 3×14 的雅可比乘 v ：p˙i = Jiv  这里的J就是四只脚的J竖着拼成的


P_DES = np.array([0.0, 0.0, 0.42])   # 站姿：trunk 位置
Q_DES = np.zeros(8)                  # 站姿：8 个关节角 = 0（直腿）

KP_P, KD_P = 100.0, 20.0             # trunk 位置 PD
KP_A, KD_A = 100.0, 20.0             # trunk 姿态 PD
KP_J, KD_J = 10.0, 2.0               # 8 个关节 PD

MU = 0.6                             # 摩擦系数（线性化摩擦锥）
TAU_MAX = 20.0                       # 力矩限幅（和 motor ctrlrange 一致）
EPS_TAU = 1e-2                       # τ 正则
EPS_F = 1e-4                         # f 正则


# ----------------------------------------------------------------------
# 小工具
# ----------------------------------------------------------------------
def build_S(model):
    """电机选择矩阵 S (8×14)：把 8 维关节力矩 τ 映射到 14 维广义力"""
    S = np.zeros((model.nu, model.nv))
    for i in range(model.nu):
        jid = model.actuator_trnid[i, 0]        # 第 i 个 motor 挂在哪个 joint
        S[i, model.jnt_dofadr[jid]] = 1.0        # 那个 joint 对应的 dof
    return S


def quat_to_rotvec(q):
    """四元数 (w, x, y, z) → 转轴角向量（当前姿态相对「竖直」的偏差）"""
    w, x, y, z = q
    if w < 0:                                    # 统一 w ≥ 0
        w, x, y, z = -w, -x, -y, -z
    v = np.array([x, y, z])
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.zeros(3)
    return 2.0 * np.arctan2(s, w) * v / s


def contact_terms(model, data, site_ids):
    """Jc (12×14) 和 J̇c·ν (12)：4 只脚，每只 3 行（x, y, z）"""
    nv = model.nv
    Jc = np.zeros((12, nv))
    Jc_dot_v = np.zeros(12)
    for i, sid in enumerate(site_ids):
        jacp = np.zeros((3, nv))
        mujoco.mj_jacSite(model, data, jacp, None, sid)
        Jc[3 * i:3 * i + 3] = jacp

        jacp_d = np.zeros((3, nv))
        jacr_d = np.zeros((3, nv))
        mujoco.mj_jacDot(model, data, jacp_d, jacr_d,
                         data.site_xpos[sid].copy(), model.site_bodyid[sid])
        Jc_dot_v[3 * i:3 * i + 3] = jacp_d @ data.qvel
    return Jc, Jc_dot_v


def desired_accel(data):
    """ν̇_des（14）：trunk 位置 + 姿态 + 8 关节的 PD → 稳到站姿"""
    vdot_des = np.zeros(14)
    vdot_des[0:3] = KP_P * (P_DES - data.qpos[0:3]) - KD_P * data.qvel[0:3]
    vdot_des[3:6] = -KP_A * quat_to_rotvec(data.qpos[3:7]) - KD_A * data.qvel[3:6]
    vdot_des[6:14] = KP_J * (Q_DES - data.qpos[7:15]) - KD_J * data.qvel[6:14]
    return vdot_des


# ----------------------------------------------------------------------
def main():
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)
    site_ids = [model.site(s).id for s in FEET]
    S = build_S(model)
    nv = model.nv

    print("=== 0. 模型 ===")
    print(f"nq = {model.nq}, nv = {model.nv}, nu = {model.nu}")
    print(f"S: {S.shape}   电机作用在 dof {np.where(S.any(axis=0))[0].tolist()}")
    print(f"feet: {FEET}")

    mujoco.mj_forward(model, data)
    print(f"初始: z = {data.qpos[2]:.4f}, ncon = {data.ncon}")

    zs, taus, ncons = [], [], []
    f_last = None

    for k in range(NSTEPS):
        mujoco.mj_forward(model, data)

        M = np.zeros((nv, nv))
        mujoco.mj_fullM(model, data, M)             # 14×14
        h = data.qfrc_bias.copy()                   # 14
        Jc, Jc_dot_v = contact_terms(model, data, site_ids)
        vdot_des = desired_accel(data)

        # ---- QP：变量 τ(8) + f(12) ----
        Minv = np.linalg.inv(M)
        tau = cp.Variable(8)
        f = cp.Variable(12)
        vdot = Minv @ (S.T @ tau + Jc.T @ f - h)    # ν̇ 写成 τ, f 的线性函数

        cons = [Jc @ vdot + Jc_dot_v == 0,          # 4 只脚不滑
                tau <= TAU_MAX, tau >= -TAU_MAX]    # 力矩限幅
        for i in range(4):                          # 摩擦锥（线性化）
            fx, fy, fz = f[3 * i], f[3 * i + 1], f[3 * i + 2]
            cons += [fx <= MU * fz, -fx <= MU * fz,
                     fy <= MU * fz, -fy <= MU * fz, fz >= 0]

        prob = cp.Problem(
            cp.Minimize(cp.sum_squares(vdot - vdot_des)
                        + EPS_TAU * cp.sum_squares(tau)
                        + EPS_F * cp.sum_squares(f)),
            cons)
        prob.solve()
        assert prob.status in ("optimal", "optimal_inaccurate"), \
            f"k={k}: QP status = {prob.status}（多半是某只脚离地了）"

        tau_v = np.array(tau.value).flatten()
        f_last = np.array(f.value).flatten()
        data.ctrl[:] = np.clip(tau_v, -TAU_MAX, TAU_MAX)
        mujoco.mj_step(model, data)

        zs.append(float(data.qpos[2]))
        taus.append(tau_v)
        ncons.append(int(data.ncon))

        if k % 500 == 0 or k == NSTEPS - 1:
            print(f"k={k:4d}  t={k * DT:5.2f}s  z={data.qpos[2]:.4f}  "
                  f"ncon={data.ncon}  |tau|max={np.abs(tau_v).max():.2f}")

    zs = np.array(zs)
    taus = np.array(taus)
    ncons = np.array(ncons)

    print("\n=== 2. 结果（10 s / 5000 步）===")
    print(f"z: mean={zs.mean():.4f}  min={zs.min():.4f}  max={zs.max():.4f}")
    print(f"max|z - 0.42| = {np.abs(zs - 0.42).max():.4f} m")
    print(f"ncon: {ncons.min()} ~ {ncons.max()}")
    print(f"qpos[:3] = {np.round(data.qpos[:3], 4)}")
    print(f"quat     = {np.round(data.qpos[3:7], 4)}")
    print(f"max|tau| over run = {np.abs(taus).max():.3f} N·m")

    # 地面反力：MuJoCo 真实接触求解器给的（mj_contactForce 的 res[0] = 法向力）
    mujoco.mj_forward(model, data)
    print("\n接触力（mj_contactForce → 法向力）:")
    normal_forces = []
    for i in range(data.ncon):
        c = data.contact[i]
        res = np.zeros(6)
        mujoco.mj_contactForce(model, data, i, res)
        normal_forces.append(float(res[0]))
        print(f"  {model.geom(c.geom1).name} <-> {model.geom(c.geom2).name}: {res[0]:.2f} N")
    print(f"QP 最后一步的 f_z: {np.round(f_last.reshape(4, 3)[:, 2], 2)}")

    # ---- 验证 ----
    assert ncons.min() == 4 and ncons.max() == 4, "4 只脚要一直有接触"
    assert np.abs(zs - 0.42).max() < 0.01, "高度误差太大"
    assert data.qpos[3] > 0.99, "躯干姿态翻了"
    assert all(x > 0 for x in normal_forces), "有脚的地面反力 ≤ 0"
    print("\n✅ 四足站立通过（10 s）")


if __name__ == "__main__":
    main()

# 每 2 ms 解一次 WBC QP，决策变量是 8 个关节力矩 τ 和 12 个足端地面反力 f，
# 在动力学、四脚不滑、摩擦锥、力矩限幅约束下，让 14 维广义加速度尽量跟住 PD 给出的站姿参考 vdot_des