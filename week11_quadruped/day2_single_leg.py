"""W11 Day 2 · 单腿控制测试：关节空间 PD vs WBC QP

做了什么：
  1) 单腿模型（固定 base + FL 腿，2 个 hinge → nq = nv = 2, nu = 2）
  2) 脚端轨迹：抬起 → 前摆 → 落下（0.6 s = 300 步 @ dt=0.002）
  3) A. 关节空间 PD：IK → q_ref → τ = h + Kp(q_ref−q) + Kd(q̇_ref−q̇)
     B. WBC QP：      min ‖J M⁻¹(τ−h) + J̇q̇ − a_des‖² + ε‖τ‖²  s.t. |τ| ≤ τ_max
                      a_des = ẍ_ref + Kp_ts(x_ref−x) + Kd_ts(ẋ_ref−ẋ)
  4) 比两条律的脚端误差（mean / max）
  5) 把 WBC 版录成 10× 慢放 GIF → day2_single_leg_slowmo.gif

"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import numpy as np
import mujoco
import cvxpy as cp
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
OUT_GIF = os.path.join(HERE, "day2_single_leg_slowmo.gif")

# ----------------------------------------------------------------------
# 单腿模型：固定 base + FL 那条腿（参数与 quadruped.xml 的 FL 腿一致）
#   base 没有 joint → 焊在 world 不动；没有 floor → 只看轨迹跟踪，不碰地
#   target 是一个 mocap body：不参与动力学，只为了在 GIF 里画出目标点
# ----------------------------------------------------------------------
XML = """
<mujoco model="single_leg">
  <compiler angle="radian"/>
  <option timestep="0.002"/>

  <worldbody>
    <!-- 视觉地板：不参与碰撞 -->
    <geom name="floor_vis" type="plane" size="0 0 0.1" rgba="0.22 0.22 0.22 1"
          contype="0" conaffinity="0"/>

    <!-- 固定 base（没有 joint → 焊在 world）；球画在 hip 的位置当参照 -->
    <body name="base" pos="0 0 0.42">
      <geom name="base_geom" type="sphere" size="0.03" pos="0.15 0.125 0"
            rgba="0.6 0.6 0.6 1" contype="0" conaffinity="0"/>

      <body name="FL_thigh" pos="0.15 0.125 0">
        <joint name="FL_hip" type="hinge" axis="0 1 0" range="-1.2 1.2"/>
        <geom name="FL_thigh_geom" type="capsule" fromto="0 0 0 0 0 -0.2"
              size="0.02" mass="0.5" rgba="0.8 0.3 0.3 1"/>
        <body name="FL_shin" pos="0 0 -0.2">
          <joint name="FL_knee" type="hinge" axis="0 1 0" range="-2 2"/>
          <geom name="FL_shin_geom" type="capsule" fromto="0 0 0 0 0 -0.2"
                size="0.02" mass="0.25" rgba="0.9 0.6 0.2 1"/>
          <site name="FL_foot" pos="0 0 -0.2" size="0.02" rgba="0.1 0.8 0.2 1"/>
        </body>
      </body>
    </body>

    <!-- 目标点（mocap）：GIF 里那个绿球 -->
    <body name="target" mocap="true" pos="0.15 0.125 0.06">
      <geom name="target_geom" type="sphere" size="0.022"
            rgba="0.1 1.0 0.2 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>

  <actuator>
    <motor name="FL_hip_motor"  joint="FL_hip"  ctrllimited="true" ctrlrange="-20 20"/>
    <motor name="FL_knee_motor" joint="FL_knee" ctrllimited="true" ctrlrange="-20 20"/>
  </actuator>
</mujoco>
"""

# ---------------- 常量 ----------------
DT = 0.002                 # timestep
T = 0.6                    # 轨迹总时长
N = int(round(T / DT))     # 300 步

L1 = L2 = 0.20             # 腿长（thigh = shin = 0.2 m）
HIP_X, HIP_Z = 0.15, 0.42  # hip 在世界坐标里的 (x, z)
Y_MID = 0.125              # y固定在 0.125 不变

X0, Z0 = 0.15, 0.06        # 起点脚位（膝盖微曲；不要用 q=0 直腿的奇异位形）
AMP_X, AMP_Z = 0.14, 0.10  # 前摆 0.14 m；抬起 0.10 m

SITE = "FL_foot"


# ----------------------------------------------------------------------
# 轨迹 + IK
# ----------------------------------------------------------------------
def make_trajectory():
    """x_ref, z_ref 及它们对时间的一、二阶导（解析）"""
    s = np.arange(N) * DT / T                 # 0 → 1 的归一化时间
    x = X0 + AMP_X * s
    z = Z0 + AMP_Z * np.sin(np.pi * s)

    xd = np.full(N, AMP_X / T)
    zd = AMP_Z * np.pi / T * np.cos(np.pi * s)
    xdd = np.zeros(N)
    zdd = -AMP_Z * (np.pi / T) ** 2 * np.sin(np.pi * s)
    return s, x, z, xd, zd, xdd, zdd


def ik_sagittal(x, z):
    """两连杆解析 IK：脚在 (x,z) → 关节角 (q1, q2)（取 q2 > 0 那支）

    腿的 FK（q=0 时腿竖直朝下）：
        x = 0.15 - L1·sin q1 - L2·sin(q1+q2)
        z = 0.42 - L1·cos q1 - L2·cos(q1+q2)
    """
    dx = x - HIP_X
    dz = HIP_Z - z                            # 向下的分量
    r2 = dx * dx + dz * dz
    cos_q2 = (r2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q2 = np.arccos(np.clip(cos_q2, -1.0, 1.0))       # 取正支
    beta = np.arctan2(dx, dz)                        # 脚偏离「正下方」的角度
    q1 = -beta - q2 / 2.0
    return np.array([q1, q2])


def jac_sagittal(q):
    """腿的 2x2 雅可比：ẋ = J q̇（行 = x,z；列 = q1,q2）"""
    q1, q2 = q
    s1, c1 = np.sin(q1), np.cos(q1)
    s12, c12 = np.sin(q1 + q2), np.cos(q1 + q2)
    return np.array([
        [-L1 * c1 - L2 * c12, -L2 * c12],
        [ L1 * s1 + L2 * s12,  L2 * s12],
    ])


def build_reference():
    s, xr, zr, xdr, zdr, xddr, zddr = make_trajectory()
    qref = np.array([ik_sagittal(xr[k], zr[k]) for k in range(N)])
    qdref = np.array([np.linalg.solve(jac_sagittal(qref[k]),
                                      np.array([xdr[k], zdr[k]])) for k in range(N)])
    return dict(x=xr, z=zr, xd=xdr, zd=zdr, xdd=xddr, zdd=zddr,
                q=qref, qd=qdref)


# ----------------------------------------------------------------------
# A. 关节空间 PD
# ----------------------------------------------------------------------
def run_pd(model, ref, Kp=50.0, Kd=2.0):
    """
    τ = h + Kp (q_ref − q) + Kd (q̇_ref − q̇)
      h = data.qfrc_bias = C·q̇ + g（MuJoCo 算好的）
    """
    d = mujoco.MjData(model)
    d.qpos[:] = ref["q"][0]
    d.qvel[:] = ref["qd"][0]
    mujoco.mj_forward(model, d)

    errs, taus = [], []
    for k in range(N):
        mujoco.mj_forward(model, d)
        h = d.qfrc_bias[:2].copy()
        tau = h + Kp * (ref["q"][k] - d.qpos) + Kd * (ref["qd"][k] - d.qvel)
        tau = np.clip(tau, -20.0, 20.0)

        x = d.site_xpos[model.site(SITE).id][[0, 2]]
        errs.append(np.linalg.norm(x - np.array([ref["x"][k], ref["z"][k]])))

        d.ctrl[:] = tau
        mujoco.mj_step(model, d)
        taus.append(tau)
    return np.array(errs), np.array(taus)


# ----------------------------------------------------------------------
# B. WBC QP
# ----------------------------------------------------------------------
def run_wbc(model, ref, Kp_ts=100.0, Kd_ts=20.0, tau_max=20.0, eps=1e-8,
            render_every=0, cam=None):
    """
    a_des = ẍ_ref + Kp_ts (x_ref − x) + Kd_ts (ẋ_ref − ẋ)
    min  ‖ J M⁻¹ (τ − h) + J̇q̇ − a_des ‖² + ε‖τ‖²
    s.t. |τ| ≤ tau_max

    render_every > 0 时顺便录 GIF 帧（返回 frames）
    """
    site_id = model.site(SITE).id
    body_id = model.site_bodyid[site_id]

    d = mujoco.MjData(model)
    d.qpos[:] = ref["q"][0]
    d.qvel[:] = ref["qd"][0]
    mujoco.mj_forward(model, d)

    renderer = None
    frames = []
    if render_every > 0:
        renderer = mujoco.Renderer(model, height=480, width=640)

    errs, taus = [], []
    for k in range(N):
        mujoco.mj_forward(model, d)

        # ---- 当前状态 ----
        x = d.site_xpos[site_id][[0, 2]].copy()          # 脚端 (x, z)
        qd = d.qvel.copy()

        jacp = np.zeros((3, model.nv))
        mujoco.mj_jacSite(model, d, jacp, None, site_id)
        J = jacp[[0, 2], :]                              # 2x2
        xdot = J @ qd

        M = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, d, M)                     # 4.2 的签名: (model, data, M)
        h = d.qfrc_bias[:2].copy()

        # J̇q̇：mj_jacDot 直接算 3×nv 的 J̇（点 = 当前脚端世界坐标，挂在 shin 上）
        jacp_d = np.zeros((3, model.nv))
        jacr_d = np.zeros((3, model.nv))
        mujoco.mj_jacDot(model, d, jacp_d, jacr_d, d.site_xpos[site_id].copy(), body_id)
        jdqd = jacp_d[[0, 2], :] @ qd

        # ---- 期望末端加速度 ----
        a_des = (np.array([ref["xdd"][k], ref["zdd"][k]])
                 + Kp_ts * (np.array([ref["x"][k], ref["z"][k]]) - x)
                 + Kd_ts * (np.array([ref["xd"][k], ref["zd"][k]]) - xdot))

        # ---- QP：min ‖B τ − c‖² + ε‖τ‖², |τ| ≤ tau_max ----
        B = J @ np.linalg.inv(M)
        c = a_des - jdqd + B @ h
        tau_v = cp.Variable(2)
        prob = cp.Problem(
            cp.Minimize(cp.sum_squares(B @ tau_v - c) + eps * cp.sum_squares(tau_v)),
            [tau_v <= tau_max, tau_v >= -tau_max])
        prob.solve()
        tau = np.array(tau_v.value).flatten()

        errs.append(np.linalg.norm(x - np.array([ref["x"][k], ref["z"][k]])))
        taus.append(tau)

        # ---- 渲染一帧（GIF 用）----
        if render_every > 0 and k % render_every == 0:
            d.mocap_pos[0] = [ref["x"][k], Y_MID, ref["z"][k]]
            mujoco.mj_forward(model, d)                    # 让 target 的 xpos 更新
            renderer.update_scene(d, camera=cam)
            img = renderer.render().copy()
            pil = Image.fromarray(img)
            ImageDraw.Draw(pil).text(
                (10, 10),
                f"t = {k * DT:.3f} s   err = {errs[-1] * 1000:.1f} mm   (WBC, slow x10)",
                fill=(255, 255, 255))
            frames.append(pil)

        # ---- 施加力矩、走一步 ----
        d.ctrl[:] = tau
        mujoco.mj_step(model, d)

    if renderer is not None:
        renderer.close()
    return np.array(errs), np.array(taus), frames


# ----------------------------------------------------------------------
def main():
    model = mujoco.MjModel.from_xml_string(XML)
    ref = build_reference()

    print("=== 0. 单腿模型 & 轨迹 ===")
    print(f"nq = {model.nq}, nv = {model.nv}, nu = {model.nu}  （2 个 hinge → 2/2/2）")
    print(f"轨迹: T = {T} s ({N} 步)，x_ref: {X0:.2f} → {X0 + AMP_X:.2f}，"
          f"z_ref: {Z0:.2f} → {Z0 + AMP_Z:.2f} → {Z0:.2f}")

    # IK 自检：把 q_ref 代回去，脚端 site 应该正好在 (x_ref, z_ref)
    d0 = mujoco.MjData(model)
    max_ik = 0.0
    for k in range(0, N, 10):
        d0.qpos[:] = ref["q"][k]
        mujoco.mj_forward(model, d0)
        p = d0.site_xpos[model.site(SITE).id][[0, 2]]
        max_ik = max(max_ik, np.linalg.norm(p - np.array([ref["x"][k], ref["z"][k]])))
    print(f"IK→FK 最大误差: {max_ik:.2e} m   (应为 ~1e-16)")
    assert max_ik < 1e-9

    # ---- A. 关节空间 PD ----
    e_pd, t_pd = run_pd(model, ref, Kp=50.0, Kd=2.0)
    print("\n=== A. 关节空间 PD ===")
    print("τ = h + Kp(q_ref−q) + Kd(q̇_ref−q̇),  Kp=50, Kd=2")
    print(f"脚端误差: mean = {e_pd.mean():.3e} m,  max = {e_pd.max():.3e} m")
    print(f"max|τ| = {np.abs(t_pd).max():.2f} N·m")

    # ---- B. WBC QP ----
    e_wbc, t_wbc, _ = run_wbc(model, ref, Kp_ts=100.0, Kd_ts=20.0, tau_max=20.0, eps=1e-8)
    print("\n=== B. WBC QP ===")
    print("a_des = ẍ_ref + Kp_ts(x_ref−x) + Kd_ts(ẋ_ref−ẋ),  "
          "Kp_ts=100, Kd_ts=20, tau_max=20, eps=1e-8")
    print(f"脚端误差: mean = {e_wbc.mean():.3e} m,  max = {e_wbc.max():.3e} m")
    print(f"max|τ| = {np.abs(t_wbc).max():.2f} N·m")

    print("\n=== 对比 ===")
    print(f"PD : mean {e_pd.mean():.3e}  max {e_pd.max():.3e}")
    print(f"WBC: mean {e_wbc.mean():.3e}  max {e_wbc.max():.3e}")

    # ---- GIF（WBC 版，10× 慢放：每 2 步一帧 → 150 帧 @ 25 fps = 6 s）----
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.22, Y_MID, 0.26]
    cam.distance = 0.95
    cam.azimuth = 90        # 从侧面看 x–z 平面
    cam.elevation = -15

    e_gif, _, frames = run_wbc(model, ref, Kp_ts=100.0, Kd_ts=20.0, tau_max=20.0,
                               eps=1e-8, render_every=2, cam=cam)
    fps = 25
    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:],
                   duration=int(1000 / fps), loop=0, optimize=True)
    print(f"\nGIF: {OUT_GIF}")
    print(f"   {len(frames)} 帧 @ {fps} fps = {len(frames) / fps:.1f} s 动画"
          f"（{T:.1f} s 仿真 → 10× 慢放）")


if __name__ == "__main__":
    main()