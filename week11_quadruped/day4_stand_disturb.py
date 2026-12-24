"""W11 Day 4 · 四足站立平衡（抗扰）

在 Day 3 的站立 WBC QP 上，给 trunk 加一个水平扰动力(+x)，撤掉后看它能不能恢复；
再对比 WBC 权重（站高 vs 姿态）对恢复的影响；并录一段 GIF。

扰动：F = 10 N 沿 +x，k = 500 → 600（t = 1.0 → 1.2 s，推 0.2 s），总 1500 步（3 s）
恢复时间口径：撤力后，第一个「|x| < 5 mm 且之后一直保持」的时刻 t_rec
             恢复时间 = t_rec − t_off

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day4_stand_disturb.py
    （1 组基线 + 3 组权重 × 1500 步 ≈ 1.5–2 min）
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import numpy as np
import mujoco
import cvxpy as cp
from PIL import Image, ImageDraw

import day3_stand as d3            # 复用 build_S / quat_to_rotvec / contact_terms / desired_accel

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "quadruped.xml")
OUT_GIF = os.path.join(HERE, "day4_stand_disturb.gif")

# ---------------- 扰动设置 ----------------
F_PUSH = 10.0          # 水平扰动力（+x，N）
K_ON, K_OFF = 500, 600 # t = 1.0 → 1.2 s（0.2 s）
NSTEPS = 1500          # 3 s
X_THRESH = 0.005       # 恢复判据：|x| < 5 mm


# ----------------------------------------------------------------------
def run_disturb(model, S, site_ids, tid, F=F_PUSH, k_on=K_ON, k_off=K_OFF,
                nsteps=NSTEPS, W_ang=1.0, W_z=1.0, render_every=0, cam=None):
    # model 是 MuJoCo 的静态模型对象（mujoco.MjModel），从 quadruped.xml 解析出来的“机器人说明书”
    """跑一次：站立 + 扰动力（窗口内）→ 返回记录

    W_ang: 权重 W[3:6]（姿态 roll/pitch/yaw）
    W_z  : 权重 W[2]  （站高 z）
    render_every > 0 时顺便录 GIF 帧
    """
    nv = model.nv
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    W = np.ones(14)
    W[3:6] = W_ang
    W[2] = W_z

    renderer = None
    frames = []
    if render_every > 0:
        renderer = mujoco.Renderer(model, height=480, width=640)

    xs, zs, tilts, ncons, taus = [], [], [], [], []
    for k in range(nsteps):
        mujoco.mj_forward(model, data)
        M = np.zeros((nv, nv))
        mujoco.mj_fullM(model, data, M)
        h = data.qfrc_bias.copy()
        Jc, Jcv = d3.contact_terms(model, data, site_ids)
        vd = d3.desired_accel(data)

        Minv = np.linalg.inv(M)
        tau = cp.Variable(8)
        f = cp.Variable(12)
        vdot = Minv @ (S.T @ tau + Jc.T @ f - h)

        cons = [Jc @ vdot + Jcv == 0, tau <= d3.TAU_MAX, tau >= -d3.TAU_MAX]
        for i in range(4):
            fx, fy, fz = f[3 * i], f[3 * i + 1], f[3 * i + 2]
            cons += [fx <= d3.MU * fz, -fx <= d3.MU * fz,
                     fy <= d3.MU * fz, -fy <= d3.MU * fz, fz >= 0]

        prob = cp.Problem(
            cp.Minimize(cp.sum_squares(cp.multiply(W, vdot - vd))
                        + d3.EPS_TAU * cp.sum_squares(tau)
                        + d3.EPS_F * cp.sum_squares(f)),
            cons)
        prob.solve()
        if prob.status not in ("optimal", "optimal_inaccurate"):
            print(f"  [k={k}] QP status = {prob.status}（ncon={data.ncon}）→ 扰动太大，提前停")
            break

        tau_v = np.array(tau.value).flatten()
        data.ctrl[:] = np.clip(tau_v, -d3.TAU_MAX, d3.TAU_MAX)

        # 外部扰动力：每步先清零，窗口内才加
        data.xfrc_applied[:] = 0.0
        if k_on <= k < k_off:
            data.xfrc_applied[tid, 0] = F
        mujoco.mj_step(model, data)

        xs.append(float(data.qpos[0]))
        zs.append(float(data.qpos[2]))
        tilts.append(float(np.linalg.norm(d3.quat_to_rotvec(data.qpos[3:7]))))
        ncons.append(int(data.ncon))
        taus.append(tau_v)

        if renderer is not None and k % render_every == 0:
            renderer.update_scene(data, camera=cam)
            img = renderer.render().copy()
            pil = Image.fromarray(img)
            pushtxt = "   PUSH F=10N ->" if k_on <= k < k_off else ""
            ImageDraw.Draw(pil).text(
                (10, 10),
                f"t = {k * d3.DT:.2f} s   x = {data.qpos[0] * 1000:+.1f} mm   "
                f"tilt = {tilts[-1] * 1000:.0f} mrad{pushtxt}",
                fill=(255, 255, 255))
            frames.append(pil)

    if renderer is not None:
        renderer.close()
    return dict(xs=np.array(xs), zs=np.array(zs), tilts=np.array(tilts),
                ncons=np.array(ncons), taus=np.array(taus), frames=frames)


def recovery_time(xs, k_off, thresh=X_THRESH, dt=None):
    """从 k_off 起找第一个 k：之后一直 |x| < thresh → 返回 (k_rec, t_rec, 恢复时间)"""
    dt = d3.DT if dt is None else dt
    ok = np.abs(xs) < thresh
    for k in range(k_off, len(xs)):
        if ok[k:].all():
            return k, k * dt, (k - k_off) * dt
    return None, None, None


# ----------------------------------------------------------------------
def main():
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    site_ids = [model.site(s).id for s in d3.FEET]
    S = d3.build_S(model)
    tid = model.body("trunk").id

    print("=== W11 Day 4 · 四足站立抗扰 ===")
    print(f"扰动: F = {F_PUSH} N 沿 +x，k = {K_ON}→{K_OFF} "
          f"(t = {K_ON * d3.DT:.1f}→{K_OFF * d3.DT:.1f} s)，总 {NSTEPS} 步 ({NSTEPS * d3.DT:.0f} s)")

    # 相机（顺便给 GIF 用）
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.0, 0.0, 0.30]
    cam.distance = 1.15
    cam.azimuth = 135
    cam.elevation = -18

    # ---------- 1. 基线（W 全 1，同时录 GIF） ----------
    r0 = run_disturb(model, S, site_ids, tid, render_every=5, cam=cam)
    xs = r0["xs"]
    k_rec, t_rec, tr = recovery_time(xs, K_OFF)

    print("\n=== 1. 基线（W 全 1）===")
    print(f"peak |x|  = {np.abs(xs).max():.4f} m")
    print(f"peak tilt = {r0['tilts'].max():.4f} rad")
    print(f"z_min     = {r0['zs'].min():.4f} m")
    print(f"ncon      = {r0['ncons'].min()} ~ {r0['ncons'].max()}")
    print(f"max|tau|  = {np.abs(r0['taus']).max():.2f} N·m")
    if k_rec is None:
        print("  ❌ 没有恢复（|x| 没回到 5 mm 内）")
    else:
        print(f"恢复: 撤力 t_off = {K_OFF * d3.DT:.2f} s → t_rec = {t_rec:.3f} s "
              f"→ 恢复时间 = {tr:.3f} s")
    print(f"终态: x = {xs[-1]:+.4f} m, z = {r0['zs'][-1]:.4f} m")

    # ---------- 2. 权重对比（站高 vs 姿态） ----------
    print("\n=== 2. 权重对比（站高 vs 姿态）===")
    print(f"{'W_ang':>6} {'W_z':>5} {'peak|x|':>9} {'tilt':>8} {'z_min':>8} "
          f"{'ncon_min':>8} {'恢复时间':>8}")
    rows = [("baseline", 1.0, 1.0, r0)]
    for W_ang, W_z in [(1.0, 100.0), (100.0, 1.0), (100.0, 100.0)]:
        rr = run_disturb(model, S, site_ids, tid, W_ang=W_ang, W_z=W_z)
        rows.append(("", W_ang, W_z, rr))

    for _, W_ang, W_z, rr in rows:
        _, _, trr = recovery_time(rr["xs"], K_OFF)
        trs = f"{trr:.3f}s" if trr is not None else "—"
        print(f"{W_ang:6.0f} {W_z:5.0f} {np.abs(rr['xs']).max():9.4f} "
              f"{rr['tilts'].max():8.4f} {rr['zs'].min():8.4f} "
              f"{rr['ncons'].min():8d} {trs:>8}")

    # ---------- 3. GIF（基线） ----------
    frames = r0["frames"]
    fps = 25
    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:],
                   duration=int(1000 / fps), loop=0, optimize=True)
    print(f"\nGIF: {OUT_GIF}")
    print(f"   {len(frames)} 帧 @ {fps} fps = {len(frames) / fps:.1f} s 动画"
          f"（{NSTEPS * d3.DT:.1f} s 仿真 → 4× 慢放）")

    # ---------- 验证 ----------
    assert k_rec is not None, "扰动后没有恢复"
    print("\n✅ 基线：施加扰动后能恢复")


if __name__ == "__main__":
    main()
