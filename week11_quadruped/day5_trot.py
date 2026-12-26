"""W11 Day 5 · 开环 trot 步态

开环：步态轨迹完全按时间表走（没有状态反馈 / 没有 WBC）。
trot：对角两条腿同相 —— FL+RR 一组（相位 0），FR+RL 一组（相位 0.5）。

每条腿：脚端轨迹（支撑相贴地后扫 → 摆动相抬起前迈）→ 闭式 IK → q_ref(t)
         再用关节 PD 跟 q_ref：τ = Kp(q_ref−q) + Kd(q̇_ref−q̇) + h

参数：T = 0.4 s（2.5 Hz），半步长 A = 0.08 m，抬脚 H = 0.05 m，机身压低 Z_HIP = 0.36
      占空比 DUTY = 0.70（支撑相占 70% → 有 4 脚同时着地的重叠相，摇晃小很多）

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day5_trot.py
    → 打印 3 s 的位移/高度/倾角，并生成 day5_trot.gif
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import numpy as np
import mujoco
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "quadruped.xml")
OUT_GIF = os.path.join(HERE, "day5_trot.gif")

# ---------------- 步态参数 ----------------
DT = 0.002
T_GAIT = 0.4                # 一个步态周期（s）
T_SIM = 3.0                 # 仿真总时长
NSTEPS = int(round(T_SIM / DT))      # 1500

L = 0.20                    # 每段腿长（thigh = shin）
Z_HIP = 0.36                # 压低后的机身（hip）高度：0.42 时腿全伸 0.4，迈不开步
Z_FOOT = 0.02               # 脚 site 的 z（球心）；capsule 端头半径 0.02 → 底刚好 z=0
A = 0.08                    # 半步长（脚相对髋 ±A）
H = 0.05                    # 抬脚高度
DUTY = 0.70                 # 占空比（支撑相占比）：0.5 = 严格交替；0.7 = 有重叠相、稳

LEGS = ["FL", "FR", "RL", "RR"]
PHASE = {"FL": 0.0, "FR": 0.5, "RL": 0.5, "RR": 0.0}     # 对角同相
X_HIP = {"FL": 0.15, "FR": 0.15, "RL": -0.15, "RR": -0.15}

KP, KD = 50.0, 2.0
TAU_MAX = 20.0


# ----------------------------------------------------------------------
def foot_target(p):
    """相位 p ∈ [0,1) → 脚相对髋的 (dx, z)

    支撑相 p ∈ [0, DUTY)：dx 从 +A → −A，z = 0.02（贴地后扫 → 身体前进）
    摆动相 p ∈ [DUTY, 1)：dx 从 −A → +A，z 抬起 H·sin(πs)
    """
    p = p % 1.0
    if p < DUTY:
        s = p / DUTY
        return A * (1.0 - 2.0 * s), Z_FOOT
    s = (p - DUTY) / (1.0 - DUTY)
    return -A + 2.0 * A * s, Z_FOOT + H * np.sin(np.pi * s)


def ik_sagittal(dx, z):
    """闭式 IK：脚相对髋的 (dx, z) → (q1, q2)（Day 2 同款，取 q2>0）"""
    dz = Z_HIP - z                      # 向下的分量
    r2 = dx * dx + dz * dz
    c = (r2 - 2.0 * L * L) / (2.0 * L * L)
    q2 = np.arccos(np.clip(c, -1.0, 1.0))
    beta = np.arctan2(dx, dz)
    q1 = -beta - q2 / 2.0
    return q1, q2


def build_qref():
    """离线算 q_ref[NSTEPS, 8]：顺序 FL_hip, FL_knee, FR_..., RL_..., RR_..."""
    q = np.zeros((NSTEPS, 8))
    for k in range(NSTEPS):
        t = k * DT
        for i, leg in enumerate(LEGS):
            p = (t / T_GAIT + PHASE[leg]) % 1.0
            dx, z = foot_target(p)
            q1, q2 = ik_sagittal(dx, z)
            q[k, 2 * i] = q1
            q[k, 2 * i + 1] = q2
    return q


# ----------------------------------------------------------------------
def main():
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    qref = build_qref()
    qdref = np.gradient(qref, DT, axis=0)

    # 初始状态：压低到 0.36，脚直接放在第一个相位位形
    data.qpos[:3] = [0.0, 0.0, Z_HIP]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:] = qref[0]
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)

    print("=== W11 Day 5 · 开环 trot ===")
    print(f"T = {T_GAIT}s, A = {A}, H = {H}, DUTY = {DUTY}, Z_HIP = {Z_HIP}, "
          f"Kp = {KP}, Kd = {KD}")
    print(f"跑 {T_SIM}s = {NSTEPS} 步\n")

    # 相机：跟着 trunk 走（lookat 每帧更新），否则跑到画面外
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.distance = 1.15
    cam.azimuth = 135
    cam.elevation = -18

    renderer = mujoco.Renderer(model, height=480, width=640)
    frames = []

    xs, ys, zs, tilts, ncons, taus = [], [], [], [], [], []

    for k in range(NSTEPS):
        mujoco.mj_forward(model, data)

        tau = (KP * (qref[k] - data.qpos[7:])
               + KD * (qdref[k] - data.qvel[6:])
               + data.qfrc_bias[6:14])          # 8 个关节的 C·q̇ + g
        tau = np.clip(tau, -TAU_MAX, TAU_MAX)
        data.ctrl[:] = tau
        mujoco.mj_step(model, data)

        xs.append(float(data.qpos[0]))
        ys.append(float(data.qpos[1]))
        zs.append(float(data.qpos[2]))
        tilts.append(float(2.0 * np.arccos(np.clip(abs(data.qpos[3]), 0.0, 1.0))))
        ncons.append(int(data.ncon))
        taus.append(tau)

        if k % 250 == 0:
            print(f"k={k:4d}  t={k * DT:4.2f}s  x={data.qpos[0]:+.3f} m  "
                  f"z={data.qpos[2]:.3f}  ncon={data.ncon}")

        # 每 5 步录一帧（300 帧 @ 25 fps = 12 s 动画，4× 慢放）
        if k % 5 == 0:
            cam.lookat[:] = [data.qpos[0], data.qpos[1], 0.30]   # 跟着 trunk
            renderer.update_scene(data, camera=cam)
            img = renderer.render().copy()
            pil = Image.fromarray(img)
            ImageDraw.Draw(pil).text(
                (10, 10),
                f"t = {k * DT:.2f} s   x = {data.qpos[0]:+.2f} m   "
                f"z = {data.qpos[2]:.2f} m   ncon = {data.ncon}",
                fill=(255, 255, 255))
            frames.append(pil)

    renderer.close()

    xs = np.array(xs); ys = np.array(ys); zs = np.array(zs)
    tilts = np.array(tilts); ncons = np.array(ncons); taus = np.array(taus)

    print("\n=== 结果（3 s）===")
    print(f"x_end = {xs[-1]:+.3f} m   平均速度 = {xs[-1] / T_SIM:.3f} m/s")
    print(f"y_end = {ys[-1]:+.3f} m  （横向漂移，开环没有横向修正）")
    print(f"z: mean={zs.mean():.3f}  min={zs.min():.3f}  max={zs.max():.3f}  "
          f"std={zs.std():.4f}")
    print(f"tilt_max = {tilts.max():.3f} rad  ({np.degrees(tilts.max()):.1f}°)")
    print(f"ncon: {ncons.min()} ~ {ncons.max()}  （trot 有腾空相，正常）")
    print(f"max|tau| = {np.abs(taus).max():.1f} N·m")

    fps = 25
    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:],
                   duration=int(1000 / fps), loop=0, optimize=True)
    print(f"\nGIF: {OUT_GIF}")
    print(f"   {len(frames)} 帧 @ {fps} fps = {len(frames) / fps:.1f} s 动画"
          f"（{T_SIM:.1f} s 仿真 → 4× 慢放）")

    # ---- 验证 ----
    assert np.isfinite(xs).all() and np.isfinite(zs).all(), "仿真炸了"
    assert xs[-1] > 1.0, f"没往前走：x_end = {xs[-1]:.3f} m"
    assert zs.min() > 0.2, f"身子塌了：z_min = {zs.min():.3f}"
    print("\n✅ 开环 trot：机器人往前走了")


if __name__ == "__main__":
    main()
