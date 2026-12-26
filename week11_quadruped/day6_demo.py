"""W11 Day 6 · 项目 B 演示 GIF：四足 trot 在棋盘格地面上走 30 s

用 Day 5 的开环 trot（T=0.4, A=0.08, H=0.05, DUTY=0.70, Z_HIP=0.36, Kp=50, Kd=2），
加载 quadruped.xml 时把 floor 换成棋盘格材质 → 能明显看出是在地面上走。

6.0 s 仿真（3000 步）→ 每 6 步一帧 → 500 帧 @60 ms/帧（16.7 fps）= 30 s 动画（5× 慢放）
→ quadruped_demo.gif

（分辨率 400×300 + 每 6 步一帧，是为了把 GIF 压到 ~10 MB 以内 —— 棋盘格地面细节多，
  640×480 / 600 帧那版有 23.7 MB，480×360 / 500 帧 13.4 MB，还是大）

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day6_demo.py
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import numpy as np
import mujoco
from PIL import Image, ImageDraw

import day5_trot as d5             # 复用 Day 5 的 foot_target / ik_sagittal / 参数

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "quadruped.xml")
OUT_GIF = os.path.join(HERE, "quadruped_demo.gif")

# ---------------- 演示设置 ----------------
DT = d5.DT
T_SIM = 6.0                      # 6 s 仿真
NSTEPS = int(round(T_SIM / DT))  # 3000
FRAME_EVERY = 6                  # 每 6 步一帧 → 500 帧
FRAME_MS = 60                    # 60 ms/帧 = 16.7 fps → 500 × 0.06 = 30 s 动画
RENDER_H, RENDER_W = 300, 400    # 分辨率（降一点，GIF 才不爆）

# 棋盘格地面（只影响渲染，不动动力学）
#   原来的 floor：<geom name="floor" type="plane" size="0 0 0.1" rgba="0.7 0.7 0.7 1"/>
#   换成 material="floor_mat"（棋盘纹理 + 一点点反射）
CHECKER_ASSET = """
  <asset>
    <texture name="floor_tex" type="2d" builtin="checker" width="512" height="512"
             rgb1="0.85 0.85 0.85" rgb2="0.55 0.55 0.55"/>
    <material name="floor_mat" texture="floor_tex" texrepeat="4 4"
              texuniform="true" reflectance="0.1"/>
  </asset>
"""


def load_model_with_floor():
    """读 quadruped.xml 的文本 → 插 <asset> 棋盘格 → floor 用这个材质 → from_xml_string"""
    xml = open(XML_PATH, encoding="utf-8").read()
    assert 'name="floor"' in xml, "quadruped.xml 里找不到 floor"
    xml = xml.replace("<worldbody>", CHECKER_ASSET + "\n  <worldbody>", 1)
    xml = xml.replace('size="0 0 0.1" rgba="0.7 0.7 0.7 1"',
                      'size="0 0 0.1" material="floor_mat"')
    assert 'material="floor_mat"' in xml
    return mujoco.MjModel.from_xml_string(xml)


def build_qref(nsteps):
    """Day 5 的 trot 轨迹：相位 → 脚端 (dx,z) → IK → q_ref[nsteps, 8]"""
    q = np.zeros((nsteps, 8))
    for k in range(nsteps):
        t = k * DT
        for i, leg in enumerate(d5.LEGS):
            p = (t / d5.T_GAIT + d5.PHASE[leg]) % 1.0
            dx, z = d5.foot_target(p)
            q1, q2 = d5.ik_sagittal(dx, z)
            q[k, 2 * i] = q1
            q[k, 2 * i + 1] = q2
    return q


def main():
    model = load_model_with_floor()
    data = mujoco.MjData(model)

    qref = build_qref(NSTEPS)
    qdref = np.gradient(qref, DT, axis=0)

    # 初始：压低到 Z_HIP，脚在第一个相位位形
    data.qpos[:3] = [0.0, 0.0, d5.Z_HIP]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:] = qref[0]
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)

    print("=== W11 Day 6 · 四足 trot 演示 GIF ===")
    print(f"trot 参数（Day 5）: T = {d5.T_GAIT}s, A = {d5.A}, H = {d5.H}, "
          f"DUTY = {d5.DUTY}, Z_HIP = {d5.Z_HIP}")
    print(f"地面: 棋盘格 floor_mat（texrepeat 4 4）")
    print(f"仿真 {T_SIM:.1f} s = {NSTEPS} 步 → 每 {FRAME_EVERY} 步一帧 → "
          f"{NSTEPS // FRAME_EVERY} 帧 @{1000 / FRAME_MS:.1f} fps = "
          f"{NSTEPS // FRAME_EVERY * FRAME_MS / 1000:.0f} s 动画\n")

    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.distance = 1.15
    cam.azimuth = 135
    cam.elevation = -18

    renderer = mujoco.Renderer(model, height=RENDER_H, width=RENDER_W)
    frames = []
    xs, ys, zs, tilts, ncons = [], [], [], [], []

    for k in range(NSTEPS):
        mujoco.mj_forward(model, data)

        tau = (d5.KP * (qref[k] - data.qpos[7:])
               + d5.KD * (qdref[k] - data.qvel[6:])
               + data.qfrc_bias[6:14])
        data.ctrl[:] = np.clip(tau, -d5.TAU_MAX, d5.TAU_MAX)
        mujoco.mj_step(model, data)

        xs.append(float(data.qpos[0]))
        ys.append(float(data.qpos[1]))
        zs.append(float(data.qpos[2]))
        tilts.append(float(2.0 * np.arccos(np.clip(abs(data.qpos[3]), 0.0, 1.0))))
        ncons.append(int(data.ncon))

        if k % 500 == 0:
            print(f"k={k:4d}  t={k * DT:4.2f}s  x={data.qpos[0]:+.3f} m  "
                  f"z={data.qpos[2]:.3f}  ncon={data.ncon}")

        if k % FRAME_EVERY == 0:
            cam.lookat[:] = [data.qpos[0], data.qpos[1], 0.30]   # 相机跟着 trunk
            renderer.update_scene(data, camera=cam)
            img = renderer.render().copy()
            pil = Image.fromarray(img)
            ImageDraw.Draw(pil).text(
                (10, 10),
                f"t = {k * DT:.2f} s   x = {data.qpos[0]:+.2f} m   ncon = {data.ncon}",
                fill=(255, 255, 255))
            frames.append(pil)

    renderer.close()
    xs = np.array(xs); ys = np.array(ys); zs = np.array(zs)
    tilts = np.array(tilts); ncons = np.array(ncons)

    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:],
                   duration=FRAME_MS, loop=0, optimize=True)
    size_mb = os.path.getsize(OUT_GIF) / 1e6

    print(f"\n=== 结果（{T_SIM:.0f} s）===")
    print(f"x_end = {xs[-1]:+.3f} m   平均速度 = {xs[-1] / T_SIM:.3f} m/s")
    print(f"y_end = {ys[-1]:+.3f} m")
    print(f"z: mean={zs.mean():.3f}  min={zs.min():.3f}  max={zs.max():.3f}  std={zs.std():.4f}")
    print(f"tilt_max = {tilts.max():.3f} rad ({np.degrees(tilts.max()):.1f}°)")
    print(f"ncon: {ncons.min()} ~ {ncons.max()}")
    print(f"\nGIF: {OUT_GIF}")
    print(f"   {len(frames)} 帧 @ {1000 / FRAME_MS:.1f} fps "
          f"({FRAME_MS} ms/帧) = {len(frames) * FRAME_MS / 1000:.0f} s 动画"
          f"（{T_SIM:.0f} s 仿真 → 5× 慢放）   文件 {size_mb:.1f} MB")

    assert np.isfinite(xs).all(), "仿真炸了"
    assert xs[-1] > 3.0, f"没走远：x_end = {xs[-1]:.3f} m"
    assert zs.min() > 0.2, f"身子塌了：z_min = {zs.min():.3f}"
    print("\n✅ 四足 trot 演示 GIF 完成")


if __name__ == "__main__":
    main()
