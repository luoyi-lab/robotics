"""W11 Day 1 · 慢放四足自由落体落地过程 → day1_drop_slowmo.gif

做法：
  mj_resetData → 把 trunk 抬到 z=0.55（脚底离地 0.13 m）→ 每 2 步渲染一帧
  300 步 = 0.6 s 仿真时间 → 150 帧 @ 25 fps = 6 s 动画 → 约 10× 慢放

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day1_drop_gif.py
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "quadruped.xml")
OUT_GIF = os.path.join(HERE, "day1_drop_slowmo.gif")

DT = 0.002
Z0 = 0.55            # 起始高度（脚底离地 0.13 m）
STEPS = 300          # 0.6 s 仿真
EVERY = 2            # 每 2 步存一帧 → 150 帧
FPS = 25             # 150 / 25 = 6 s 的 GIF → 大约 10 倍慢放


def main():
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    mujoco.mj_resetData(model, data)
    data.qpos[2] = Z0
    mujoco.mj_forward(model, data)

    # 相机：从斜上方看（azimuth 135°），固定不动
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.0, 0.0, 0.30]
    cam.distance = 1.15
    cam.azimuth = 135
    cam.elevation = -18

    renderer = mujoco.Renderer(model, height=480, width=640)

    frames = []
    for k in range(STEPS):
        if k % EVERY == 0:
            renderer.update_scene(data, camera=cam)
            img = renderer.render().copy()
            pil = Image.fromarray(img)
            ImageDraw.Draw(pil).text(
                (10, 10), f"t = {k * DT:.3f} s   (slow motion x10)",
                fill=(255, 255, 255))
            frames.append(pil)
        mujoco.mj_step(model, data)

    renderer.close()
    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:],
                   duration=int(1000 / FPS), loop=0, optimize=True)
    print(f"saved: {OUT_GIF}")
    print(f"frames: {len(frames)}  ({STEPS * DT:.1f} s 仿真 → {len(frames) / FPS:.1f} s 动画)")
    print(f"end: trunk z = {data.qpos[2]:.4f}, min contact.dist = {data.contact.dist.min():.6f}")


if __name__ == "__main__":
    main()
