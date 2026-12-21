"""W11 Day 1 · 四足 MJCF 结构验证

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day1_quad_model.py

打四组数：
  1. nq / nv / nu  = 15 / 14 / 8
  2. mj_forward 后初始接触 ncon = 4（4 只脚 ↔ floor）
  3. 自由落体 500 步：不炸、不穿模
  4. 四条腿对称（四个 foot site 的初始坐标）
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 本脚本不渲染；和 day5 保持一致，必须在 import mujoco 之前设

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "quadruped.xml")

LEGS = ["FL", "FR", "RL", "RR"]


def main():
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    # ============================================================
    # 1. 结构数：nq / nv / nu
    # ============================================================
    print("=== 1. 结构数 ===")
    print(f"nq = {model.nq}   (freejoint 7 + 8 个 hinge)")
    print(f"nv = {model.nv}   (freejoint 6 + 8 个 hinge)")
    print(f"nu = {model.nu}   (8 个 motor)")
    print(f"njnt = {model.njnt}, nbody = {model.nbody}, ngeom = {model.ngeom}, "
          f"len(data.ctrl) = {len(data.ctrl)}")
    assert model.nq == 15, f"nq 应为 15，实际 {model.nq}"
    assert model.nv == 14, f"nv 应为 14，实际 {model.nv}"
    assert model.nu == 8,  f"nu 应为 8，实际 {model.nu}"
    assert len(data.ctrl) == model.nu

    jn = [model.joint(i).name or "(freejoint)" for i in range(model.njnt)]
    print(f"joint 名字: {jn}")
    print(f"qpos 初值  : {np.round(data.qpos, 4)}")
    print(f"  └ 前 7 个 = trunk 位置 (0, 0, 0.42) + 四元数 (1, 0, 0, 0)（w 在前）")

    # ============================================================
    # 2. 初始接触：mj_forward 之后数 ncon，打出每一对 geom
    # ============================================================
    print("\n=== 2. 初始接触（mj_forward 之后）===")
    mujoco.mj_forward(model, data)   # 不推进时间：只把当前 qpos 翻译成派生量（contact / site_xpos …）
    print(f"ncon = {data.ncon}")
    for i in range(data.ncon):
        c = data.contact[i]
        print(f"  {model.geom(c.geom1).name} <-> {model.geom(c.geom2).name}   "
              f"dist = {c.dist:.6f}")
    assert data.ncon == 4, f"初始应只有 4 个接触（4 只脚碰地），实际 {data.ncon}"
    for i in range(data.ncon):
        names = {model.geom(data.contact[i].geom1).name,
                 model.geom(data.contact[i].geom2).name}
        assert "floor" in names, f"初始接触应全是 floor ↔ 脚，实际 {names}"

    # ============================================================
    # 3. 四条腿对称：四个 foot site 的初始坐标
    # ============================================================
    print("\n=== 3. 四条腿对称（初始 site_xpos）===")
    foot = {k: data.site_xpos[model.site(k + "_foot").id].copy() for k in LEGS}
    for k in LEGS:
        print(f"  {k}_foot: {np.round(foot[k], 4)}")

    def mirror(p, axis):
        """把 p 沿 axis 轴取反（0=x, 1=y, 2=z）"""
        q = list(p)
        q[axis] = -q[axis]
        return np.array(q)

    assert np.allclose(foot["FL"], mirror(foot["FR"], 1)), "FL/FR 不关于 y 镜像（左右）"
    assert np.allclose(foot["FL"], mirror(foot["RL"], 0)), "FL/RL 不关于 x 镜像（前后）"
    assert np.allclose(foot["FR"], mirror(foot["RR"], 0)), "FR/RR 不关于 x 镜像（前后）"
    assert np.allclose([foot[k][2] for k in LEGS], foot["FL"][2]), "四个脚 z 不相等"
    print("  ✅ 左右镜像 / 前后镜像 / 四个 z 相等")

    # ============================================================
    # 4. 自由落体 500 步：不炸、不穿模
    # ============================================================
    print("\n=== 4. 自由落体 500 步（500 × 0.002 = 1 s）===")
    mujoco.mj_resetData(model, data)       # 回到初始状态：trunk (0,0,0.42)，关节全 0
    data.qpos[2] = 0.55                    # ← 抬到 0.55 m（脚底离地 0.13 m），才真的是“落体”
    mujoco.mj_forward(model, data)
    print(f"起点: trunk z = {data.qpos[2]:.2f} m（脚底离地 {data.qpos[2] - 0.42:.2f} m），零初速、零控制")
    for _ in range(500):
        mujoco.mj_step(model, data)        # 推进 1 步（forward + 积分）

    print(f"trunk 位置 qpos[:3] = {np.round(data.qpos[:3], 4)}")
    print(f"qpos finite: {np.isfinite(data.qpos).all()},  qvel finite: {np.isfinite(data.qvel).all()}")
    print(f"ncon = {data.ncon},  data.contact.dist 最小值 = {data.contact.dist.min():.6f}")
    assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(), "qpos/qvel 里有 NaN 或 inf（炸了）"
    assert data.contact.dist.min() > -0.01, "穿透太深（> 1 cm）"
    print("  ✅ 落地稳定，不穿模")

    print("\n✅ 全部通过")


if __name__ == "__main__":
    main()