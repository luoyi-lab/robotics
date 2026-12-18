# 1.渲染后端设置
import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前设置 告诉 MuJoCo 使用 EGL 做无显示器离屏渲染。
# 2.导入与路径
import mujoco
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
XML_PATH = os.path.join(HERE, "day5_arm2link.xml")

L1 = L2 = 1.0


def fk_theory(q1, q2):
    """两连杆理论正运动学"""
    return np.array([
        L1 * np.cos(q1) + L2 * np.cos(q1 + q2),
        L1 * np.sin(q1) + L2 * np.sin(q1 + q2)
    ])


def main():
    # 1. 加载模型和数据
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    # 2. FK 对账
    print("=== 1. FK 对账 ===")
    site_id = model.site("ee").id  # 拿到 XML 里 <site name="ee"> 的编号，方便读它的世界坐标
    test_qs = [
        (0.3, 0.7),
        (0.0, 0.0),
        (1.2, -0.5),
        (0.5, 1.5),
        (-1.0, 2.0),
    ]
    max_err = 0.0
    for q1, q2 in test_qs:
        data.qpos[0] = q1
        data.qpos[1] = q2
        mujoco.mj_forward(model, data)  # 前向运动

        ee_mj = data.site_xpos[site_id][:2]  # site_xpos 返回世界坐标 [x,y,z]，取前两维与理论 FK 比
        ee_th = fk_theory(q1, q2)
        err = np.linalg.norm(ee_mj - ee_th)
        max_err = max(max_err, err)

        print(f"q=({q1:+.2f}, {q2:+.2f}) | MJ={ee_mj} | theory={ee_th} | err={err:.2e}")

    print(f"最大 FK 误差: {max_err:.2e} (要求 < 1e-6)")
    assert max_err < 1e-6

    # 3. 渲染一张能看清机械臂的图
    print("\n=== 2. 渲染 ===")
    data.qpos[0] = 0.5
    data.qpos[1] = 0.7
    mujoco.mj_forward(model, data)

    renderer = mujoco.Renderer(model, height=480, width=640)

    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.6, 0.7, 0.0]   # 机械臂展开区域中心
    cam.distance = 3.5                # 保证两根杆都在画面里
    cam.azimuth = 90                  # 绕 z 轴转到正上方看
    cam.elevation = -89               # 从上往下俯视（不要正好 -90，避免翻转）

    renderer.update_scene(data, camera=cam)
    img = renderer.render()

    img_path = os.path.join(HERE, "day5_mujoco_render.png")
    Image.fromarray(img).save(img_path)
    renderer.close()
    print(f"渲染图已保存: {img_path}")
    print(f"image shape: {img.shape}")

    # 4. 自由落体 1000 步
    print("\n=== 3. 自由落体 1000 步 ===")
    mujoco.mj_resetData(model, data)
    data.qpos[0] = 0.5
    data.qpos[1] = 0.7
    mujoco.mj_forward(model, data)

    for step in range(1000):
        mujoco.mj_step(model, data)

    print(f"1000 步后 qpos: {data.qpos[:2]}")   # 位置
    print(f"1000 步后 qvel: {data.qvel[:2]}")  # 速度
    ok = np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))
    print(f"数值是否有限: {ok}")
    assert ok

    print("\n✅ 全部通过")


if __name__ == "__main__":
    main()