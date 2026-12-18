import os
os.environ["MUJOCO_GL"] = "egl"   # 无显示器首选 egl；不行再试 glfw  告诉 MuJoCo 用 EGL 做无窗口的 OpenGL 离屏渲染
import mujoco
import numpy as np
from PIL import Image  # PIL.Image 用来把 render() 返回的 numpy 数组存成 PNG 文件

m = mujoco.MjModel.from_xml_string(   # 用内联 XML 字符串创建一个极简物理模型 m
    '<mujoco><worldbody><body><geom type="sphere" size="0.1"/></body></worldbody></mujoco>')
# XML含义：<mujoco>：根标签 <worldbody>：世界体 <body>：一个刚体，默认位置在原点 
# <geom type="sphere" size="0.1"/>：刚体上挂一个球体几何体，半径 0.1 米
d = mujoco.MjData(m)
# 创建与模型 m 对应的动态数据对象 d（MjData）。里面存有关节位置 qpos、速度 qvel、几何体世界位姿等运行时状态
mujoco.mj_forward(m, d)  # 执行一次前向运动学/动力学计算

r = mujoco.Renderer(m, height=480, width=640)  # 创建离屏渲染器 r
r.update_scene(d)  # 把当前 MjData 的状态更新到渲染场景中
img = r.render()  # 执行渲染，返回一个 NumPy 数组
Image.fromarray(img).save("/tmp/mj_test.png")
print("shape:", img.shape)