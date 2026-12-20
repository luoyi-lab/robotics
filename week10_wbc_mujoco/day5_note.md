今天的任务：从PyBullet切换到MuJoCo物理引擎 手写MJCF模型并且与之前的URDF/FK对账 确认离屏渲染能出图

# 三个目标：
1.MuJoCo 装好 + 离屏渲染能出图（今天最可能卡的地方，先花 20 分钟）
2.学 MJCF 语法（和 URDF 对照）
3.把 arm2link.urdf 手写成 arm2link.xml，FK 对得上，跑个自由落体

# 第一部分 安装和渲染测试
1.1 安装 

1.2 day5_test_render.py  一个最小可运行的“离屏渲染冒烟测试”。目的只有一个：先确认你的 WSL 里 MuJoCo 能把 3D 场景渲染成图片
    → 出图 day5_render_test.png（480×640，黑底一个灰球）

1.3 渲染走哪条路：MuJoCo 要把 3D 场景渲染成图片（Renderer.render()）时，底层必须调用 OpenGL
MUJOCO_GL	           是什么	                          我们环境
egl	          无显示器的 GPU/软件 EGL	         有 libEGL_mesa ✓ 先试它
glfw	             要 X 显示	             WSLg 在（DISPLAY=:0）→ 可以当备选
osmesa	              软件渲染  	没装（没有 libosmesa）→ 要 sudo apt install libosmesa6，密码过不去就先别用


注意到 我的终端一直显示(pybullet-env)  但其实里面已经有很多东西了：
cvxpy、matplotlib、PIL  →  W5 起就在
torch、gymnasium、sb3   →  W8 Day 6 装的
pybind11                → W10 Day 2 用 uv 装的
mujoco                  → 今天

这只是这个虚拟环境文件夹的名字 不是只有pybullet的意思

# 第二部分 MJCF vs URDF 要点
2.1 简单介绍
MJCF和URDF都是.xml 文件（但URDF一般是.urdf 见W4 day6_arm3.urdf） 
内部都是尖括号标签嵌套（<...>...</...>），都用来描述机器人模型
它们是两套不同的规范和语法，服务于不同的物理引擎

URDF 和 MJCF 描述的内容不同：
URDF  = 【几何 / 运动学描述】  —— 谁是谁的孩子、长什么样、转多快
         给 ROS / rviz / MoveIt 这类「看一眼、做规划」的工具用

MJCF  = 【完整的仿真模型】     —— 几何 + 执行器 + 传感器 + 接触参数 + 求解器设置
         给 MuJoCo 仿真引擎用

标准做法是：用于 MuJoCo 仿真时，直接写 MJCF；URDF 留给 ROS 生态

2.2 day5_arm2link.xml 一对一替代 W9 的 arm2link.urdf。核心目标：两连杆平面臂、参数一致、FK 能和理论公式对上

2.3 两者对比：
项	                          URDF	                               MJCF 
树结构	              <link>+<joint> 显式               	<body> 嵌套天然父子
关节位置	            <joint><origin>	           <body pos="..."> / <joint> 在 body 内
box size	           全长 1.0 0.06 0.06	                半长 0.5 0.03 0.03
惯量	               <inertia izz=0.084>	    <inertial diaginertia="0.01 0.084 0.084">
末端标记	                    无	                         <site name="ee">
重力	                URDF 不写，靠引擎设	         <option gravity="0 -9.81 0">  ⚠️ MuJoCo 默认 (0,0,-9.81)，平面臂要设成 -y
时间步	                       引擎设	                    <option timestep="0.005">  ⚠️ MuJoCo 默认 0.002
角度单位	                    弧度	                    <compiler angle="radian"/>  ⚠️ 不写默认 degree（range 会当角度）

对比可以再次清晰的看到URDF只是在描述模型 而 MJCF给出了完整的仿真模型

# 第三部分 实操

代码：`week10_wbc_mujoco/day5_mujoco_intro.py`　模型：`week10_wbc_mujoco/day5_arm2link.xml`

> ⚠️ 踩过一个：脚本里写 `arm2link.xml`，文件却叫 `day5_arm2link.xml` →
> `ValueError: ParseXML: Error opening file` → 改 `XML_PATH`。

## 3.1 FK 对账 —— mj_forward 读 site_xpos

```python
site_id = model.site("ee").id

data.qpos[0] = q1
data.qpos[1] = q2
mujoco.mj_forward(model, data)          # 算一遍前向运动学

ee_mj = data.site_xpos[site_id][:2]     # 末端（site "ee"）的世界坐标
err = np.linalg.norm(ee_mj - fk_theory(q1, q2))
```

五组角度的结果：

| q | MJ | theory | err |
| :--- | :--- | :--- | ---: |
| (0.3, 0.7) | [1.49563879, 1.13699119] | 同 | 2.22e-16 |
| (0.0, 0.0) | [2.0, 0.0] | 同 | 0 |
| (1.2, −0.5) | [1.12719994, 1.57625677] | 同 | 0 |
| (0.5, 1.5) | [0.46143573, 1.38872297] | 同 | 2.29e-16 |
| (−1.0, 2.0) | [1.08060461, 1.11e-16] | 同 | 1.11e-16 |

**最大 FK 误差 = `2.29e-16`（要求 < 1e-6）✅ —— 手上这个 MJCF 和原来的 URDF 是同一个模型。**

## 3.2 自由落体 1000 步

```python
mujoco.mj_resetData(model, data)
data.qpos[0], data.qpos[1] = 0.5, 0.7
for _ in range(1000):
    mujoco.mj_step(model, data)
```

```
1000 步后 qpos: [ 0.10263044 -0.77086273]
1000 步后 qvel: [ 1.18839981  1.24406831]
```

**`qpos` / `qvel` 是什么**：
- `data.qpos` = 广义坐标（关节位置）。本模型 `nq=2` → `[θ1, θ2]`，单位 rad
  （free joint 是 7 个数：3 位置 + 4 四元数；slide joint 是位移）
- `data.qvel` = 广义速度。`nv=2` → `[θ̇1, θ̇2]`，单位 rad/s

**1000 步 × timestep 0.005 = 5 秒**。重力（`gravity="0 -9.81 0"`）把手臂从 `(0.5, 0.7)` 拉到
`(0.10, -0.77)`，qvel 还有 1.19 / 1.24 rad/s —— **没有阻尼，一直在摆**。

> ⚠️ **12/19 更正**：Day 5 当天记的是 `[-0.2337, -1.1549]` / `[-0.201, 3.708]`，那时 XML 还没加
> `<contact><exclude>` —— base 和 link1 之间有 4 个接触点（`ncon = 4`），接触力把轨迹带偏了。
> Day 6 加上 exclude 之后重跑（`ncon = 0`）就是上面这组。**以这组为准。**

**「数值是否有限」**：

```python
np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))    # True
```

`isfinite` = 不是 NaN、不是 ±∞。
**仿真「炸了」时（步长太大 / 惯量不合法）数值会变成 inf 或 nan，而程序不会报错。**
所以跑完都要看一眼 —— 和 W9「infeasible 返回 0.0」是同一类静默错误。

## 3.3 渲染机械臂

```python
cam = mujoco.MjvCamera()
mujoco.mjv_defaultCamera(cam)
cam.lookat[:] = [0.6, 0.7, 0.0]   # 机械臂展开区域中心
cam.distance = 3.5
cam.azimuth = 90                  # 绕 z 轴
cam.elevation = -89               # 俯视（别正好 -90，避免翻转）

renderer = mujoco.Renderer(model, height=480, width=640)
renderer.update_scene(data, camera=cam)
img = renderer.render()
Image.fromarray(img).save("day5_mujoco_render.png")
```

→ `day5_mujoco_render.png`，480×640：黑底，蓝杆 + 红杆 + 灰色基座，俯视角度，看得清。
（`renderer.close()` 别忘了）

# 第四部分 总结
① 装 MuJoCo + 离屏渲染
② 学 MJCF 语法（和 URDF 对照）
③ 手写 day5_arm2link.xml → FK 对账 → 自由落体 → 渲染机械臂