今天是四足机器人第一课 从零手写quadruped.xml（MJCF）并用 Python 验证结构、初始接触、自由落体、四条腿对称性

今天是纯建模+验证，不学新控制算法。核心目标是把一棵四足树写对：trunk (freejoint) + 4 条腿，每条腿 2 个 hinge（hip pitch、knee pitch），共 8 个关节、8 个 motor

# 产出
week11_quadruped/quadruped.xml

week11_quadruped/day1_quad_model.py

week11_quadruped/day1_note.md

# 第一部分 quadruped.xml
先画出树，再写XML:
worldbody
├── floor (plane, z = 0)
└── trunk          ← 带 <freejoint/>（6 自由度） 把 trunk 放进世界：6 个自由度（3 平移 + 3 转动）
    ├── FL_thigh   ← joint FL_hip   → FL_shin ← joint FL_knee ── site FL_foot
    ├── FR_thigh   → FR_shin
    ├── RL_thigh   → RL_shin
    └── RR_thigh   → RR_shin

nq = 7 + 8 = 15      (freejoint 7 + 8 个 hinge)
nv = 6 + 8 = 14      (freejoint 6 + 8 个 hinge)
nu = 8               (8 个 motor)

nq / nv / nu	坐标数 / 速度数 / 执行器数

1.nq = 配置/位置的维数，等于 data.qpos 的长度 nq=15：

trunk 的 <freejoint/> → 贡献 7
一个 3D 自由刚体有 6 个自由度（3 平动 + 3 转动），但 MuJoCo 用四元数表示旋转以避免万向节锁：
位置：x, y, z → 3 个数
姿态：四元数 qw, qx, qy, qz → 4 个数
所以一个 freejoint 在 qpos 里占 7 个数。

8 个 hinge 关节 → 贡献 8
四条腿，每条腿有：
hip（1 个 hinge）
knee（1 个 hinge）
共 4×2=8 个 hinge。每个 hinge 只有 1 个角度，所以占 1 个 qpos

2.nv = 速度/动力学空间的维数，等于 data.qvel 的长度 nv = 14

trunk 的 <freejoint/> → 贡献 6
速度不需要四元数，直接用：
线速度：vx, vy, vz → 3
角速度：wx, wy, wz → 3
共 6。

8 个 hinge → 贡献 8
每个 hinge 有 1 个角速度，共 8

3.nu = 模型里 <actuator> 中定义的执行器个数，等于 data.ctrl 的长度 nu = 8
MJCF 里每条腿的 hip、knee 各配一个 <motor>：
4条腿×2个关节=8个 motor

# 第二部分 完整week11_quadruped/quadruped.xml
定义：2 关节/腿 × 4 腿 = 8 DOF（矢状面 pitch） 四足平面模型
DOF：自由度

矢状面 = sagittal plane

平面	             怎么切	                               对应动作	                                轴
矢状面	   前后 + 上下（x–z），像把人从侧面切开	   pitch 俯仰（抬头/低头、腿往前摆往后蹬）	          绕 y 轴
冠状面	     左右 + 上下（y–z），从正面切	              roll 横滚（左右歪）	                   绕 x 轴
水平面	     前后 + 左右（x–y），从上往下切	               yaw 偏航（左右转）	                    绕 z 轴

pitch / roll / yaw 是三个转动方向的名字，四足里常这样说：

pitch = 俯仰（绕 y 轴）——腿前后摆
roll = 横滚（绕 x 轴）——腿左右外展
yaw = 偏航（绕 z 轴）——腿水平扭转

所以「2 关节/腿 = 8 DOF（矢状面 pitch）」的意思是：
每条腿只有 2 个关节，两个关节的轴都是 y 轴（axis="0 1 0"），
腿只在侧面这个 x-z 平面里前后摆（hip 前后摆 + knee 屈伸）；
不做左右外展（roll），不做水平扭转（yaw）——先跑通 trot 再说。
所以模型里 8 个 hinge 全是 pitch 方向的自由度，没有 roll / yaw 方向的可动关节（trunk 的 freejoint 6 自由度是整机的，不算在内）

四条腿的统一结构
每条腿都是：
一个 thigh body（大腿），带 1 个 hinge（hip，髋 pitch）；
thigh 定义为 geom（capsule 胶囊体）和 inertial（通过 mass 给）；
thigh 下嵌套 shin body（小腿），位于大腿下端 pos="0 0 -0.2"；
shin body 带 1 个 hinge（knee，膝 pitch）、capsule、末端 <site name="..._foot">。

capsule 就是“圆柱 + 两端各加一个半球”的胶囊形状 而非 box的长方体形状 更符合腿部特征 

# 第三部分 week11_quadruped/day1_quad_model.py
要打出来：
model.nq / nv / nu → 15 / 14 / 8
mj_forward 后 data.ncon → 4，并打出这 4 个接触是哪两个 geom（应该全是 4 只脚 ↔ floor）
自由落体：mj_resetData → mj_step 500 步 → trunk 位置 qpos[:3]、np.isfinite(qpos).all()、data.contact.dist 的最小值（负得很多就是穿了）
四条腿对称：四个 foot <site> 的初始 site_xpos，前后/左右应镜像、z 相等
跑完不炸（isfinite）

四条判据：
nq/nv/nu = 15/14/8 ✅
初始 ncon == 4 ✅（> 4 = 腿蹭到 trunk → hip 的 y 往外挪，或加 <contact><exclude>）
自由落体 500 步：isfinite + 不穿模 ✅
四条腿对称 ✅

## 实际跑出来的数（`~/pybullet-env/bin/python day1_quad_model.py`）

```
=== 1. 结构数 ===
nq = 15   (freejoint 7 + 8 个 hinge)
nv = 14   (freejoint 6 + 8 个 hinge)
nu = 8   (8 个 motor)
njnt = 9, nbody = 10, ngeom = 10, len(data.ctrl) = 8
joint 名字: ['(freejoint)', 'FL_hip', 'FL_knee', 'FR_hip', 'FR_knee', 'RL_hip', 'RL_knee', 'RR_hip', 'RR_knee']
qpos 初值  : [0.   0.   0.42 1.   0.   0.   0.   0.   0.   0.   0.   0.   0.   0. 0. ]

=== 2. 初始接触（mj_forward 之后）===
ncon = 4
  floor <-> FL_shin_geom   dist = -0.000000
  floor <-> FR_shin_geom   dist = -0.000000
  floor <-> RL_shin_geom   dist = -0.000000
  floor <-> RR_shin_geom   dist = -0.000000

=== 3. 四条腿对称（初始 site_xpos）===
  FL_foot: [0.15  0.125 0.02 ]
  FR_foot: [ 0.15  -0.125  0.02 ]
  RL_foot: [-0.15   0.125  0.02 ]
  RR_foot: [-0.15  -0.125  0.02 ]
  ✅ 左右镜像 / 前后镜像 / 四个 z 相等

=== 4. 自由落体 500 步（500 × 0.002 = 1 s）===
起点: trunk z = 0.55 m（脚底离地 0.13 m），零初速、零控制
trunk 位置 qpos[:3] = [0.     0.     0.4193]
qpos finite: True,  qvel finite: True
ncon = 4,  data.contact.dist 最小值 = -0.000674
  ✅ 落地稳定，不穿模

✅ 全部通过
```

**四条判据全过。**

**几个读数的说明**

- 初始 4 个接触都是 `floor ↔ *_shin_geom` —— **脚不是单独的 geom**，是 shin 那根 capsule 末端的半球；`*_foot` 是 `<site>`（没有质量、不碰撞，只用来读坐标）
- `dist = -0.000000`：脚刚刚好贴地（带符号距离，负 = 穿进去）
- **自由落体起点**：`mj_resetData` 复位后 trunk 在 `0.42`、脚刚好贴地 —— 那不算落体；所以把 `qpos[2]` 抬到 `0.55`（脚底离地 0.13 m）再跑 500 步 → 落到底最低 z ≈ 0.409，弹回 `0.4193` 站住
- `joint 名字` 第一个 `(freejoint)` 是因为 `<freejoint/>` 没写 name（正常）
- `mass="0.5"` 写在 geom 上，MuJoCo 用 capsule 的形状自动算惯量 → 实测 body 质量 `trunk 5.0 / thigh 0.5 / shin 0.25` 对
- 慢放落地 GIF：`day1_drop_slowmo.gif`（10× 慢放：0.6 s 仿真 → 6 s 动画，150 帧 @25 fps），脚本 `day1_drop_gif.py`

---

# 第四部分 总结

**今天做了**
- 手写 `quadruped.xml`：trunk（`<freejoint/>`）+ 4 条腿 × (thigh → shin)，8 个 hinge + 8 个 motor
- `day1_quad_model.py`：四组验证（结构数 / 初始接触 / 对称性 / 自由落体）
- 辅助：`quadruped_dimensions.png`（尺寸图，`quadruped_dimensions.py` 画）、`day1_drop_slowmo.gif`

**今天碰到的坑 / 改掉的东西**

1. **timestep**：一开始写 `0.005` → 改成 **`0.002`**（计划值；W11 的 WBC 是 500~1000 Hz，0.005 只有 200 Hz）
2. **`<contact><exclude>` 其实是多余的**：MuJoCo 4.2 默认 `filterparent` 已经滤掉「有 joint 相连的父子 body」的接触
   - 实测：删掉 `<contact>` 块 → `ncon` 仍是 4；把 `filterparent` 关掉 → `ncon` 变 12（4 脚 + 4 条腿各 2 个膝部接触）
   - W10 的 `base_link ↔ link1` 没被滤掉是因为 `base_link` **没有 joint（welded）**，跟这里不一样
   - 4 行 exclude 留着当保险，注释改成了实测说法
3. **「自由落体」的起点**：`mj_resetData` 后是初始站姿（0.42，脚贴地），不是真的在落 → 抬到 0.55 再 step

**关键数**

| 项 | 值 |
| :--- | :--- |
| nq / nv / nu | 15 / 14 / 8 |
| njnt / nbody / ngeom | 9 / 10 / 10 |
| 初始 ncon | 4（floor ↔ 4 × shin_geom） |
| foot site | (±0.15, ±0.125, 0.02)，镜面对称 |
| 自由落体 500 步 | trunk z `0.4193`，isfinite，min dist `-0.000674` |

**下一步**：W11 Day 2 · 12/22 周二 · 单腿控制测试
