今天是单腿控制测试 目标是取四足的FL一条腿（固定 base，2 个 hinge，2 个 motor）让脚端跟踪：抬起-前摆-落下的0.6 s轨迹，分别用关节空间PD和W10的 WBC QP跑，比较脚端误差，并说明差异

简单讲一下今天关节空间PD和WBC的逻辑：
纯PD控制：
1.先用IK离线算出目标关节角qref(t)
2.在线直接用关节空间PD：τ = h + Kp(q_ref − q) − Kd·q̇
3.没有 QP、没有任务空间约束重分配，直接算力矩

WBC版本：
上层先用任务空间 PD 根据脚端目标 xref 算期望加速度ades=Kp(xref−x)+Kd(0−x˙)
这就是 WBC 里包含的 PD 部分

下层WBC QP 用完整动力学和力矩约束，把ades翻译成关节力矩τ
min ‖J M⁻¹(τ−h) + J̇q̇ − a_des‖² + ε‖τ‖², |τ| ≤ τ_max

补充：WBC 不一定非得用 PD 生成 ades，也可以直接给轨迹加速度、MPC 输出等；只是今天的实现用任务空间 PD 作为上层参考生成器
所以是：这条腿可以用单纯关节 PD，也可以用 WBC；今天的 WBC 内部上层用了任务空间 PD，下层用 QP 做动力学映射和约束分配

# 第一部分 单腿模型要点
1. 不带 <freejoint/>，不带 floor；base 固定在 world pos="0 0 0.42"
2. 只保留 FL 腿：FL_thigh pos="0.15 0.125 0"，FL_shin pos="0 0 -0.2"
3. 2 个 hinge：FL_hip、FL_knee，axis 0 1 0，range 分别为 [-1.2,1.2]、[-2,2]
4. 2 个 capsule：长度 0.2、半径 0.02，质量 0.5 / 0.25。
5. site FL_foot 在 0 0 -0.2。
6. 2 个 <motor>，ctrlrange ±20。

因此 nq=2, nv=2, nu=2；q=0 时 FL_foot 世界坐标应为 (0.15, 0.125, 0.02)

# 第二部分 脚端轨迹+IK
x = 0.15 − L1·sin q1 − L2·sin(q1+q2)
z = 0.42 − L1·cos q1 − L2·cos(q1+q2)

轨迹：
s = t / T,   T = 0.6           t是当前时间 s是归一化后的时间进度
x_ref = 0.15 + 0.14 * s                 # 往前摆 0.14 m
z_ref = 0.06 + 0.10 * sin(pi * s)       # 抬起 0.10 → 落回 0.06

# 第三部分 两条控制律

A 关节空间 PD（两段式：先 IK，再关节 PD）

   离线：q_ref(t) = IK(x_ref(t), z_ref(t))
         q̇_ref(t) = J⁻¹ · ẋ_ref(t)
   在线：τ = h + Kp·(q_ref − q) + Kd·(q̇_ref − q̇)
         h = data.qfrc_bias = C·q̇ + g   （MuJoCo 算好的）
         Kp = 50, Kd = 2，最后 clip 到 ±20 N·m

   ⚠️ (q̇_ref − q̇) 里的 q̇_ref 是参考速度前馈：轨迹提前算好，参考速度已知，不用等误差出现。
      「纯 PD」= 不加前馈（−Kd·q̇）：稳态滞后 = (Kd/Kp)·q̇_ref —— 实测 Kp=20, Kd=1 → mean 17 mm；
      加了前馈才 0.95 mm

B WBC：上层算 a_des（任务空间 PD + 前馈），下层 QP 出 τ

   a_des = ẍ_ref + Kp_ts·(x_ref − x) + Kd_ts·(ẋ_ref − ẋ)        ẋ = J·q̇
           Kp_ts = 100, Kd_ts = 20
           ẋ_ref、ẍ_ref 是轨迹的解析导数：
             ẋ_ref = 0.14/T = 0.233 m/s
             ż_ref = 0.10·(π/T)·cos(πs)
             z̈_ref = −0.10·(π/T)²·sin(πs)

   min  ‖ J·M⁻¹(τ − h) + J̇q̇ − a_des ‖² + ε‖τ‖²
   s.t. |τ| ≤ τ_max = 20,  ε = 1e-8

   （相比「纯」任务空间 PD 的 a_des = Kp_ts(x_ref−x) + Kd_ts(0−ẋ)，多了 ẍ_ref 和 Kd_ts·ẋ_ref 两项前馈）

# 第四部分 day2_single_leg.py

跑：`cd ~/robotics/week11_quadruped && ~/pybullet-env/bin/python day2_single_leg.py`（约 10 s）

文件结构：

| 块 | 干什么 |
| :--- | :--- |
| `XML`（内联） | 单腿模型：固定 `base` + FL 腿（2 hinge / 2 motor）+ 视觉地板 + `mocap` 目标点（绿球，不参与动力学） |
| `make_trajectory` | `x_ref, z_ref` 及一、二阶导（解析） |
| `ik_sagittal` | 闭式 IK：`r → cos q2 → q2`；`β = atan2(dx, dz)`；`q1 = −β − q2/2`（取 q2 > 0 那支） |
| `jac_sagittal` | 2×2 雅可比 J（行 = x,z；列 = q1,q2） |
| `build_reference` | `q_ref[]`、`q̇_ref[] = J⁻¹·ẋ_ref` |
| `run_pd` | A：`τ = h + Kp(q_ref−q) + Kd(q̇_ref−q̇)` |
| `run_wbc` | B：`a_des` → QP → τ；`render_every>0` 时顺便录 GIF 帧 |
| `main` | 模型/轨迹 → A → B → 对比 → GIF |

关键实现：

- **参考前馈**：PD 用 `q̇_ref`，WBC 用 `ẋ_ref`、`ẍ_ref`（轨迹是提前算好的，参考速度 / 加速度已知）。
  不加前馈：纯 PD（Kp=20, Kd=1）只有 17 mm → 加了才 0.95 mm。
- WBC 的 `M / h / J / J̇q̇` 全部用 MuJoCo 给（腿是 x–z 平面、重力 −z，**别照抄 W10 手臂那套 x–y / 重力 −y 的解析式**）：
  - `M = mujoco.mj_fullM(model, data, M)` —— 4.2 的签名是 `(model, data, M)`，2×2
  - `h = data.qfrc_bias[:2]`（= C·q̇ + g）
  - `J = mujoco.mj_jacSite(model, data, jacp, None, site)` 的 `jacp[[0, 2], :]`（x、z 两行）
  - `J̇q̇ = mujoco.mj_jacDot(..., jacp_d, jacr_d, site_xpos, site_bodyid)` 的 `[[0, 2], :] @ q̇`
- 增益：PD `Kp=50, Kd=2`；WBC `Kp_ts=100, Kd_ts=20, tau_max=20, eps=1e-8`
  （腿的惯量 ~0.03，比 W10 手臂小 ~100 倍 → PD 增益不能大：试过 Kp=80, Kd=3 已经抖发散）

实测输出：

```
=== 0. 单腿模型 & 轨迹 ===
nq = 2, nv = 2, nu = 2  （2 个 hinge → 2/2/2）
轨迹: T = 0.6 s (300 步)，x_ref: 0.15 → 0.29，z_ref: 0.06 → 0.16 → 0.06
IK→FK 最大误差: 1.11e-16 m   (应为 ~1e-16)

=== A. 关节空间 PD ===
τ = h + Kp(q_ref−q) + Kd(q̇_ref−q̇),  Kp=50, Kd=2
脚端误差: mean = 9.537e-04 m,  max = 3.672e-03 m
max|τ| = 0.57 N·m

=== B. WBC QP ===
a_des = ẍ_ref + Kp_ts(x_ref−x) + Kd_ts(ẋ_ref−ẋ),  Kp_ts=100, Kd_ts=20, tau_max=20, eps=1e-8
脚端误差: mean = 4.620e-04 m,  max = 5.684e-04 m
max|τ| = 0.78 N·m

=== 对比 ===
PD : mean 9.537e-04  max 3.672e-03
WBC: mean 4.620e-04  max 5.684e-04

GIF: /home/ly200/robotics/week11_quadruped/day2_single_leg_slowmo.gif
   150 帧 @ 25 fps = 6.0 s 动画（0.6 s 仿真 → 10× 慢放）
```

对比：

| | 脚端误差 mean | 脚端误差 max | max\|τ\| |
| :--- | ---: | ---: | ---: |
| A 关节空间 PD | 9.537e-04 m（0.95 mm） | 3.672e-03 m（3.67 mm） | 0.57 N·m |
| B WBC QP | 4.620e-04 m（0.46 mm） | 5.684e-04 m（0.57 mm） | 0.78 N·m |

差异说明：

- **WBC 的 mean 约是 PD 的一半，max 只有 PD 的 ~1/6.5**
- **PD 的最大误差在轨迹末尾**（k=299，t=0.598 s）：那一刻腿快伸直（r=0.386 m，q2=0.526 rad），雅可比接近奇异、所需关节速度最大（|q̇| ≈ 10 rad/s）→ 关节空间 PD 追得最吃力；
  误差随时间从 0.67 mm（t=0.06）一路涨到 3.67 mm（t=0.598）
- **WBC 误差全程平稳 ~0.5 mm**（最大 0.568 mm 在 t=0.382 s）—— 它直接在任务空间闭环（看 x 的误差），不用经 IK 把误差从关节空间放回任务空间
- 两者 `max|τ|` 都 ≪ `τ_max = 20` → **今天约束一次都没顶到**（无约束 = 解析解成立的情形）；WBC 约束的威力要到 Day 3 四足站立才用得上
- GIF（`day2_single_leg_slowmo.gif`）：WBC 版，10× 慢放（每 2 步一帧 → 150 帧 @ 25 fps = 6 s）；绿球 = mocap 目标点，左上角显示 t 和 err(mm)

# 第五部分 精炼总结

- **单腿模型**：固定 base + FL 腿（2 hinge）→ `nq = nv = nu = 2`；IK→FK 回代 `1.11e-16`
- **轨迹**：0.6 s（300 步 @0.002），x 0.15 → 0.29，z 0.06 → 0.16 → 0.06（起终点留点屈膝，避开 q=0 直腿的奇异位形）
- **A 关节空间 PD**：IK → q_ref → `τ = h + Kp(q_ref−q) + Kd(q̇_ref−q̇)`（Kp=50, Kd=2）→ mean **0.95 mm** / max **3.67 mm**
- **B WBC QP**：`a_des = ẍ_ref + Kp_ts(x_ref−x) + Kd_ts(ẋ_ref−ẋ)` → min ‖J M⁻¹(τ−h) + J̇q̇ − a_des‖² + ε‖τ‖²（Kp_ts=100, Kd_ts=20）→ mean **0.46 mm** / max **0.57 mm**
- **结论：WBC mean ≈ PD 的 1/2，max ≈ 1/6.5**；PD 最大误差出现在轨迹末尾（腿快伸直、J 接近奇异）；WBC 直接在任务空间闭环，全程 ~0.5 mm
- **约束没顶到**：`max|τ|` 0.78 ≪ 20 → 无约束时 QP 解 = 解析解；约束的用处看 Day 3
- 坑 1：**别抄 W10 的 x–y 解析式**（这里是 x–z、重力 −z）→ 用 `mj_fullM` / `qfrc_bias` / `mj_jacSite` / `mj_jacDot`
- 坑 2：**不加参考前馈差一个量级**（17 mm → 0.95 mm）
- 坑 3：腿的惯量 ~0.03（比手臂小 ~100 倍），**PD 增益要小**（Kp=80, Kd=3 已发散）
- 产出：`day2_single_leg.py`、`day2_single_leg_slowmo.gif`
- 下一步：**W11 Day 3** · MPC + WBC 架构 + 四足站立（初版）

