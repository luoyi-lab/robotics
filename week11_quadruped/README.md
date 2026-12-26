# 项目 B · 四足机器人：WBC 站立 + 开环 trot 步态（W11 第一版）

> **一句话**：手写 8 自由度四足 MJCF（MuJoCo）→ 带接触力 / 摩擦锥的全身体控（WBC）QP 站稳 →
> 抗 10 N 推力 → 开环 trot 步态往前走。
>
> **三句话**：
> 1. 手写了一个 8 自由度的四足 MJCF 模型（MuJoCo）：trunk freejoint + 4 条 2 关节腿。
> 2. 全身控制 WBC 用带接触力 / 摩擦锥的 QP 稳住站姿：10 s 高度误差 0.7 mm，被 10 N 推一下 1.5 s 恢复。
> 3. 开环 trot 步态能往前走：0.72 m/s（3 s 走 2.17 m）。

![四足 trot 演示](quadruped_demo.gif)

---

## 1. 这是什么

W11 这一周，从零把一台四足做出来：

```
D1  四足 MJCF 建模          trunk(freejoint) + 4 条腿 × (thigh → shin) = 8 hinge / 8 motor
D2  单腿控制测试            固定 base + FL 腿：关节 PD vs WBC QP
D3  MPC+WBC 架构 + 站立     14 维动力学 Mν̇ + h = Sᵀτ + Jcᵀf；变量 τ(8) + f(12)；接触不滑 + 摩擦锥
D4  抗扰                    trunk 加 10 N 水平力 0.2 s → 1.52 s 恢复；调 WBC 权重（站高 vs 姿态）
D5  开环 trot 步态          对角同相（FL+RR / FR+RL）；脚端轨迹 → IK → q_ref → 关节 PD
D6  演示                    30 s GIF + 本 README
```

**控制架构**（详见 `day3_system_diagram.md`）：

```
  站姿参考 (p_des, q_des)
        │
        ▼
  MPC  20~100 Hz            ← 还没实现（框图里留位）；现在 ν̇_des 由 PD 直接给
        │  a_des / ν̇_des
        ▼
  WBC  500~1000 Hz          QP: min ‖ν̇ − ν̇_des‖² + ετ‖τ‖² + εf‖f‖²
                                s.t. Mν̇ + h = Sᵀτ + Jcᵀf
                                     Jc ν̇ + J̇cν = 0             （4 脚不滑）
                                     |fx|, |fy| ≤ μ fz, fz ≥ 0   （摩擦锥，μ = 0.6）
                                     |τ| ≤ 20
        │  τ (8)
        ▼
  MuJoCo 动力学 + 接触        mj_step, dt = 0.002 (500 Hz)
        │  q, q̇
        └── 反馈 → WBC（每拍）
```

**模型 `quadruped.xml`**：

| 项 | 值 |
| :--- | :--- |
| trunk | box 0.40 × 0.20 × 0.08 m，mass 5.0，带 `<freejoint/>`（6 自由度） |
| 4 条腿 | FL / FR / RL / RR；每条 thigh + shin 两段 capsule，各长 0.20 m、半径 0.02，mass 0.5 / 0.25 |
| 关节 | 8 个 hinge，`axis="0 1 0"`（矢状面 pitch）；hip ±1.2 rad、knee ±2 rad |
| 执行器 | 8 个 `<motor>`，`ctrlrange ±20 N·m` |
| 维度 | `nq = 15`（7 + 8）、`nv = 14`（6 + 8）、`nu = 8` |
| 初始站位 | trunk (0, 0, 0.42)；4 只脚刚好贴地（初始 `ncon = 4`）；foot site (±0.15, ±0.125, 0.02) |
| 时间步 | 0.002 s（500 Hz） |

---

## 2. 文件清单

### 按天

| 天 | 文件 | 内容 |
| :--- | :--- | :--- |
| D1 | `quadruped.xml`、`day1_quad_model.py`、`day1_note.md`、`day1_drop_gif.py` + `day1_drop_slowmo.gif`、`quadruped_dimensions.py` + `.png` | 手写 MJCF；结构 / 接触 / 对称 / 自由落体验证；10× 慢放落地 |
| D2 | `day2_single_leg.py`、`day2_note.md`、`day2_single_leg_slowmo.gif` | 固定 base 单腿：关节 PD vs WBC QP |
| D3 | `day3_system_diagram.md`、`day3_stand.py`、`day3_note.md` | 系统框图 + 四足站立（τ + f 的 QP） |
| D4 | `day4_stand_disturb.py`、`day4_stand_disturb.gif`、`day4_note.md` | 抗扰 + WBC 权重对比 |
| D5 | `day5_trot.py`、`day5_trot.gif`、`day5_note.md` | 开环 trot 步态 |
| D6 | `day6_demo.py`、`quadruped_demo.gif`、`day6_note.md` | 30 s 演示 GIF（棋盘格地面） |
| 计划 | `00_W11_计划.md` | W11 周计划 |

### 图片 / 动图

| 文件 | 内容 |
| :--- | :--- |
| `quadruped_demo.gif` | **30 s 演示**（Day 5 trot，棋盘格地面，400×300，10.4 MB） |
| `day5_trot.gif` | trot 12 s（4× 慢放，640×480） |
| `day4_stand_disturb.gif` | 推一下恢复 12 s（4× 慢放，640×480） |
| `day2_single_leg_slowmo.gif` | 单腿轨迹 6 s（10× 慢放） |
| `day1_drop_slowmo.gif` | 自由落体落地 6 s（10× 慢放） |
| `quadruped_dimensions.png` | 四足尺寸图（侧视 + 俯视） |

### 依赖的外部内容

| 在哪 | 什么 |
| :--- | :--- |
| `../week10_wbc_mujoco/` | W10 的 WBC 推导、单腿 WBC 的 QP 参考 |
| （无其他库依赖） | 全部脚本只依赖 numpy / mujoco / cvxpy / pillow（+ matplotlib 只画尺寸图） |

---

## 3. 怎么跑

### 3.1 环境

```bash
~/pybullet-env/bin/python     # venv（不是系统的 python3）
```

| 包 | 实测版本 |
| :--- | :--- |
| `numpy` | 2.4.6 |
| `mujoco` | 4.2.0 |
| `cvxpy` | 1.9.3 |
| `pillow` | 12.3.0 |
| `matplotlib` | 3.11.2（只有 `quadruped_dimensions.py` 用） |

> ⚠️ `MUJOCO_GL=egl` 必须在 `import mujoco` 之前设（脚本里已写）。

### 3.2 一条条跑（都在 `~/robotics/week11_quadruped`）

```bash
cd ~/robotics/week11_quadruped

~/pybullet-env/bin/python day1_quad_model.py     # 结构验证（< 1 s）
~/pybullet-env/bin/python day1_drop_gif.py       # 自由落体 10× 慢放 GIF
~/pybullet-env/bin/python day2_single_leg.py     # 单腿 PD vs WBC（~10 s）
~/pybullet-env/bin/python day3_stand.py          # 站立 10 s（~67 s）
~/pybullet-env/bin/python day4_stand_disturb.py  # 抗扰 + 权重对比（~1 分 42 秒）
~/pybullet-env/bin/python day5_trot.py           # trot 3 s（~11 s）
~/pybullet-env/bin/python day6_demo.py           # 30 s 演示 GIF（~22 s）
```

**预期输出**（关键行）：

```
day1 : nq = 15, nv = 14, nu = 8
       ncon = 4（floor ↔ FL/FR/RL/RR_shin_geom）
day2 : IK→FK 最大误差: 1.11e-16 m
       PD : mean 9.537e-04  max 3.672e-03
       WBC: mean 4.620e-04  max 5.684e-04
day3 : z: mean=0.4193  min=0.4193  max=0.4200
       max|z - 0.42| = 0.0007 m
       4 只脚 floor ↔ shin_geom: 19.62 N
day4 : 基线: peak|x| 0.0560, tilt 0.0176, 恢复 1.524 s
       W_z=100: 0.0150 / 0.0017 / 0.186 s
day5 : x_end = +2.168 m  平均速度 = 0.723 m/s
       tilt_max = 0.073 rad (4.2°)
day6 : x_end = +4.496 m  平均速度 = 0.749 m/s
       GIF 500 帧 @16.7 fps = 30 s   10.4 MB
```

---

## 4. 实测结果

### 4.1 模型（Day 1）

| 检查 | 实测 |
|---|---|
| `nq / nv / nu` | 15 / 14 / 8（`njnt 9, nbody 10, ngeom 10`） |
| 初始接触 | `ncon = 4`，floor ↔ 4 × `*_shin_geom` |
| 四腿对称 | foot site (±0.15, ±0.125, 0.02) 镜像对称 |
| 自由落体（0.55 m，500 步） | trunk `qpos[:3] = [0, 0, 0.4193]`；`min contact.dist = −0.000674`；`ncon = 4` |

### 4.2 单腿（Day 2）

| 控制律 | 脚端误差 mean | max | max\|τ\| |
| :--- | ---: | ---: | ---: |
| 关节空间 PD（Kp=50, Kd=2） | 9.537e-04 m | 3.672e-03 m | 0.57 N·m |
| WBC QP（Kp_ts=100, Kd_ts=20） | 4.620e-04 m | 5.684e-04 m | 0.78 N·m |

- WBC mean 约一半、max 约 1/6.5；PD 的最大误差在轨迹末尾（腿快伸直、J 接近奇异）
- 两版都加了参考前馈（`q̇_ref` / `ẋ_ref`、`ẍ_ref`）

### 4.3 四足站立（Day 3）

- 10 s（5000 步）：z mean `0.4193`，**`max|z − 0.42| = 0.0007 m`**
- `ncon = 4` 全程；4 脚法向力各 **19.62 N**（= 8.0 kg × 9.81 / 4）
- `quat ≈ (1, 0, 0, 0)`；`max|τ| = 0`（直腿站姿，τ=0）
- QP 最后一步 `f_z` 与 MuJoCo 接触力一致（都是 19.62 N）

### 4.4 抗扰（Day 4）

F = 10 N 沿 +x，0.2 s（t = 1.0 → 1.2 s）

| 权重 (W_ang, W_z) | peak\|x\| | peak tilt | z_min | ncon_min | 恢复时间 |
| :--- | ---: | ---: | ---: | ---: | ---: |
| (1, 1) 基线 | 0.0560 m | 0.0176 rad | 0.4100 | 4 | 1.524 s |
| (1, 100) 站高优先 | 0.0150 | 0.0017 | 0.4183 | 4 | **0.186 s** |
| (100, 1) 姿态优先 | 0.0529 | 0.0040 | 0.4107 | 2 | — |
| (100, 100) | 0.0481 | 0.0384 | 0.4116 | 2 | — |

- 基线 `max|τ| = 1.50 N·m`；终态 x = +0.0026 m、z = 0.4188 m
- F = 20 → ncon 掉到 2 还能回来；F = 30 → QP infeasible

### 4.5 trot（Day 5）

T = 0.4 s，A = 0.08，H = 0.05，DUTY = 0.70，Z_HIP = 0.36，Kp = 50，Kd = 2

| 指标 | 初版（A=0.05, DUTY=0.5） | 调参后（A=0.08, DUTY=0.70） |
| :--- | ---: | ---: |
| x_end / 平均速度 | 1.565 m / 0.52 m/s | **2.168 m / 0.72 m/s** |
| tilt_max | 0.201 rad (11.5°) | **0.073 rad (4.2°)** |
| z 范围 | 0.336 ~ 0.368 | 0.350 ~ 0.362（std 0.0022） |
| y 漂移 | 0.153 m | 0.044 m |

- 10 s：x = 7.44 m，y = −0.09 m，tilt 0.12
- 有腾空相：`ncon` 0~4 波动是正常的
- `max|τ| = 20.0`（撞限幅）

### 4.6 演示 GIF（Day 6）

- 6 s 仿真：`x_end = 4.496 m`（0.749 m/s），`tilt_max = 0.119 rad (6.8°)`，`z std 0.0018`，`y = −0.012 m`
- 500 帧 × 60 ms = **30 s**（5× 慢放），400×300，10.4 MB
- 棋盘格地面：`day6_demo.py` 读 XML 时插 `<asset>`（checker texture + material）并换掉 floor 的材质 —— **不改** `quadruped.xml` 本身

---

## 5. 依赖与边界

### 5.1 依赖

- **Python**：`numpy` / `mujoco` / `cvxpy` / `pillow`（+ matplotlib 画尺寸图）
- **环境**：WSL2 + Ubuntu，Python 在 `~/pybullet-env/`
- 无 C++（W10 的 `arm_wbc` 参数写死成两连杆 1 m，四足用不了；四足的 QP 全在 Python）

### 5.2 已知边界（写简历 / 面试时必须主动说）

| 边界 | 说明 |
| :--- | :--- |
| **仿真，不是真机** | 全部来自 MuJoCo；模型参数是手定的 |
| **2 关节/腿（矢状面 pitch）** | 没有 hip roll / yaw → **只能直走**，不能横移、不能转弯 |
| **WBC 站立是「4 脚接触」硬约束** | 脚离地 / 大扰动 → QP infeasible（F=30 N 就挂）；没有接触集切换 |
| **trot 是开环** | 没有平衡反馈 → 会晃（tilt 4.2°）、会侧漂（3 s 4 cm） |
| **还没有 MPC** | 框图里的 MPC 还没实现，`ν̇_des` 是 PD 直接给的 |
| **站姿 τ=0** | 直腿站姿下不需要力矩；WBC 真正出力是扰动下（max 1.5 N·m） |
| **系统辨识 / Sim2Real Gap 未做** | W11 Day 7（12/27）做 |

---

> **这一周的价值**：从手写 MJCF → 带接触力、摩擦锥的 WBC QP → 抗扰 → 开环 trot，
> **完整走通「模型 → QP → 仿真 → 步态」一条链**；每个数字都有出处，每个坑都记下来了。
