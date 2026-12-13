# 项目 A · 两连杆平面臂闭环控制

> **一句话**：给定末端目标点，用数值 IK 反解关节角，再用 PD + 重力前馈把关节送过去。
> 仿真里末端误差 `8.42e-10 m`（0.84 nm）；演示 GIF 跟踪圆周，误差均值 `8.8 mm`。

![项目 A 演示](project_a_demo.gif)

---

## 1. 这是什么

一根两连杆平面臂（两根 1 m 的杆），在 PyBullet 里做**末端闭环控制**。数据流：

```
目标点 (x, y)
    │
    ▼
数值 IK（DLS）   ──→  q_ref, q̇_ref        （关节目标角 / 角速度）
    │
    ▼
PD + 重力前馈    ──→  τ                   （关节力矩）
    │
    ▼
PyBullet 积分    ──→  q, q̇                （实际关节状态）
    │
    ▼
FK              ──→  末端实际位置  ──→  和目标比 → 误差
```

**这条链上每一层都在 `day5_arm_closed_loop.py` 里拆开对比过**（见第 4 节）：
去掉哪一层，误差就会涨到哪一步。

**机械臂模型**（`arm2link.urdf`）：

| 参数 | 值 |
| :--- | :--- |
| 连杆长度 | `L1 = L2 = 1.0 m` |
| 连杆质量 | `M1 = M2 = 1.0 kg` |
| 关节 | 两个转动关节，绕 `+z`，限位 `±π` |
| 重力 | `(0, −9.81, 0)`，即运动平面内的 −y 方向 |

---

## 2. 文件清单

### 🎬 演示（想直接看效果，跑这个）

| 文件 | 作用 |
| :--- | :--- |
| `arm2link.urdf` | 两连杆臂模型。**视觉盒子的 `<origin>` 已正确偏移**（用 `createMultiBody` 画盒子会画在关节原点，两段连杆看起来是断开的） |
| `day6_project_demo.py` | 录制演示 GIF：绿球沿圆周走，机械臂末端跟住 |
| `project_a_demo.gif` | **上面那张动图**，800×600 / 500 帧 / 2.0 MB / 25 s |

### 🔬 实验脚本（每个对应一天的结论）

| 文件 | 产出图 | 回答的问题 |
| :--- | :--- | :--- |
| `day1_R_w.py` | `day1_sat_vs_rw.png` | `R_W` 调大调小，饱和比例怎么变？有没有甜点？ |
| `day1_constraint_binding.py` | `day1_err_vs_omega.png`<br>`day1_sat_vs_omega.png` | 约束什么时候才**真的**顶到？ |
| `day2_velocity_constraint.py` | `day2_soft_constraint_rho.png` | 约束打架（infeasible）怎么办？软约束的 `ρ` 怎么选？ |
| `day4_pictrue.py` | `day4_lambda_tradeoff.png` | DLS 的 `λ` 取多少？收敛率和迭代数怎么权衡？ |
| `day5_arm_closed_loop.py` | `day5_ee_compare_6.png` | 六条控制路径的末端误差各是多少？前馈到底值多少？ |

> `day4_pictrue.py` 是**纯画图脚本**，数据写死在开头（来自 C++ `tests/test_ik_lambda.cpp`
> 的 10 种子 × 100 组扫描），不跑仿真。

### 📓 笔记

| 文件 | 内容 |
| :--- | :--- |
| `技术笔记_MPC从原理到实现.md` | 五节：状态方程 / 代价函数 / 约束 / 滚动优化 / 模型≠plant |
| `技术笔记_RL实现.md` | RL 四阶段全记录（理论 → 算法 → 实现 → 迁移） |
| `day6_RL四要素.md` | 观测 / 动作 / 奖励 / 环境对接，落到本项目的分层架构 |
| `day1_note.md` ~ `day6_note.md` | 每天的当日笔记 |
| `00_W9_计划.md` | 本周计划 |
| `W9_里程碑②验收.md` | 里程碑② 的五条自检记录 |

### 📦 依赖的外部代码

| 在哪 | 什么 |
| :--- | :--- |
| `../arm_control/` | C++ 运动学库：`PID` / `LowPassFilter` / `fk2link` / `jacobian2link` / `ik2link_dls` / `ik2link_lm`。101 条断言，`ctest` 5/5 |
| `../arm_control/README.md` | **IK 的完整量化表在这里**（λ 扫描、DLS vs LM 对照） |

---

## 3. 怎么跑

### 3.1 环境

```bash
# Python 解释器（不是系统自带的 python3！）
~/pybullet-env/bin/python
```

| 包 | 实测版本 |
| :--- | :--- |
| `numpy` | 2.4.6 |
| `pybullet` | 202010061 |
| `cvxpy` | 1.9.3 |
| `matplotlib` | 3.11.2 |
| `pillow` | 12.3.0 |

> ⚠️ **系统的 `/usr/bin/python3` 里没有 pybullet** —— 必须用 venv 里的那个。
> ⚠️ **WSL 下 matplotlib 必须 `matplotlib.use('Agg')`**，否则 `plt.show()` 会卡死。

### 3.2 复现演示 GIF（约 90 秒）

```bash
cd ~/robotics/week09_constraint_ik
~/pybullet-env/bin/python day6_project_demo.py
```

**预期输出**（最后四行逐字对上就说明没问题）：

```
pybullet build time: Jan 29 2025 23:17:20          ← import 时自动打印，正常
正在跑仿真并录制 GIF...
抓取了 500 帧，正在合成 GIF...
✅ 动画已保存至: /home/ly200/robotics/week09_constraint_ik/project_a_demo.gif
末端跟踪误差（2000 步）: 均值 8.836e-03 m   最大 3.059e-02 m   末帧 2.580e-03 m
```

### 3.3 跑其他实验

```bash
~/pybullet-env/bin/python day1_R_w.py                  # R_W 扫描（打印表格 + 存图）
~/pybullet-env/bin/python day1_constraint_binding.py   # 约束绑定
~/pybullet-env/bin/python day2_velocity_constraint.py  # infeasible + 软约束
~/pybullet-env/bin/python day4_pictrue.py              # λ 权衡曲线
~/pybullet-env/bin/python day5_arm_closed_loop.py      # 六条路末端误差对比
```

### 3.4 C++ 库

```bash
cd ~/robotics/arm_control
cmake -S . -B build && cmake --build build -j
cd build && ctest --output-on-failure      # 预期 5/5 全过
```

---

## 4. 实测结果

### 4.1 六条控制路径（`day5_arm_closed_loop.py`）

目标 `(0.5, 0.8)`，初值 `q0 = (0.1, 0.1)`，`dt = 0.005`：

| # | 场景 | 末端误差 |
| :--- | :--- | ---: |
| 1 | 无重力 + 离线 IK | `1.43e-13` |
| 2 | 无重力 + 在线 IK | `8.42e-10` |
| 3 | **有重力 + 离线 IK，无前馈** | **`5.37e-02`** = 53.7 mm |
| 4 | **有重力 + 在线 IK，无前馈** | **`5.37e-02`** = 53.7 mm |
| 5 | **有重力 + 在线 IK + 重力前馈** | **`8.42e-10`** = 0.84 nm |
| 6 | 有重力 + 在线 IK + 积分 | `1.40e-05` |

**这张表能读出三件事**：

1. **前馈是决定性的** —— 第 3 行 → 第 5 行，`53.7 mm → 0.84 nm`，差 `6.4e7` 倍
2. **在线 IK 在本场景没有价值** —— 第 3 行 = 第 4 行。IK 每拍从当前 `q` 起步、收敛到同一个解，在线就等于离线
3. **积分也有效，但差 4 个量级** —— 第 6 行 `1.40e-05`，远不如前馈

### 4.2 演示 GIF

```
总时长 2000 步（10 s），dt = 0.005

前 800 步    末端从 (1.60, 0.98) 余弦缓动到 (0.5, 1.0)
后 1200 步   绕圆心 (0.5, 0.8) 画半径 0.2 的圆

末端跟踪误差    均值 8.836e-03 m    最大 3.059e-02 m    末帧 2.580e-03 m
```

**控制律**：

```
τ = G(q) + 400·(q_ref − q) + 30·(q̇_ref − q̇)
    ↑          ↑                    ↑
 重力前馈   位置反馈            参考速度前馈
```

### 4.3 更多表格

`R_W` 的甜点、约束饱和的阈值、软约束 `ρ` 的"旋钮不起作用区" --
完整数据在 [`技术笔记_MPC从原理到实现.md`](技术笔记_MPC从原理到实现.md) 第 2、3 节，
每一条都能用上面对应的脚本复现。

**DLS 的 λ 表和 LM 对照**在 [`../arm_control/README.md`](../arm_control/README.md)。

---

## 5. 依赖与边界

### 5.1 依赖

- **Python**：`numpy` / `pybullet` / `cvxpy` / `matplotlib` / `pillow`
- **C++**：`../arm_control/`（Eigen）
- **环境**：WSL2 + Ubuntu，Python 在 `~/pybullet-env/`

### 5.2 已知边界（写简历 / 面试时必须主动说）

| 边界 | 说明 |
| :--- | :--- |
| **仿真，不是真机** | 所有数字都来自 PyBullet，没有硬件实验 |
| **模型完美** | 重力补偿用的是精确的 `G(q)`；真机的质量、惯量都有误差 |
| **无外部扰动** | 没有接触、没有摩擦、没有负载变化 |
| **`6.4e7` 倍是理想条件的产物** | 真机上「前馈把 53.7 mm 打到纳米级」不可能复现 |

> **这个项目的价值不在「末端能到纳米级」，在「知道为什么会差 53.7 mm，以及怎么把它补回来」。**
