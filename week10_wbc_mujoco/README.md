# W10 · 全身控制（WBC）：从操作空间动力学到 C++ QP 求解器

> **一句话**：把 WBC 从公式写成能跑的代码 —— 操作空间惯量 `Λ`、力映射 `τ = JᵀF`、零空间投影 → 带力矩约束的 WBC QP → C++（OSQP 1.0）+ pybind11 → 换 MuJoCo 跟 PyBullet 对一遍 + 域随机化 20 组。
> 全部实验共用同一根两连杆平面臂（和 W9 的 `arm2link.urdf` 是同一个模型）。

![MuJoCo 渲染](day5_mujoco_render.png)

---

## 1. 这是什么

这一周不是单个 demo，是**一条链**：从「末端要什么加速度」一路推到「关节电机出多少力矩」，再把它装进 C++ 求解器、放进 MuJoCo、最后在随机化的参数下测一遍。

```
  W10 Day 1        操作空间惯量
                   Λ(q) = (J M⁻¹ Jᵀ)⁻¹
                          │
  W10 Day 2        力的映射  τ = JᵀF        （虚功原理）
                   零空间    N = I − J⁺J    q̇ = J⁺ẋ_des + N q̇_second
                          │
                          ▼
  W10 Day 3        WBC QP
                   min  ‖ J M⁻¹(τ − h) + J̇q̇ − a_des ‖² + ε‖τ‖²
                   s.t.  τ_min ≤ τ ≤ τ_max          （h = C q̇ + g）
                          │
                          ▼
  W10 Day 4        C++ + OSQP 1.0 + pybind11
                   arm::wbc_solve(q, qd, a_des, tau_max, eps) → (τ, ok)
                   Python 侧：arm_wbc.wbc_solve
                          │
                          ▼
  W10 Day 5        MuJoCo 4.2：手写 MJCF（day5_arm2link.xml），FK 对账，EGL 渲染
                          │
                          ▼
  W10 Day 6        同一控制律在 MuJoCo / PyBullet 里并排跑（跟踪 / 自由落体 / 接触穿透）
                   + 域随机化：质量、阻尼、摩擦、控制延迟，20 组
```

**机械臂模型**（`../week09_constraint_ik/arm2link.urdf` ↔ `day5_arm2link.xml`，同一套参数）：

| 参数 | 值 |
| :--- | :--- |
| 连杆长度 | `L1 = L2 = 1.0 m` |
| 质量 | `m1 = m2 = 1.0 kg`，质心在 `L/2` |
| 转动惯量 | `I1 = I2 = 0.084 kg·m²`（MuJoCo）；PyBullet 默认从碰撞盒重算成 `0.083633`，对账时用的是引擎实际值 |
| 关节 | 两个 hinge，绕 `+z`，限位 `±π` |
| 重力 | `(0, −9.81, 0)`（平面是 x–y） |
| 时间步 | `0.005 s` |

---

## 2. 文件清单

### 🔬 实验脚本（每个对应一天的结论）

| 文件 | 回答的问题 / 产出 |
| :--- | :--- |
| `day1_task_space.py` | `M(q)` 解析式 vs PyBullet `calculateMassMatrix` 对账；`Λ` 随 `q2` 扫描（什么时候爆） |
| `day2_nullspace.py` | `τ = JᵀF` 静平衡验证（PyBullet）；三连杆零空间三种写法 A/B/C 对比 |
| `day2_osqp_min.cpp` | OSQP 最小 QP 验证（`min ½‖x−3‖²`, `x≥1` → 3；`x≤2` → 2） |
| `day3_wbc_qp.py` | WBC QP（cvxpy）：A 静态 vs 解析解、B 收紧 `τ_max`、C 动态闭环 |
| `day5_test_render.py` | EGL 离屏渲染冒烟（`shape (480, 640, 3)`，图存 `/tmp/mj_test.png`） |
| `day5_mujoco_intro.py` | MuJoCo FK 对账（`site_xpos`）、渲染 → `day5_mujoco_render.png`、自由落体 1000 步 |
| `day6_mujoco_vs_pybullet.py` | 两引擎并排：① 跟踪误差 ② 自由落体 q(t) ③ 接触穿透深度 |
| `day6_domain_rand.py` | 域随机化 20 组：`mean / std / min / max` |

### 📓 模型与笔记

| 文件 | 内容 |
| :--- | :--- |
| `day5_arm2link.xml` | 手写 MJCF（含 `<site name="ee">`、`<contact><exclude>`、`<actuator>`） |
| `day5_render_test.png` / `day5_mujoco_render.png` | 渲染冒烟图 / 机械臂渲染图（480×640） |
| `day1_note.md` ~ `day6_note.md` | 每天的当日笔记（推导 + 实测 + 坑） |
| `00_W10_计划.md` | 本周计划 |

### 📦 依赖的外部代码

| 在哪 | 什么 |
| :--- | :--- |
| `../arm_control/` | C++ 控制库。本周新增：`include/arm/wbc.hpp`、`src/wbc.cpp`（`mass_matrix2link` / `gravity2link` / `coriolis2link` / `jdot_qd2link` / `wbc_solve`）、`tests/test_wbc.cpp`（23 条断言）、`python_bindings.cpp`（`arm_wbc.wbc_solve`）。**ctest 6/6，全库 124 条断言** |
| `../week09_constraint_ik/arm2link.urdf` | 两连杆 URDF（PyBullet 侧用的模型） |
| `~/.local/` | OSQP 1.0.0（源码编译，`include/osqp` + `lib/libosqp.so`） |

---

## 3. 怎么跑

### 3.1 环境

```bash
~/pybullet-env/bin/python      # 不是系统自带的 python3
```

| 包 | 实测版本 |
| :--- | :--- |
| `numpy` | 2.4.6 |
| `pybullet` | 3.2.7 |
| `cvxpy` | 1.9.3 |
| `mujoco` | 4.2.0 |
| `matplotlib` | 3.11.2 |
| `pillow` | 12.3.0 |
| `pybind11` | 3.1.0 |
| OSQP（C++） | 1.0.0（`~/.local`） |

> ⚠️ `MUJOCO_GL=egl` 必须在 `import mujoco` 之前设（脚本里已写）。
> ⚠️ WSL 下 matplotlib 用 `Agg`。

### 3.2 每日脚本（一条一条跑）

```bash
cd ~/robotics/week10_wbc_mujoco
~/pybullet-env/bin/python day1_task_space.py
~/pybullet-env/bin/python day2_nullspace.py
~/pybullet-env/bin/python day3_wbc_qp.py
~/pybullet-env/bin/python day5_test_render.py
~/pybullet-env/bin/python day5_mujoco_intro.py
~/pybullet-env/bin/python day6_mujoco_vs_pybullet.py
~/pybullet-env/bin/python day6_domain_rand.py
```

**预期输出**（关键行）：

```
day1 : Part1 最大误差: 8.882e-16
       q2=0.0010  λ_max=667267.5970   cond=2.284e+06
       q2=1.6033  λ_max=1.3344        cond=4.000e+00
       q2=3.1416  λ_max=1.07e16       cond=2.459e+16
day2 : tau = J^T F = [-6.71427451, -3.52083277]
       只加外力 F，不加力矩: 漂移 = 1.053e+00
       外力 F + 关节力矩 tau = J^T F: 漂移 = 0.000e+00
       max |J·N| = 2.48e-16
day3 : eps=0.0e+00: tau=[13.70586127  1.38548315], max diff=3.553e-15
       tau_max= 50: tau=[13.706, 1.385]  ...  tau_max=  2: tau=[2.000, -0.453]
       tau_max=50.0: 最终末端误差=0.0000 ...  tau_max= 2.0: 最终末端误差=1.9776
day5 : 最大 FK 误差: 2.29e-16 (要求 < 1e-6)
       1000 步后 qpos: [ 0.10263044 -0.77086273]
       1000 步后 qvel: [ 1.18839981  1.24406831]
day6 : MuJoCo  : mean=1.9107e-06, max=1.3578e-04
       PyBullet: mean=1.4061e-06, max=1.2402e-04
       MuJoCo  最大穿透: 1.9697e-02 m
       PyBullet 最大穿透: 6.2822e-03 m
       mean = 3.8956e-03  std = 2.2484e-03  min = 6.0492e-04  max = 8.4236e-03
```

### 3.3 OSQP 最小 QP（C++，单文件）

```bash
cd ~/robotics/week10_wbc_mujoco
g++ -std=c++17 day2_osqp_min.cpp \
    -I ~/.local/include/osqp \
    -L ~/.local/lib -losqp -Wl,-rpath,$HOME/.local/lib -lm \
    -o day2_osqp_min
./day2_osqp_min
```

预期（最后两行）：

```
  情况1 (x>=1) 期望 3, 实际 3.000000  ->  PASS
  情况2 (x<=2) 期望 2, 实际 2.000013  ->  PASS
```

### 3.4 C++ 库 + pybind11

```bash
cd ~/robotics/arm_control
cmake -S . -B build && cmake --build build -j
cd build && ctest --output-on-failure          # 预期 6/6（pid / lowpass / kinematics / ik / ik_lambda / wbc）
~/pybullet-env/bin/python -c "
import arm_wbc, numpy as np
t, ok = arm_wbc.wbc_solve(np.array([0.5,0.7]), np.array([0.,0.]), np.array([1.0,-0.5]))
print(ok, t)"
# True [13.70586074  1.38548307]
```

---

## 4. 实测结果

### 4.1 操作空间动力学（Day 1）

- `M(q)` 解析 vs PyBullet：**`8.882e-16`**
- 恒等式 `(J M⁻¹ Jᵀ)⁻¹ = J⁻ᵀ M J⁻¹`：`2.220e-16`
- `Λ` 最大不对称度 `7.105e-15`；最小特征值 `0.292316`（正定）

| q2 | cond(Λ) | λ_min | λ_max |
|---:|---:|---:|---:|
| 0.0010 | 2.284e+06 | 0.2922 | 667267.5970 |
| 1.6033 | 4.000 | 0.3336 | 1.3344 |
| 3.1416 | 2.459e+16 | 0.7500 | 1.07e+16 |

伸直（`q2→0`）和折返（`q2→π`）时 `det J = L1·L2·sin q2 → 0`，`Λ` 爆掉。

### 4.2 `τ = JᵀF` 与零空间（Day 2）

`F = [3, −2] N`，`q = (0.5, 0.7)`，`τ = JᵀF = [−6.714, −3.521] N·m`：

| 情况 | 漂移 |
| :--- | ---: |
| 只加外力 `F`，不加力矩 | `1.053` |
| 外力 `F` + 关节力矩 `τ = JᵀF` | `0.000` |

三连杆零空间（`max|J·N| = 2.48e-16`）：

| 写法 | 末端误差 | ‖q − q_comfort‖ |
| :--- | ---: | ---: |
| A 只主任务 `J⁺ẋ` | 2.49e-09 | 2.02 |
| B 加权相加 `J⁺ẋ + q̇_second` | 4.83e-01 | 1.00 |
| C 零空间投影 `J⁺ẋ + N q̇_second` | 2.49e-09 | 1.48 |

### 4.3 WBC QP（Day 3，cvxpy）

**Part A · 静态 QP vs 解析解** `τ = JᵀΛa_des + g`（`q = (0.5, 0.7)`，`a_des = (1, −0.5)`）：

| eps | QP 解 vs 解析解 max diff |
|---:|---:|
| 1e-8 | 5.294e-07 |
| 1e-10 | 5.294e-09 |
| 0 | 3.553e-15 |

差 ∝ eps（`eps` 是正则项 `ε‖τ‖²` 的权重）。

**Part B · 收紧 τ_max**：

| τ_max | τ = [τ1, τ2] |
|---:|---|
| 50 | [13.706, 1.385] |
| 10 | [10.000, 0.803] |
| 5 | [5.000, 0.018] |
| 2 | [2.000, −0.453] |

**Part C · 动态闭环**（`Kp = 25, Kd = 10, dt = 0.005, 2000 步`，target `(0.8, 0.6)`）：

| τ_max | 最终末端误差 |
|---:|---:|
| 50 | 1.4e-9 |
| 10 | 0.4276 |
| 5 | 0.7927 |
| 2 | 1.9776 |

### 4.4 C++ OSQP 求解器（Day 4）

- `ctest`：**6/6 passed**（新增 `test_wbc`，23 条断言；全库 124 条）
- C++ 解 vs cvxpy 解：**< 1e-6**
- `arm_wbc.wbc_solve(q=[0.5,0.7], qd=0, a_des=[1,−0.5])` → `ok=True`, `tau=[13.70586074, 1.38548307]`

### 4.5 MuJoCo（Day 5）

- FK 对账（`site_xpos` vs 解析 FK，5 组）：**max `2.29e-16`**
- 自由落体 1000 步（`q0 = (0.5, 0.7)`，`dt = 0.005` → 5 s）：`qpos = [0.1026, −0.7709]`，`qvel = [1.188, 1.244]`，`isfinite = True`

> ⚠️ 这组自由落体数字要在加了 `<contact><exclude>` 之后才是干净的（`ncon = 0`）。
> Day 5 当天记的是 `[-0.2337, −1.1549]` —— 那时 base 和 link1 之间还有 4 个接触点（`ncon = 4`），接触力把轨迹带偏了。

### 4.6 MuJoCo vs PyBullet（Day 6）

同一套控制律（离线 IK → `q_ref` → PD + 重力前馈 → τ；`Kp = 200, Kd = 20`），同一模型：

| 实验 | MuJoCo | PyBullet | 差 |
| :--- | ---: | ---: | ---: |
| ① 跟踪误差 mean（`target = (0.5, 0.8)`，1500 步） | 1.9107e-06 | 1.4061e-06 | — |
| ① 跟踪误差 max | 1.3578e-04 | 1.2402e-04 | — |
| ② 自由落体 `q(999)` | `[0.0967, −0.7771]` | `[−0.0154, −0.5364]` | Δq 最大分量差 `2.41e-01` |
| ③ 接触最大穿透 | 1.9697e-02 m | 6.2822e-03 m | 3.1 倍 |

- 自由落体差异生长：step 0~150 差 `0 → 1.22e-15`（机器精度），step 300 `1.84e-02`，step 500 `1.38e-01`，step 999 `2.41e-01`；全程最大 `1.5974` @ step 959
- 解释：前 200 步对到 `1e-15` → **模型对齐了**（`URDF_USE_INERTIA_FROM_FILE` 对惯量、显式关阻尼）；之后指数放大是**积分器不同 + 双摆混沌**；接触穿透差 3 倍是**两个引擎的接触求解器不同**

### 4.7 域随机化 20 组（Day 6）

每次 reset 随机：质量 ±20%、阻尼 `U(0, 0.5)` N·m·s/rad、摩擦 ±30%、控制延迟 1~3 拍；控制器仍用名义参数。

```
mean = 3.8956e-03
std  = 2.2484e-03
min  = 6.0492e-04
max  = 8.4236e-03
```

`std` 和 `mean` 同一个量级 —— 同一套控制器在不同参数下差一个量级。

---

## 5. 依赖与边界

### 5.1 依赖

- **Python**：`numpy` / `pybullet` / `cvxpy` / `mujoco` / `matplotlib` / `pillow`
- **C++**：`../arm_control/`（Eigen3、OSQP 1.0、pybind11 3.1）
- **环境**：WSL2 + Ubuntu，Python 在 `~/pybullet-env/`；OSQP 装在 `~/.local/`

### 5.2 已知边界（写简历 / 面试时必须主动说）

| 边界 | 说明 |
| :--- | :--- |
| **仿真，不是真机** | 所有数字来自 PyBullet / MuJoCo，没有硬件实验 |
| **两连杆平面臂** | 不是六轴、不是四足；`τ = JᵀF` / 零空间 / QP 的形式可迁移，但工程量差得远 |
| **模型完美** | 域随机化只覆盖 4 个参数；无外部扰动 / 接触 / 负载变化 |
| **域随机化只跑了 20 组** | `std` 与 `mean` 同量级，本身就说明「控制器还不够鲁棒」 |
| **约束只有力矩上下限**（`τ_min ≤ τ ≤ τ_max`） | 没加关节限位 / 摩擦锥（四足会加） |

> **这一周的价值：把「末端要什么加速度」推到「电机出多大力」这条路走通了 ——
> C++ 求解器的解和 cvxpy 对得上（`< 1e-6`），MuJoCo 和 PyBullet 的差异也都有解释。**