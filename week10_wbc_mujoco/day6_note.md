今天是本周最后一个干活日

# 目标任务
1. 同一套控制规律，分别在 PyBullet 和 MuJoCo 里跑，对比末端跟踪误差、自由落体 q(t)、接触穿透深度，并解释差异来源

接触穿透深度：在刚体物理引擎里，两个物体碰撞时，为了保证数值稳定，通常不允许严格“零重叠”，而是允许一个极小的重叠量，
重叠的深度就是接触穿透深度

2. 域随机化 Domain Randomization：每次 reset 随机关键物理参数：质量、阻尼、摩擦、控制延迟，
跑 20 组看末端误差的 均值 ± 标准差 ，为 Sim2Real 打基础

# 第一部分 前置：给 MJCF 加 `<actuator>`
`<actuator>` 是 MuJoCo 定义执行器/驱动器的地方，相当于你给关节配的“电机接口”
MuJoCo 的关节本身只维护位置、速度状态，你不能像 PyBullet 那样直接给关节塞力矩。必须先在模型里声明一个 actuator，然后每步把控制量写进 data.ctrl，MuJoCo 会按 actuator 类型把它转换成关节力/力矩。

今天如下：
MJCF:
```xml
<actuator>
  <motor name="motor1" joint="joint1" ctrllimited="true" ctrlrange="-50 50"/>
  <motor name="motor2" joint="joint2" ctrllimited="true" ctrlrange="-50 50"/>
</actuator>
```

`<motor>`：力矩源，输出力矩直接等于 ctrl 值（默认 gear=1）。
`joint="joint1"`：这个执行器作用于关节 1。
`ctrllimited="true"`、`ctrlrange="-50 50"`：限制控制输入在 ±50 N·m，避免数值炸。

MuJoCo 里：
```python
data.ctrl[:] = tau   # 给关节力矩，顺序对应 motor1, motor2
mujoco.mj_step(model, data)
```

# 第二部分 任务一：day6_mujoco_vs_pybullet.py

同一个机器人 两个引擎：
包含共用控制律（IK → q_ref（目标关节角度） → PD + 重力前馈 → tau）和三个对比实验：跟踪、自由落体、接触。

IK 里：`q_ref = ik_dls(target, np.array([0.1, 0.1]))`

PD 控制里：`tau_fb = KP*(q_ref - q) - KD*qd`

今天用离线 IK：
```
离线：  for k in range(N):  q_ref[k] = ik_dls(target[k], 上一拍的 q_ref)
         → 整个数组先算好，再去跑仿真
在线：  每拍：q_ref = ik_dls(target[k], 当前 q)   ← q 是引擎的状态
```

（今天目标只有一个点，所以离线就是**算一次**：`q_ref = ik_dls(target, [0.1,0.1])`）

## 2.1 实测结果

### ① 跟踪误差（目标 (0.5, 0.8)，1500 步）

| 引擎 | mean | max |
| :--- | ---: | ---: |
| MuJoCo | `1.9107e-06` | `1.3578e-04` |
| PyBullet | `1.4061e-06` | `1.2402e-04` |

**同一套控制律、同一个模型 → 两个引擎几乎完全一样（1e-6 量级）。**

### ② 自由落体 q(t)（同初值 (0.5, 0.7)，不加力矩）

| step | MuJoCo | PyBullet | \|Δq\| |
| ---: | :--- | :--- | ---: |
| 100 | [-0.8497094, 1.72684033] | [-0.8497094, 1.72684033] | 0 |
| 500 | [0.0564386, -0.32695554] | [0.07409282, -0.46453952] | `1.38e-01` |
| 999 | [0.09668844, -0.77708308] | [-0.01535808, -0.5363611] | `2.41e-01` |

**差别的生长过程：**

```
step   0 ~ 150 : 0 → 1.22e-15     （机器精度，完全一致）
step 200       : 3.89e-15
step 300       : 1.84e-02
step 500       : 1.38e-01
step 999       : 2.41e-01（全程最大 1.60 在 step 959 —— 两条轨道已经错开，不收敛）
```

### ③ 接触穿透深度（球 r=0.05 落到 box 顶面 y=−0.4，drop from y=0.5）

| 引擎 | 最大穿透 |
| :--- | ---: |
| MuJoCo | `1.9697e-02 m` |
| PyBullet | `6.2822e-03 m` |

## 2.2 差异解释

**① 前 200 步完全一致（~1e-15）→ 两个引擎的模型是一致的**（把惯量也对齐之后）。
**200 步之后指数放大 → 双摆是混沌的** —— 积分器不一样（MuJoCo 默认 Euler，PyBullet 自己一套），
差 1e-15 的浮点噪声被指数放大成 0.24 rad。**不是模型不一致，是混沌。**

**② 接触穿透差 3 倍** —— 两个引擎的接触求解器不同（MuJoCo 软约束 `solref/solimp`，PyBullet 自己一套）。**这个是引擎本身的不同，改不了，只能记下来。**

## 2.3 修过的 6 个坑（不修的话测出来全是错的）

| # | 坑 | 现象 | 改法 |
|---:|---|---|---|
| 1 | **`q_ref` 没 wrap** | `ik_dls` 解出 `(-12.63, 27.29)` 的 2π 等价解，超出关节限位 ±π → 误差 1.0 卡死 | 加 `wrap(q) = (q+π)%(2π) − π` → `(-0.0674, 2.1592)` |
| 2 | **MuJoCo 父子接触没过滤** | `base_geom↔link1_geom` 4 个接触点，穿透 0.06 → `qfrc_constraint=[5.59,0]` → `qacc=[-5.90,7.33]`（解析 `[-12.15,20.75]`） | XML 加 `<contact><exclude body1="base_link" body2="link1"/>`（+link1–link2） |
| 3 | **PyBullet 默认重算惯量** | 用碰撞盒的 `0.083633`，MuJoCo 用 URDF 的 `0.084` | `loadURDF(..., flags=p.URDF_USE_INERTIA_FROM_FILE)` |
| 4 | **MuJoCo 的 `plane` 法线是 +z** | gravity 沿 −y → 球直接穿过去，穿透 29.5 m | 改成和 PyBullet 一样的 box：`<geom type="box" size="2 0.1 2" pos="0 -0.5 0"/>` |
| 5 | **穿透阈值写错** | box 半厚 0.1 → 顶面 −0.4，球半径 0.05 → 接触时球心 −0.35（写的 −0.45） | 两处 `-0.45` → `-0.35` |
| 6 | **`pb.close()` 报错** | 实验 3 的 `p.connect/p.disconnect` 把主连接断了 | 把 `pb.close()` 挪到实验 3 之前 |

# 第三部分 任务二：在 MuJoCo 上做域随机化

`day6_domain_rand.py`

有策略地随机化你最担心的参数，不是随机化一切。

| 参数 | 为什么随机它 | 范围（先粗后细） |
| :--- | :--- | :--- |
| 关节阻尼 | 最容易和真机差 | 0~0.5 N·m·s/rad（名义 0） |
| 连杆质量 | 建模误差最大 | ±20% |
| 摩擦系数 | 真机难标定 | ±30% |
| 控制延迟 | 真机一定有 | 1~3 拍 |

写 `randomize(env_params)`，每次 reset 随机一遍，跑 20 组，
看末端误差的分布（均值 + 标准差）—— 标准差可以看出一组数据有多散

## 3.1 实测结果（20 组）

```
mean = 3.8956e-03   20个误差的平均值
std  = 2.2484e-03   20个误差的标准差
min  = 6.0492e-04   20个误差中最小值  和target比较的
max  = 8.4236e-03   20个误差中最大值
```

**只看均值 `3.9e-3` 不够 —— `std 2.2e-3` 说明同一套参数下差了一个量级（min 6e-4 ~ max 8.4e-3）。**
**这就是域随机化要暴露的东西：同一套控制器在不同参数下表现不一样。**

## 3.2 今天随机化的方式

```python
model.body_mass[i]      = 1.0 * U(0.8, 1.2)  # 连杆质量 ±20%（从名义 1.0 重投，不是在上次基础上累乘）
model.dof_damping[j]    = U(0.0, 0.5)     # 关节阻尼
model.geom_friction[i,0]*= U(0.7, 1.3)    # 摩擦 ±30%
delay = randint(1, 3)                     # 控制延迟 1~3 拍（deque 缓冲）
```

## 3.3 修过的 3 个坑

| # | 坑 | 改法 |
|---:|---|---|
| 7 | 同一个 `q_ref` wrap 问题 → mean 0.90 | 加 `wrap()` → mean 3.9e-3 |
| 8 | `range(1, nbody)` 把 index 1 = **base_link（mass 5）** 也随机了 | `range(2, nbody)` |
| 9 | **deque 延迟少 1 拍**：`maxlen=delay` + 初值 delay 个 0 → 实际只延 `delay−1` 步（delay=1 时没延） | `maxlen=delay+1` |

# 第四部分 总结
1.两个引擎的公平对比（同一控制律：IK → PD + 重力前馈 → τ）
跟踪误差：同目标 (0.5, 0.8)，比末端平均/最大误差。

自由落体：零力矩，从同初始角 (0.5, 0.7) 下落，比 q(t) 曲线最大差。

接触穿透：同尺寸 box 地面 + 球，量最大穿透深度。

差异归因（可解释）：

惯量来源不同：PyBullet 默认用碰撞盒重算 izz≈0.083633，MuJoCo 用显式 <inertial> 的 0.084；PyBullet 加 URDF_USE_INERTIA_FROM_FILE 对齐。
默认阻尼不同：PyBullet 默认带阻尼，MuJoCo 默认 0；PyBullet 显式关 linearDamping=0/angularDamping=0 对齐。
接触/求解器/积分器不同：导致接触穿透深度、反弹、自由落体轨迹有系统差异。

2.MuJoCo 执行器与关键 API
MJCF 必须在 <actuator> 里写 <motor joint="joint1"/>，否则 model.nu=0，data.ctrl 为空，无法给力矩。

力矩直接是关节广义力，不需要 3D 施力点；只有外力/接触力才需作用点。

model.nu：执行器个数；data.ctrl：每个执行器的控制输入。

nbody：刚体数（含 world）；nv：广义速度/自由度数；ngeom：几何体数。

3.域随机化（Sim2Real 第一课）
只随机最担心的参数：

连杆质量 ±20%；
关节阻尼（0~0.5）；
摩擦系数 ±30%；
控制延迟 1~3 拍（用 deque 队列实现）。

控制器仍用名义模型，测试模型偏差下的鲁棒性。

每次 trial 前 mj_resetData；IK 解要 wrap 到 (−π,π]，否则会解出 +2π 等价角超出关节限位。

跑 20 组统计：均值 ± 标准差（标准差衡量对随机参数的敏感度/稳定性，而不只是平均误差）。

4.关键坑点
MUJOCO_GL=egl 必须在 import mujoco 前设置。

PyBullet 的默认阻尼和默认惯量必须显式对齐，否则对比结论错误。

控制延迟队列长度要 delay+1，否则实际延迟少一拍。

接触穿透阈值：地面顶面 y=-0.4，球半径 0.05，球心理想接触 y=-0.35；pen = max(0, -0.35 - y)