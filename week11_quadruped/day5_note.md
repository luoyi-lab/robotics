今天做开环trot步态   开环就是没有反馈修正 完全按预设时间表执行
trot步态 是对角小跑：对角两条腿同相：FL + RR 同时支撑/摆动；FR + RL 同时支撑/摆动。

# 第一部分 步态与轨迹怎么设
1.相位
周期：T=0.4s
半步长 A=0.08m   抬脚高 H=0.05m   占空比 DUTY=0.70（支撑相占 70%）
机身高度先压低到 Z_HIP = 0.36
腿总长L1+L2=0.4m
z=0.36，脚贴地时竖直距离 0.34，留出 ±0.08 水平迈步余量

每条腿的相位： p = (t/T + φ) mod 1，φ(FL)=φ(RR)=0，φ(FR)=φ(RL)=0.5
即 对角两条腿同相（FL+RR 一组，FR+RL 一组）

2.单腿脚端轨迹
按 DUTY 分两段（DUTY=0.5 是严格交替；0.7 → 每周期有 20% 时间四条腿同时着地，稳）：
支撑相 p ∈ [0, DUTY)： dx = A·(1 − 2s)，        z = 0.02                 s = p/DUTY
                     （脚相对髋：+A → −A，贴地后扫 → 把身体往前推）
摆动相 p ∈ [DUTY, 1)： dx = −A + 2A·s，          z = 0.02 + H·sin(πs)     s = (p−DUTY)/(1−DUTY)
                     （抬起来、−A → +A 迈回前面）
脚目标：x = x_hip + dx（前腿 x_hip = +0.15，后腿 −0.15），z 如上

3.闭式IK
Day 2 那个闭式（L=0.2）：β=atan2(dx,dz)，q2=arccos((r²−2L²)/(2L²))，q1=−β−q2/2 即反解出q1 q2

离线生成：
q_ref：形状 (NSTEPS, 8)，顺序 FL_hip, FL_knee, FR_hip, FR_knee, RL_hip, RL_knee, RR_hip, RR_knee
qd_ref = np.gradient(q_ref, DT, axis=0)

# 第二部分 开环PD控制
τ = Kp(q_ref − q) + Kd(q̇_ref − q̇) + h        h = data.qfrc_bias[6:14]（8 个关节的 C·q̇+g）
Kp = 50, Kd = 2，最后 clip 到 ±20

初始状态：qpos[:3] = [0, 0, 0.36]、qpos[3:7] = [1,0,0,0]、qpos[7:] = q_ref[0]、qvel = 0

# 第三部分 完整代码 day5_trot.py

跑：`cd ~/robotics/week11_quadruped && ~/pybullet-env/bin/python day5_trot.py`（约 10 s）

结构：

| 块 | 干什么 |
| :--- | :--- |
| `foot_target(p)` | 相位 p → 脚相对髋的 (dx, z)：`p < DUTY` 支撑相（+A→−A，z=0.02）；否则摆动相（−A→+A，抬 H·sin πs） |
| `ik_sagittal(dx, z)` | 闭式 IK（Day 2 同款，L=0.2，取 q2>0） |
| `build_qref()` | 离线算 `q_ref[1500, 8]`：4 条腿各自相位 → foot_target → IK；顺序 FL_hip, FL_knee, FR_…, RL_…, RR_… |
| `main()` | 初态 (0,0,0.36) + `q_ref[0]` → 每步 PD → 记录/打印 → 每 5 步 Renderer 出一帧（相机 lookat 跟 trunk）→ 存 GIF → assert |

- `q̇_ref = np.gradient(q_ref, DT, axis=0)`
- `τ = 50(q_ref − q) + 2(q̇_ref − q̇) + data.qfrc_bias[6:14]`，clip ±20
- 相机：`cam.lookat[:] = [data.qpos[0], data.qpos[1], 0.30]`（每帧更新跟着走）、distance 1.15、azimuth 135、elevation −18
- GIF：`day5_trot.gif`，300 帧 @25 fps = 12 s（3 s 仿真 → 4× 慢放），左上角 t / x / z / ncon

实测输出（3 s）：

```
=== W11 Day 5 · 开环 trot ===
T = 0.4s, A = 0.08, H = 0.05, DUTY = 0.7, Z_HIP = 0.36, Kp = 50.0, Kd = 2.0
跑 3.0s = 1500 步

k=   0  t=0.00s  x=+0.000 m  z=0.360  ncon=0
k= 250  t=0.50s  x=+0.298 m  z=0.354  ncon=2
k= 500  t=1.00s  x=+0.687 m  z=0.353  ncon=4
k= 750  t=1.50s  x=+1.058 m  z=0.352  ncon=2
k=1000  t=2.00s  x=+1.419 m  z=0.353  ncon=3
k=1250  t=2.50s  x=+1.780 m  z=0.354  ncon=1

=== 结果（3 s）===
x_end = +2.168 m   平均速度 = 0.723 m/s
y_end = +0.044 m  （横向漂移，开环没有横向修正）
z: mean=0.354  min=0.350  max=0.362  std=0.0022
tilt_max = 0.073 rad  (4.2°)
ncon: 0 ~ 4  （trot 有腾空相，正常）
max|tau| = 20.0 N·m

GIF: .../day5_trot.gif
   300 帧 @ 25 fps = 12.0 s 动画（3.0 s 仿真 → 4× 慢放）

✅ 开环 trot：机器人往前走了
```

### 调参：为什么从 A=0.05 / DUTY=0.5 改到 A=0.08 / DUTY=0.70

原来那版「步履蹒跚」：**DUTY=0.5 是严格交替** —— 任意时刻只有对角两条腿着地 → 左右晃（tilt 0.20 rad = 11.5°），步子也小（每周期 4A = 0.20 m → 0.52 m/s）。

| 参数 | 原来 | 现在 |
| :--- | ---: | ---: |
| A（半步长） | 0.05 | **0.08** |
| DUTY（占空比） | 0.5 | **0.70**（每周期 20% 时间四脚同时着地） |
| x_end / 平均速度 | 1.565 m / 0.52 m/s | **2.168 m / 0.72 m/s** |
| tilt_max | 0.201 rad (11.5°) | **0.073 rad (4.2°)** |
| z 范围 | 0.336 ~ 0.368 | **0.350 ~ 0.362**（std 0.0022） |
| y 漂移 | 0.153 m | **0.044 m** |

试过不行的（记一下）：

- 只放大 A、DUTY 仍 0.5（A=0.08）：tilt 1.5 rad → **翻**
- A=0.10 + DUTY 0.65 / 0.70：10 s 侧漂 −2.18 m / tilt 0.51 → 不稳
- A=0.08 + DUTY 0.70：10 s 也稳（x = 7.44 m，y = −0.09 m，tilt 0.12）

# 第四部分 总结

- **开环 trot**：对角同相（FL+RR / FR+RL 差半周期），脚端轨迹（支撑相贴地后扫、摆动相抬起前迈）→ IK → `q_ref`，用关节 PD 跟（Kp=50, Kd=2 + `qfrc_bias` 前馈）
- **步态参数**：T = 0.4 s、A = 0.08、H = 0.05、DUTY = 0.70、Z_HIP = 0.36（压低：0.42 腿全伸迈不开）
- **实测（3 s）**：x_end 2.168 m（0.72 m/s）、y 漂 0.044 m、z 0.350~0.362（std 0.0022）、tilt_max 0.073 rad（4.2°）、ncon 0~4、max|τ| 20.0（撞限幅）
- **关键坑 / 发现**：
  - DUTY 0.5 严格交替 → 只有两条腿着地 → 晃（tilt 11.5°）；**DUTY 0.7 有重叠相** → tilt 4.2°、速度还更快
  - 只把步长拉大（DUTY 仍 0.5）会翻
  - 开环没有横向修正 → 会侧漂（现在 3 s 只漂 4 cm；10 s 也稳，x = 7.44 m）
  - ncon 0~4 波动 = 腾空相，正常
  - 初态要压到 0.36 并用 `q_ref[0]`（从 q=0 直腿开始会抻）
- **产出**：`day5_trot.py`、`day5_trot.gif`
- **下一步**：W11 Day 6 · 12/26 周六 · 演示视频 + 项目 B 展示物

