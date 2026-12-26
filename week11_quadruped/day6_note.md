今天做演示视频+项目B展示物 

# 三件事：
1.录一个30s的演示gif：quadruped_demo.gif（脚本 day6_demo.py）
2.写 week11_quadruped/README.md
3.在 README 开头加三句话项目说明

# 30s gif
要求回顾
素材用 Day 5 的 trot（当前最出彩结果）。

参数保持 Day 5：T=0.4, A=0.08, H=0.05, DUTY=0.70, Z_HIP=0.36, Kp=50, Kd=2。

仿真 6~7.5 s，能走 4~5 m。

每 5 步抓一帧：600 帧 @ 20fps = 30 s，或 750 帧 @ 25fps = 30 s。

相机跟着 trunk：cam.lookat[:] = [data.qpos[0], data.qpos[1], 0.30]；distance=1.15, azimuth=135, elevation=-18。

左上角文字：t = ... s x = ... m。

存 quadruped_demo.gif，optimize=True；文件 >10 MB 就降分辨率或帧率。

# 第二部分 week11_quadruped/README.md

✅ 已写（238 行），照 W9/W10 五节：

1. **这是什么** —— 一句话 + 三句话 + D1–D6 链路摘要 + 控制架构框图（MPC 20~100 Hz → a_des → WBC 500~1000 Hz → τ → MuJoCo → q, q̇ 反馈；MPC 那格空着）+ 模型参数表
2. **文件清单** —— 按天（D1~D6）+ 图片/动图 + 外部依赖
3. **怎么跑** —— 环境版本 + 7 条命令（带耗时）+ 关键预期输出
4. **实测结果** —— 4.1 模型 / 4.2 单腿 / 4.3 站立 / 4.4 抗扰 / 4.5 trot / 4.6 演示 GIF
5. **依赖与边界** —— 7 条（仿真 / 2 关节只能直走 / 4 脚硬约束 / 开环无反馈 / 没 MPC / 站姿 τ=0 / 系统辨识未做）

**开头三句话（项目 B 展示物）**：

1. 手写了一个 8 自由度的四足 MJCF 模型（MuJoCo）：trunk freejoint + 4 条 2 关节腿。
2. 全身控制 WBC 用带接触力 / 摩擦锥的 QP 稳住站姿：10 s 高度误差 0.7 mm，被 10 N 推一下 1.5 s 恢复。
3. 开环 trot 步态能往前走：0.72 m/s（3 s 走 2.17 m）。

# 第三部分 day6_demo.py

跑：`cd ~/robotics/week11_quadruped && ~/pybullet-env/bin/python day6_demo.py`（~22 s）

做了什么：

- 复用 `day5_trot` 的 `foot_target / ik_sagittal` + 参数（T=0.4, A=0.08, H=0.05, DUTY=0.70, Z_HIP=0.36, Kp=50, Kd=2）
- `build_qref(3000)`：6 s 的 q_ref，`qd_ref = np.gradient(q_ref, DT, axis=0)`
- **换棋盘格地面**（只改读进来的 XML 字符串，**不动 `quadruped.xml`**）：
  - 在 `<worldbody>` 前插 `<asset>`：`<texture builtin="checker" rgb1="0.85…" rgb2="0.55…" width=512 height=512>` + `<material name="floor_mat" texture="floor_tex" texrepeat="4 4" texuniform="true" reflectance="0.1"/>`
  - floor 那行的 `rgba="0.7 0.7 0.7 1"` 换成 `material="floor_mat"`
  - → 灰白棋盘 + 一点倒影 → 明显看出是在地面上往前走
- PD 同 day5：`τ = 50(q_ref−q) + 2(q̇_ref−q̇) + qfrc_bias[6:14]`，clip ±20
- 相机跟着 trunk：`cam.lookat[:] = [qpos[0], qpos[1], 0.30]`（distance 1.15, azimuth 135, elevation −18）
- 每 6 步一帧 → 500 帧 × 60 ms/帧 = 30 s；分辨率 400×300
- 左上角：`t = … s   x = … m   ncon = …`

实测（6 s）：

```
=== W11 Day 6 · 四足 trot 演示 GIF ===
trot 参数（Day 5）: T = 0.4s, A = 0.08, H = 0.05, DUTY = 0.7, Z_HIP = 0.36
地面: 棋盘格 floor_mat（texrepeat 4 4）
仿真 6.0 s = 3000 步 → 每 6 步一帧 → 500 帧 @16.7 fps = 30 s 动画

k=   0  t=0.00s  x=+0.000 m  z=0.360  ncon=0
k= 500  t=1.00s  x=+0.687 m  z=0.353  ncon=4
k=1000  t=2.00s  x=+1.419 m  z=0.353  ncon=3
k=1500  t=3.00s  x=+2.170 m  z=0.353  ncon=4
k=2000  t=4.00s  x=+2.992 m  z=0.353  ncon=3
k=2500  t=5.00s  x=+3.765 m  z=0.354  ncon=4

=== 结果（6 s）===
x_end = +4.496 m   平均速度 = 0.749 m/s
y_end = -0.012 m
z: mean=0.353  min=0.348  max=0.362  std=0.0018
tilt_max = 0.119 rad (6.8°)
ncon: 0 ~ 4

GIF: .../quadruped_demo.gif
   500 帧 @ 16.7 fps (60 ms/帧) = 30 s 动画（6 s 仿真 → 5× 慢放）   文件 10.4 MB

✅ 四足 trot 演示 GIF 完成
```

GIF 大小怎么压的（棋盘格细节多，比无地面费体积）：

| 分辨率 | 帧数 | 大小 |
| :--- | :--- | ---: |
| 640×480 | 600（每 5 步） | 23.7 MB |
| 480×360 | 500（每 6 步） | 13.4 MB |
| **400×300** | **500** | **10.4 MB** ← 最终 |

# 第四部分 总结

- **三件事都完成**：`quadruped_demo.gif`（30 s，10.4 MB）、`README.md`（238 行，五节）、README 开头三句话
- **演示**用 Day 5 的 trot（A=0.08, DUTY=0.70）；6 s 仿真走 4.496 m（0.749 m/s），tilt 6.8°，z std 0.0018
- **加地面**：`day6_demo.py` 里读 XML 字符串 → 插 `<asset>` checker 纹理 + material、把 floor 的 rgba 换成 `material="floor_mat"`（不改 `quadruped.xml`）
- **体积坑**：640×480/600 帧 23.7 MB → 480×360 13.4 MB → 400×300 10.4 MB（同时帧数 600→500）
- 产出：`day6_demo.py`、`quadruped_demo.gif`、`README.md`
- 下一步：**W11 Day 7** · 12/27 周日 · 系统辨识 + Sim2Real Gap + W11 周总结 + 🏁 里程碑③ 验收
