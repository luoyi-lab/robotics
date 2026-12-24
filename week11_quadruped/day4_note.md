四足站立平衡（抗扰）昨天是验证四足没人碰的时候可以站稳，今天要加一把外力，看机器人能不能自己恢复，以及WBC权重怎么影响抗扰

# 今天要干什么：
1.在Day 3 站立循环里加水平扰动力
用 data.xfrc_applied[trunk_id, 0] = F，在 trunk 上加世界系 +x 外力
推 0.2 s 后撤掉：例如 k_on=500（t=1.0 s）到 k_off=600（t=1.2 s），总跑 1500 步（3 s）

2.看恢复
记录x(t)、z(t)、倾角||quat_to_rotvec(qpos[3:7])||、ncon
计算恢复时间

3.调WBC权重
‖v′−vdes′‖² 这里面的v是14维的，每个维度加权重向量w，对比几组

4.看扰动过程中落地脚数量ncon变没变

# 扰动力怎么加
tid = model.body("trunk").id
...
data.xfrc_applied[:] = 0          # 每步先清零！
if k_on <= k < k_off:
    data.xfrc_applied[tid, 0] = F  # 沿 +x 推 trunk（世界坐标系的力）
mujoco.mj_step(model, data)

data.xfrc_applied 是 MuJoCo 的外力/外力矩数组，每个 body 6 维 [fx, fy, fz, tx, ty, tz]。
它作用在 body 原点（trunk），不是关节力矩
每步必须先清零再按窗口设，否则力会一直保留，相当于持续推。
建议基准：F = 10 N 沿 +x，k = 500~600（t=1.0~1.2 s，0.2 s），跑到 k=1500（3 s）。
实测：能恢复，ncon 全程 4
更大：F=20 → ncon 掉到 2（有脚离地），还能回来；F=30 → QP infeasible 挂掉
横向 y 推：目前会 user_limit 失败，今天先用 x 方向

## 恢复时间口径
释放时刻 t_off = k_off × 0.002
从 k_off 之后找第一个 k，使 |x| < 0.005 m 且【之后一直保持到结束】→ t_rec
恢复时间 = t_rec - t_off

原型基线（F=10, +x, 0.2 s）：
峰值 |x| = 0.056 m
峰值 tilt = 0.0176 rad     在整个扰动和恢复过程中，躯干偏离“竖直/正立姿态”的最大倾斜角
z_min = 0.410
k_rec = 1362 → 恢复时间 ≈ 1.52 s：从 1.2 s 到 2.724 s

# WBC权重
构造一个长度为 14 的权重向量 W，分别对应 14 维广义加速度误差 vdot - vdot_des 的每一个分量
W = np.ones(14)
W[3:6] = W_ang    # 姿态 (roll, pitch, yaw)
W[2]   = W_z      # 站高 (z)
cost = cp.sum_squares(cp.multiply(W, vdot - vdot_des)) \
       + eps_tau * cp.sum_squares(tau) + eps_f * cp.sum_squares(f)

原型实测（F=10 N +x 0.2 s）：

W_ang       	W_z	峰值             |x|	      峰值 tilt (rad)	        z_min	         ncon_min
1	                1	           0.0560	        0.0176	               0.4100	             4
1	               100	           0.0150	        0.0017	              0.4183	             4
100	                1	           0.0529	        0.0040	              0.4107                 2
100	               100	            0.0481	        0.0384	               0.4116	             2

读法：
站高权重大（W_z=100） → 推一下几乎不动（peak 0.015 vs 0.056，tilt 压到 0.0017）。
只把姿态权重拉大（W_ang=100） → 倾角小很多（0.004 vs 0.0176），但脚会离地（ncon_min=2）。
两个都 100 → tilt 反而 0.0384（不单调）→ 权重不是越大越好。

# 完整代码 day4_stand_disturb.py

跑：`cd ~/robotics/week11_quadruped && ~/pybullet-env/bin/python day4_stand_disturb.py`（约 1 分 42 秒）

结构：

| 块 | 干什么 |
| :--- | :--- |
| `run_disturb(model, S, site_ids, tid, F=10, k_on=500, k_off=600, nsteps=1500, W_ang=1, W_z=1, render_every=0, cam=None)` | 跑一次：站立 QP（复用 day3_stand 的 `contact_terms / desired_accel`）+ 窗口内 `data.xfrc_applied[tid, 0] = F` → 返回 `xs / zs / tilts / ncons / taus / frames` |
| `recovery_time(xs, k_off)` | 从撤力后找第一个「\|x\| < 5 mm 且之后一直保持」的 k → `(k_rec, t_rec, 恢复时间)` |
| `main()` | 基线（顺便录 GIF）→ 3 组权重对比 → 存 GIF → assert 恢复 |

- 权重：`W = np.ones(14); W[3:6] = W_ang; W[2] = W_z`，`cp.sum_squares(cp.multiply(W, vdot − vdot_des))`
- 每步：`data.xfrc_applied[:] = 0` 先清零 → 窗口内 `data.xfrc_applied[tid, 0] = F` → `mj_step`
- 相机：`lookat (0,0,0.30)`、`distance 1.15`、`azimuth 135`、`elevation −18`
- GIF：`day4_stand_disturb.gif`，300 帧 @25 fps = 12 s（3 s 仿真 → 4× 慢放）；左上角 `t / x / tilt`，推的 0.2 s 里多 `PUSH F=10N ->`

实测输出：


扰动: F = 10.0 N 沿 +x，k = 500→600 (t = 1.0→1.2 s)，总 1500 步 (3 s)

=== 1. 基线（W 全 1）===
peak |x|  = 0.0560 m
peak tilt = 0.0176 rad
z_min     = 0.4100 m
ncon      = 4 ~ 4
max|tau|  = 1.50 N·m
恢复: 撤力 t_off = 1.20 s → t_rec = 2.724 s → 恢复时间 = 1.524 s
终态: x = +0.0026 m, z = 0.4188 m

=== 2. 权重对比（站高 vs 姿态）===
 W_ang   W_z   peak|x|     tilt    z_min ncon_min     恢复时间
     1     1    0.0560   0.0176   0.4100        4   1.524s
     1   100    0.0150   0.0017   0.4183        4   0.186s
   100     1    0.0529   0.0040   0.4107        2        —
   100   100    0.0481   0.0384   0.4116        2        —

GIF: .../day4_stand_disturb.gif
   300 帧 @ 25 fps = 12.0 s 动画（3.0 s 仿真 → 4× 慢放）

# 总结

- **基线**（W 全 1，F = 10 N 沿 +x，0.2 s）：peak |x| = 0.0560 m、peak tilt = 0.0176 rad（≈1°）、z_min = 0.4100 m、ncon 全程 4、max|τ| = 1.50 N·m；撤力后 **1.524 s** 回到 |x| < 5 mm（t_rec = 2.724 s），终态 x = +0.0026 m、z = 0.4188 m → **能恢复** ✅
- **权重（站高 vs 姿态）**：
  - `W_z = 100`（站高优先）：peak|x| 0.0150、tilt 0.0017、**恢复 0.186 s** —— 最好
  - `W_ang = 100`（姿态优先）：tilt 压到 0.0040（最小），但 **ncon_min = 2**（有脚离地），3 s 内没回到 |x| < 5 mm
  - 都 ×100：tilt 反而 0.0384、ncon 2 → **不单调，权重不是越大越好**
- **落地脚数**：基线全程 ncon = 4；`W_ang=100` 两组会掉到 2 —— 脚离地后 `Jc ν̇ + J̇cν = 0`（4 脚都不动）这个假设不成立 → 恢复变差
- 力的上限：F = 20 → ncon 掉到 2（脚离地），还能基本回来（final x ≈ 0.0062）；F = 30 → QP `infeasible`（`prob.status` 不是 optimal）挂掉
- 结论：**当前 WBC（4 脚硬约束 + 固定接触集）能抗 10 N 的小扰动**；想抗更大的，得做接触集切换（哪只脚在接触就只约束哪只脚）
- 产出：`day4_stand_disturb.py`、`day4_stand_disturb.gif`
- 下一步：**W11 Day 5** · 开环 trot 步态

