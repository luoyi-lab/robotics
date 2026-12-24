今天要完成MPC+WBC架构 + 四足站立（初版）的完整任务拆解、系统框图

# 三件事
1.画系统框图day3_system_diagram.md
2.写四足站立WBC QP day3_stand.py
3.验证站立：站 10 s（5000 步，dt=0.002），高度误差小、4 个接触力都 > 0、姿态正、不漂

# 第一部分 系统框图
详细MPC和WBC配合见 day3_system_diagram.md

# 第二部分 四足站立WBC QP推导
## 把四足机器人的刚体动力学写成 广义坐标（14 维速度空间） 下的矩阵方程：
M ν̇ + h = Sᵀ τ + Jcᵀ f
上述方程是MuJoCo或者机器人学里的标准形式 h = Cv + g
量	       尺寸	                                                怎么取
v          14	                             data.qvel = [trunk线速度3｜角速度3｜8关节速度]
M	       14×14	                                mujoco.mj_fullM(model, data, M)
h	       14	                                           data.qfrc_bias
S	       8×14                  	   S[i, m.jnt_dofadr[m.actuator_trnid[i,0]]] = 1（电机对应 dof）
Jc         12×14	                                 4 个 foot site 的 mj_jacSite 的 jacp，各 3 行
f	       12	                                      4 只脚地面反力（每只 x,y,z）
J˙cv	   12	                                     每只脚 mj_jacDot → jacp_d @ v

上述物理量介绍如下：
1.v（14维） 广义速度   trunk 6个加上关节hinge8个

2.M（14×14） 广义质量/惯性矩阵
trunk 的质量、转动惯量；
4 条腿各杆段的质量/惯量；
关节和连杆之间的耦合惯量

3.h（14维） 偏置力/力矩项 h = Cv + g

4.S（8×14）：电机选择矩阵  
把 8 维关节力矩 τ 映射到 14 维广义力空间

5.Jc（12×14）：接触雅可比
4 只脚，每只脚 3 个平动分量（x,y,z）
jacp 把 14 维广义速度 v 映射到该脚端在世界坐标系下的 3 维线速度

6.f（12 维）：四只脚的地面反力 xyz三个方向

7.J˙cv（12 维）：雅可比导数项

一句话：这张表就是把“14 个广义自由度、8 个电机、4 只脚接触力”的动力学关系写成矩阵方程，WBC 用这个方程把电机力矩 
τ
τ 和地面反力 
f
f 一起解出来，让四只脚不滑、不穿透地站住。

## 约束：
1.接触（不滑）：   Jc ν̇ + J̇c ν = 0            (12 个等式)

2.摩擦锥（线性化）：|f_ix| ≤ μ·f_iz,  |f_iy| ≤ μ·f_iz,  f_iz ≥ 0    (每只脚；μ = 0.6)
描述“接触面能提供多大摩擦力而不打滑  因为允许的切向力范围随fz线性扩大，整体形状像一个圆锥，所以叫摩擦锥

3.力矩限幅：      |τ| ≤ 20

## 目标：
ν̇ = M⁻¹ (Sᵀ τ + Jcᵀ f − h)          ← 用动力学把 ν̇ 写成 τ,f 的线性函数
min  ‖ ν̇ − ν̇_des ‖² + ετ‖τ‖² + εf‖f‖²

ν̇_des（14 个，站姿保持）：
p = qpos[0:3], v = qvel[0:3]        这一行是读当前状态
ν̇_des[0:3]  = Kp_p·(p_des − p) − Kd_p·v    p_des = (0, 0, 0.42)     0:3：trunk 世界系线速度 
这一行是躯干平动保持     
ν̇_des[3:6]  = − Kp_a·rotvec(qpos[3:7]) − Kd_a·qvel[3:6]                     3:6：trunk 角速度
这一行是躯干姿态保持
ν̇_des[6:14] = Kp_j·(q_des − qpos[7:15]) − Kd_j·qvel[6:14]      q_des = 0    6:14：8 个 hinge 的角速度
这一行是8个关节保持

上述拼起来就是ν̇_des   期望加速度    用于min  ‖ ν̇ − ν̇_des ‖² + ετ‖τ‖² + εf‖f‖²

# 第三部分 day3_stand.py

跑：`cd ~/robotics/week11_quadruped && ~/pybullet-env/bin/python day3_stand.py`（5000 步 ≈ 67 s）

文件结构：

| 块 | 干什么 |
| :--- | :--- |
| `build_S(model)` | 8×14 选择矩阵：`S[i, m.jnt_dofadr[m.actuator_trnid[i,0]]] = 1` → 实测电机作用在 dof 6..13 |
| `quat_to_rotvec(q)` | 四元数 (w,x,y,z) → 转轴角向量 `2·atan2(‖v‖, w)·v/‖v‖`（先把 w 翻正） |
| `contact_terms(model, data, site_ids)` | 4 只脚：`mj_jacSite` → `Jc` (12×14)；`mj_jacDot` → `J̇cν` (12) |
| `desired_accel(data)` | 14 维 `ν̇_des`：trunk 位置 + 姿态 + 8 关节 PD |
| `main()` | 5000 步：`mj_forward` → 取 M / h / Jc → cvxpy QP → `data.ctrl = τ` → `mj_step` → 统计 + 断言 |

每步 QP 的骨架：

```python
M = np.zeros((14, 14)); mujoco.mj_fullM(model, data, M)
h = data.qfrc_bias
Jc, Jcdotv = contact_terms(model, data, site_ids)     # 12×14 / 12
vdot_des = desired_accel(data)

Minv = np.linalg.inv(M)
tau = cp.Variable(8); f = cp.Variable(12)
vdot = Minv @ (S.T @ tau + Jc.T @ f - h)
cons = [Jc @ vdot + Jcdotv == 0, tau <= 20, tau >= -20]
for i in range(4):
    fx, fy, fz = f[3*i], f[3*i+1], f[3*i+2]
    cons += [fx <= 0.6*fz, -fx <= 0.6*fz, fy <= 0.6*fz, -fy <= 0.6*fz, fz >= 0]
cost = cp.sum_squares(vdot - vdot_des) + 1e-2*cp.sum_squares(tau) + 1e-4*cp.sum_squares(f)
prob.solve()
data.ctrl[:] = np.clip(np.array(tau.value).flatten(), -20, 20)
mujoco.mj_step(model, data)
```

- 增益：`Kp_p=100, Kd_p=20; Kp_a=100, Kd_a=20; Kp_j=10, Kd_j=2; μ=0.6; ετ=1e-2; εf=1e-4`
- 每步 assert `prob.status in ("optimal", "optimal_inaccurate")`（infeasible 时 `tau.value` 是 None —— 多半某只脚离地了）
- 读接触力：`mujoco.mj_contactForce(model, data, i, res)` → **`res[0]` 是法向力**
- 5000 步每步新建一个 cvxpy Problem → 5000 × ~13 ms ≈ 67 s（不是卡死）

实测输出：

```
=== 0. 模型 ===
nq = 15, nv = 14, nu = 8
S: (8, 14)   电机作用在 dof [6, 7, 8, 9, 10, 11, 12, 13]
feet: ['FL_foot', 'FR_foot', 'RL_foot', 'RR_foot']
初始: z = 0.4200, ncon = 4
k=   0  t= 0.00s  z=0.4200  ncon=4  |tau|max=0.00
k= 500  t= 1.00s  z=0.4193  ncon=4  |tau|max=0.00
k=1000  t= 2.00s  z=0.4193  ncon=4  |tau|max=0.00
...
k=4999  t=10.00s  z=0.4193  ncon=4  |tau|max=0.00

=== 2. 结果（10 s / 5000 步）===
z: mean=0.4193  min=0.4193  max=0.4200
max|z - 0.42| = 0.0007 m
ncon: 4 ~ 4
qpos[:3] = [-0.      0.      0.4193]
quat     = [ 1.  0.  0. -0.]
max|tau| over run = 0.000 N·m

接触力（mj_contactForce → 法向力）:
  floor <-> FL_shin_geom: 19.62 N
  floor <-> FR_shin_geom: 19.62 N
  floor <-> RL_shin_geom: 19.62 N
  floor <-> RR_shin_geom: 19.62 N
QP 最后一步的 f_z: [19.62 19.62 19.62 19.62]

✅ 四足站立通过（10 s）
```

结果解读：

- **z**：mean 0.4193 / min 0.4193 / max 0.4200 → `max|z − 0.42| = 0.0007 m`（接触软约束的压缩，不是误差）
- **ncon**：全程 4 ~ 4（4 只脚一直贴着地）
- **法向力**：4 只脚各 **19.62 N** = 8.0 kg × 9.81 / 4（总重量的 1/4）
- **QP 最后一步的 f_z**：`[19.62, 19.62, 19.62, 19.62]` —— 和 MuJoCo 接触求解器算出来的一致
- **max|τ| = 0.000 N·m**：直腿站姿下 QP 解出 τ ≈ 0 —— 竖直的腿本来就「不需要力矩」就站得住。**这是「初版站住」**；真正的控制（τ 真的出力）要到 Day 4 抗扰
- **姿态**：quat ≈ (1,0,0,0)，位置 (0,0,0.4193) 没漂
- 4 条断言全过：ncon 全程 == 4；`max|z−0.42| < 0.01`；quat w > 0.99；4 个法向力 > 0

> ⚠️ 试过把目标换成**屈膝蹲姿**（`z=0.36, q_des=(−0.451, 0.902)`）：z 从 0.36 慢慢漂到 0.378，站不住 ——
> 四脚支撑的「地面反力分配不唯一」，QP 选的 f（前后不等：21.8 / 17.5）和 MuJoCo 接触求解器选的 f 对不上。
> **初版就先用直腿站姿**（这时 τ=0、f 均匀，刚好一致）；这个坑留 Day 4。

# 第四部分 总结

- **系统框图** → `day3_system_diagram.md`：MPC（20~100 Hz，**今天空着**）→ `a_des / ν̇_des` → WBC（500~1000 Hz，QP）→ `τ` → MuJoCo 动力学 → `q, q̇` 反馈
- **四足 WBC QP**：
  - 动力学 `M ν̇ + h = Sᵀτ + Jcᵀf`（14 维）—— 比单腿多了 4 只脚的接触力 `f`(12) + 接触雅可比 `Jc`(12×14)
  - 约束：`Jc ν̇ + J̇c ν = 0`（不滑）+ 摩擦锥 `|fx|, |fy| ≤ μ fz, fz ≥ 0` + `|τ| ≤ 20`
  - 目标：`min ‖ν̇ − ν̇_des‖² + ετ‖τ‖² + εf‖f‖²`，`ν̇_des` = trunk 位置 / 姿态 / 关节 PD
  - 全部用 MuJoCo 拿：`mj_fullM` / `qfrc_bias` / `mj_jacSite` / `mj_jacDot`
- **实测**：z mean 0.4193、`max|z−0.42| = 0.0007 m`；ncon 全程 4；4 脚法向力 19.62 N（= 8 kg×9.81/4）；quat ≈ (1,0,0,0)；`max|τ| = 0`
- **结论**：四足站住 10 s ✅（初版）；直腿站姿下 QP 给出 τ=0、f=19.62 N，与 MuJoCo 一致
- **局限**：四脚反力分配不唯一（蹲姿会漂）、没做抗扰 → 留给 Day 4
- 产出：`day3_system_diagram.md`、`day3_stand.py`、`day3_note.md`
- 下一步：**W11 Day 4** · 四足站立平衡（抗扰）
