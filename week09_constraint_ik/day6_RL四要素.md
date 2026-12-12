# RL 四要素：观测 / 动作 / 奖励 / 环境对接

> 训一个 RL 策略，90% 的功夫不在这四个要素背后的算法上，而在**怎么定义它们**。
> 这篇笔记把每个要素的取舍写清楚，最后落到「如果给项目 A 的两连杆做 RL，该怎么选」。

---

## 总览

```
        ┌─────────────── 环境（Env）────────────────┐
        │                                           │
状态 s ──▶│  观测空间 Observation Space             │──▶ 策略 π(a|s)
        │  动作空间 Action Space                    │
        │  奖励函数 Reward Function                 │
        │                                           │
        └───────────────────────────────────────────┘
                              ▲
                              │ 环境对接：gymnasium 的 reset / step
```

**四个要素里，只有「环境对接」是纯工程；前三个都是设计决策，而且都没有标准答案。**

---

# ① 观测空间（Observation Space）

## 1.1 最直接的想法：`(q, q̇)`

```
观测 = [θ1, θ2, θ̇1, θ̇2]        4 维
```

**理由**：这是机器人的完整状态，物理上"足够描述一切"。

## 1.2 但这个理由是**假设**，不是**事实**

**马尔可夫性说「未来只跟现在有关，跟过去无关」—— 它是 MDP 的假设，不是自动成立的事实。**

**在什么情况下 `(q, q̇)` 不够：**

| 现实因素 | 为什么 `(q, q̇)` 抓不到 |
|---|---|
| **摩擦** | 静摩擦/动摩擦切换取决于**历史运动方向**，`(q, q̇)` 的瞬时值分不出来 |
| **接触** | 碰撞力取决于接触的历史（是否已经接触、穿透多深） |
| **执行器延迟** | 你发出去的力矩要过 1~2 拍才生效，`(q, q̇)` 里没有"刚才发了什么" |
| **未建模的柔性** | 连杆会弯、减速器有回差 |

> 出处：`week06_dynamics/day7_RL_note.md:17`。当时写的是「知道 (q, q̇) 未来走向就完全确定」，
> 这是理想刚体、无接触、无延迟下的结论，后来整段纠正过。

## 1.3 两个补救办法

**① 历史帧堆叠（frame stacking）**

```
观测 = [q(t), q̇(t), q(t-1), q̇(t-1), q(t-2), q̇(t-2), ...]
```

**把「最近几拍」拼进观测**，网络就能从差值里推断出摩擦方向、延迟等信息。

**代价**：维度涨、样本效率降。

**② 把执行器的历史也放进去**

```
观测 = [q, q̇, τ_prev]        τ_prev = 上一拍发出去的力矩
```

**专门治「执行器延迟」**。这是真机 RL 的常规操作。

## 1.4 对项目 A 的建议

**仿真里、无接触、无延迟 → `(q, q̇)` 够用。**

**但如果要 Sim2Real，至少要加：**

```
观测 = [θ1, θ2, θ̇1, θ̇2, τ1_prev, τ2_prev]      6 维
```

---

# ② 动作空间（Action Space）

## 2.1 三种选法

| 选法 | 网络输出 | 优点 | 缺点 |
|---|---|---|---|
| **力矩** `τ` | 2 维连续 | 最底层、最灵活，能利用动力学 | **最难学** —— 网络要自己学会"抵消重力"这件事 |
| **速度** `q̇_ref` | 2 维连续 | 折中 | 需要一层速度环 |
| **位置** `q_ref` | 2 维连续 | **最容易学**，底层 PID 保证了稳定性 | 限制最大 —— 网络学不到"用力"的技巧 |

## 2.2 关键问题：你把多少东西"藏"进了底层

**动作空间的选择，本质是「让 RL 学哪一层」。**

```
力矩输出    →  RL 要学会：重力补偿 + 惯性补偿 + 反馈稳定   ← 全都要学
位置输出    →  RL 只学：往哪走                          ← 底层 PID 包办了一切
```

**这不是"哪个更高级"的问题，是"你想让 RL 解决什么"：**

- **想让 RL 学「怎么用力」** → 力矩输出（四足行走、接触作业）
- **想让 RL 学「往哪走」** → 位置/速度输出（抓取的接近路径）

## 2.3 对项目 A 的建议：分层

```
RL 策略（低频，比如 20 Hz）  →  输出 q_ref
        ↓
关节 PID + 重力前馈（高频，200 Hz）  →  输出 τ
        ↓
PyBullet
```

**理由**：

- **今天已经证明了**：PD + 重力前馈能把末端误差打到 `8.42e-10 m`
- **既然底层已经解决了「怎么用力」，就别让 RL 重新学一遍**
- **RL 只负责"往哪走"** —— 动作空间 2 维，学习难度大幅下降

> 🔑 **这是具身智能里最常见的分层架构：RL 做高层决策，经典控制做底层执行。**
> **不要因为"上了 RL"就把已经解决的问题扔掉。**

---

# ③ 奖励函数（Reward Function）

## 3.1 稠密 vs 稀疏

| | 稠密（dense） | 稀疏（sparse） |
|---|---|---|
| 定义 | 每一步都给信号 | 只在成功/失败时给 |
| 例子 | `r = −‖p − p_target‖`（离目标越近分越高） | `r = +1 if 到达 else 0` |
| 优点 | **学得快**，梯度信号连续 | **完全对齐目标**，不会跑偏 |
| 缺点 | **容易被钻空子** | **学不动** —— 随机探索几乎永远碰不到成功 |

**CartPole 的奖励是天然的稠密**：每活一步 `+1`。
**这也是为什么它几万步就能训到满分** —— W8 Day 6 实测 5 个种子全部打到 500 步。

## 3.2 奖励塑形（reward shaping）为什么最容易搬起石头砸自己脚

**你给的每一个中间奖励，都是一个可以被"钻"的漏洞。**

**经典例子**：

```
目标：让机器人走到终点
错误塑形：r = −距离 + 每步 +0.1（鼓励它别停）
结果：机器人学会了【绕圈】—— 走得越久分越高，永远不到终点
```

**为什么会这样**：策略优化的是**累积奖励**，不是你脑子里的"任务"。

> **奖励函数写的是"你想要什么"，但策略优化的是"你写了什么"。两者往往不一样。**

**三条实用原则：**

1. **先问「一个什么都不会的智能体，怎么刷分最快？」** —— 那就是它会学到的
2. **能用稀疏就别塑形**；必须塑形时，让塑形项**在任务完成时归零**（potential-based shaping）
3. **每加一项奖励，都重新看一遍训练曲线** —— 分数涨了不等于任务做对了

## 3.3 奖励和惩罚的不对称（W7 学过的）

**PPO 的 clipped 目标函数：**

```
L = min( ratio·A,  clip(ratio, 1−ε, 1+ε)·A )
```

| 情况 | 发生什么 |
|---|---|
| `A > 0` 且 `ratio > 1.2` | `min` 取 clip 那一项 → **梯度归零**（好动作奖励封顶） |
| `A < 0` 且 `ratio > 1.2` | `min` 取原始负值 → **梯度保持 −1**（坏动作惩罚无下限） |

**一句话：奖励有上限，惩罚无下限。**

> ⚠️ **而且 `clip` 夹的是「目标函数里用到的那一份 ratio」，不是 ratio 本身 ——**
> **是改写损失函数的软引导，不是硬约束。** 这一点 W7 纠正过一次，W8 自测又写回了旧版，被纠正第二次。

---

# ④ 环境对接（Environment Interface）

## 4.1 gymnasium 的接口只有两个方法

```python
class Env:
    def reset(self, *, seed=None, options=None):
        """重置环境，返回 (obs, info)"""

    def step(self, action):
        """走一步，返回 (obs, reward, terminated, truncated, info)"""
```

**SB3 的 PPO 只依赖这两个方法。** W8 Day 6 的 `gym.make("CartPole-v1")` 就是这两行背后。

## 4.2 三个必须踩对的点

**① `terminated` 和 `truncated` 是两个不同的东西**

```python
terminated    # 真的结束了（杆倒了、撞墙了、任务完成）
truncated     # 到时间上限了（CartPole 撑满 500 步）
```

**只判 `terminated` 会漏掉「撑满 500 步」的情况** —— W8 Day 6 踩过，
第 500 步时 `terminated=False`，循环退出条件写错就死循环。

**正确写法：**

```python
done = terminated or truncated
```

**② 仿真步长 ≠ 控制步长（frame skip）**

**物理引擎步长是 `dt=0.005`，但策略不该每 5 ms 决策一次。**

```python
FRAME_SKIP = 10          # 每 10 个仿真步 = 1 个控制步 = 0.05 s

def step(self, action):
    for _ in range(FRAME_SKIP):
        self._apply(action)
        p.stepSimulation()
    obs = self._get_obs()
    ...
```

**为什么**：控制频率太高，相邻两拍的状态几乎一样，**策略学不到"动作的后果"**；
而且同样的 episode 步数下，实际仿真时间被拉长 10 倍。

**③ `reset()` 要随机化初始状态**

**否则策略会背下"从固定初值到目标"那一条轨迹，换个初值就废。**

```python
def reset(self):
    q0 = self.np_random.uniform(-np.pi, np.pi, size=2)   # ← 随机初值
    ...
```

> 这和 W9 Day 4 那个「单种子 100 组给不出 λ 排序」是同一条：
> **随机性不够，结论就不可靠。**

## 4.3 项目 A 的 gym 环境骨架

```python
import gymnasium as gym
import numpy as np
import pybullet as p
from gymnasium import spaces

class Arm2LinkEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self):
        super().__init__()
        self.action_space      = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(6,), dtype=np.float32)
        #                                                            q(2) + q̇(2) + τ_prev(2)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        # ... loadURDF、随机初值、清积分器 ...
        return self._get_obs(), {}

    def step(self, action):
        q = self._joint_positions()
        q_ref = q + 0.5 * action                      # 动作解释成「关节增量」
        integral = self._integral + (q_ref - q) * DT

        for _ in range(FRAME_SKIP):
            q  = self._joint_positions()
            qd = self._joint_velocities()
            tau = self._kp * (q_ref - q) + self._ki * integral - self._kd * qd
            tau += self._gravity_ff(q)               # ← 今天写的那个前馈
            p.setJointMotorControlArray(self.arm, [0, 1], p.TORQUE_CONTROL, forces=tau)
            p.stepSimulation()

        obs = self._get_obs()
        ee  = self._ee_pos()
        err = np.linalg.norm(ee[:2] - self.target)

        reward     = -err                             # 稠密奖励：离目标越近分越高
        terminated = err < 1e-3                       # 到达
        truncated  = self._step_count >= 200          # 超时
        return obs, reward, terminated, truncated, {"err": err}
```

## 4.4 一个必须想清楚的问题：**为什么要用 RL**

**上面这个环境，今天已经用「IK + PID + 前馈」打到 `8.42e-10 m` 了。**

```
如果用 RL 学同样的任务，最好的结果也就是「追平 8.42e-10」
—— 而 RL 会慢得多，也没那么精确。
```

**所以 RL 只在下面这些情况下才有意义：**

| 场景 | 为什么经典方法不行 |
|---|---|
| **模型未知 / 不准确** | PID 和前馈都依赖模型；RL 可以直接从数据学 |
| **接触丰富** | 抓取、行走 —— 接触力难以精确建模 |
| **高维、多目标** | 全身控制 + 多任务，手写代价函数会组合爆炸 |
| **需要"涌现"行为** | 经典控制写不出「小跑」这种周期步态 |

> 🔑 **RL 不是"更高级的控制"，是"模型不可用时的备选方案"。**
> **能用 MPC / 前馈解决的问题，就别上 RL。**

---

# 附：项目 A 做 RL 的完整决策表

| 要素 | 选择 | 理由 |
|---|---|---|
| **观测** | `[q, q̇, τ_prev]`（6 维） | 仿真里 `(q,q̇)` 够用，加 `τ_prev` 为 Sim2Real 留后路 |
| **动作** | `q_ref` 的增量（2 维） | 底层 PID + 前馈已验证到 `8.42e-10`，别让 RL 重学 |
| **奖励** | `r = −‖ee − target‖`（稠密） | 位置误差天然连续，不用塑形 |
| **终止** | `err < 1e-3` 或 200 步 | `terminated` / `truncated` 两个布尔量分开返回 |
| **频率** | 控制 20 Hz / 仿真 200 Hz | `FRAME_SKIP = 10` |
| **初值** | 关节角均匀随机 | 防止背轨迹 |

**然后先问自己：这个任务用 IK + PID 是不是已经能做了？**
**如果是，就不要用 RL。**
