"""W11 Day 7 · 系统辨识：从轨迹反推模型参数（质量 × 关节阻尼）

见 00_W11_计划.md Day 7「系统辨识」：
  1) 造一组「真实」参数：连杆质量 ×1.2、关节阻尼 b = 0.05
  2) 用真值模型开环跑一段力矩激励 τ(t) → 记录 q(t), q̇(t)
  3) 用「模型」参数去拟合：最小化「仿真轨迹 vs 记录轨迹」的差
  4) 看反推回来的参数离真值多远

对象：Day 2 的单腿模型（固定 base + FL 腿，2 个 hinge，无接触）
      θ = (mass_scale, damping)，名义值 (1.0, 0.0)

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python day7_sysid.py
输出：
    终端打印 真值 / 初值 loss / 拟合结果 / 反推误差
    并生成 day7_sysid_loss.png（两条 1 维 loss 曲线，谷底在真值处）
"""

import os
os.environ["MUJOCO_GL"] = "egl"   # 必须在 import mujoco 之前

import numpy as np
import mujoco
from scipy.optimize import minimize

import day2_single_leg as d2

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
OUT_PNG = os.path.join(HERE, "day7_sysid_loss.png")

# ---------------- 实验设置 ----------------
DT = 0.002
T = 1.5
N = int(round(T / DT))            # 750 步
Q0 = np.array([-0.45, 0.90])      # 起始关节角（膝盖微曲）

TRUTH_MASS_SCALE = 1.2            # 「真机」：连杆质量 +20%
TRUTH_DAMPING = 0.05              # 「真机」：关节阻尼 0.05 N·m·s/rad
THETA0 = np.array([1.0, 0.0])     # 名义模型：质量 ×1、阻尼 0


def tau_fn(t):
    """开环激励：两个关节各一条正弦，频率不同 → 2 个参数都「有事干」"""
    return np.array([1.0 * np.sin(2.0 * np.pi * 1.0 * t),
                     0.5 * np.sin(2.0 * np.pi * 1.3 * t + 0.4)])


def make_model(mass_scale=1.0, damping=0.0):
    """按 (mass_scale, damping) 造模型。

    质量：改 XML 字符串里 thigh 的 0.5 / shin 的 0.25，再 from_xml_string
          （必须重建模型 → 惯量才会跟着质量重算）
    阻尼：m.dof_damping[:] = damping（两个关节都设）
    """
    xml = d2.XML.replace('mass="0.5"', 'mass="%.6f"' % (0.5 * mass_scale))
    xml = xml.replace('mass="0.25"', 'mass="%.6f"' % (0.25 * mass_scale))
    m = mujoco.MjModel.from_xml_string(xml)
    m.dof_damping[:] = damping
    return m


def simulate(mass_scale, damping):
    """开环跑 1.5 s，返回 q (N,2)、q̇ (N,2)"""
    m = make_model(mass_scale, damping)
    d = mujoco.MjData(m)
    d.qpos[:] = Q0
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    qs = np.zeros((N, 2))
    qds = np.zeros((N, 2))
    for k in range(N):
        d.ctrl[:] = tau_fn(k * DT)
        mujoco.mj_step(m, d)
        qs[k] = d.qpos
        qds[k] = d.qvel
    return qs, qds


def make_loss(q_true):
    """loss(θ) = mean_t Σ_i (q_sim,i(t; θ) − q_true,i(t))²"""
    def loss(theta):
        ms, b = float(theta[0]), float(theta[1])
        if ms <= 0.1 or ms > 5.0 or b < 0.0:     # 走出物理上有意义的范围
            return 1e9
        q, _ = simulate(ms, b)
        return float(np.mean(np.sum((q - q_true) ** 2, axis=1)))
    return loss


def main():
    # ---------- 0. 造「真值」→ 记录轨迹 ----------
    print("=== 0. 真值（造出来的「真机」） ===")
    print(f"truth: mass_scale = {TRUTH_MASS_SCALE}, damping = {TRUTH_DAMPING}")
    q_true, qd_true = simulate(TRUTH_MASS_SCALE, TRUTH_DAMPING)
    print(f"激励 τ(t) = [1.0·sin(2π·1.0t), 0.5·sin(2π·1.3t+0.4)], {T} s = {N} 步")
    print(f"记录: q {q_true.shape}, q̇ {qd_true.shape}")
    print(f"q_true 范围: q1 [{q_true[:, 0].min():+.3f}, {q_true[:, 0].max():+.3f}]  "
          f"q2 [{q_true[:, 1].min():+.3f}, {q_true[:, 1].max():+.3f}]")
    print(f"q_true 末值: [{q_true[-1, 0]:+.4f}, {q_true[-1, 1]:+.4f}]")

    loss = make_loss(q_true)

    # ---------- 1. 拟合前 ----------
    print("\n=== 1. 拟合前 ===")
    l_nom = loss(THETA0)
    print(f"loss(名义 θ0 = (1.0, 0.0))  = {l_nom:.6e}")
    print(f"loss(真值 (1.2, 0.05))      = {loss([TRUTH_MASS_SCALE, TRUTH_DAMPING]):.3e}")

    # ---------- 2. Nelder-Mead 拟合 ----------
    print("\n=== 2. Nelder-Mead 拟合 ===")
    res = minimize(loss, THETA0, method="Nelder-Mead",
                   options={"xatol": 1e-4, "fatol": 1e-12, "maxiter": 200})
    ms_hat, b_hat = res.x
    print(f"θ_hat  = ({ms_hat:.8f}, {b_hat:.8f})")
    print(f"loss   = {res.fun:.3e}   nfev = {res.nfev}   success = {res.success}")

    # ---------- 3. 反推误差 ----------
    print("\n=== 3. 反推误差 ===")
    e_ms = abs(ms_hat - TRUTH_MASS_SCALE) / TRUTH_MASS_SCALE
    e_b = abs(b_hat - TRUTH_DAMPING) / TRUTH_DAMPING
    print(f"{'参数':<12}{'真值':>10}{'反推':>14}{'相对误差':>12}")
    print(f"{'mass_scale':<12}{TRUTH_MASS_SCALE:>10.4f}{ms_hat:>14.8f}{e_ms:>12.2e}")
    print(f"{'damping':<12}{TRUTH_DAMPING:>10.4f}{b_hat:>14.8f}{e_b:>12.2e}")

    # 换一个初值再拟合一次：看是不是收敛到同一处
    res2 = minimize(loss, np.array([0.8, 0.1]), method="Nelder-Mead",
                    options={"xatol": 1e-4, "fatol": 1e-12, "maxiter": 200})
    print(f"\n换初值 (0.8, 0.1) 再拟合 → ({res2.x[0]:.8f}, {res2.x[1]:.8f}), "
          f"loss = {res2.fun:.3e}")

    # ---------- 4. 1 维 loss 曲线 → PNG ----------
    ms_grid = np.linspace(0.8, 1.6, 17)
    l_ms = np.array([loss([g, TRUTH_DAMPING]) for g in ms_grid])
    b_grid = np.linspace(0.0, 0.10, 21)
    l_b = np.array([loss([TRUTH_MASS_SCALE, g]) for g in b_grid])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter, NullFormatter

    plt.rcParams["font.sans-serif"] = ["SimHei"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for ax, x, y, xl, true_x in [
        (axes[0], ms_grid, l_ms, "mass_scale（阻尼固定 = 0.05）", TRUTH_MASS_SCALE),
        (axes[1], b_grid, l_b, "damping（质量固定 = ×1.2）", TRUTH_DAMPING),
    ]:
        ax.semilogy(x, np.maximum(y, 1e-16), "o-", ms=4, lw=1.2, color="C0")
        ax.axvline(true_x, color="r", ls="--", lw=1.0, alpha=0.7)
        ax.plot([true_x], [1e-16], "r*", ms=12, label="真值")
        ax.set_xlabel(xl)
        ax.set_ylabel("loss（对数）")
        ax.set_ylim(1e-17, 10)
        # 对数轴刻度用自己的标签（SimHei 没有 U+2212 负号，默认 mathtext 会画成方块）
        ax.yaxis.set_major_formatter(
            FuncFormatter(lambda v, _: f"1e{int(round(np.log10(v)))}"))
        ax.yaxis.set_minor_formatter(NullFormatter())
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(fontsize=8)

    axes[0].set_title("loss vs mass_scale")
    axes[1].set_title("loss vs damping")
    fig.suptitle("W11 Day 7 · 系统辨识：1 维 loss 曲线（谷底 = 真值）")
    fig.tight_layout()
    fig.savefig(OUT_PNG, dpi=150)
    print(f"\nPNG: {OUT_PNG}")

    # ---------- 验证 ----------
    assert res.fun < 1e-8, f"拟合没收敛：loss = {res.fun}"
    assert e_ms < 1e-3 and e_b < 1e-3, f"反推误差太大：{e_ms}, {e_b}"
    print("\n✅ 反推参数回到真值（相对误差 < 1e-3），loss 从 "
          f"{l_nom:.3e} 降到 {res.fun:.3e}")


if __name__ == "__main__":
    main()
