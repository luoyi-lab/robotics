# -*- coding: utf-8 -*-
"""W11 Day 1 · 四足模型尺寸参考图（画给眼睛看的，不是交付物）

跑：
    cd ~/robotics/week11_quadruped
    ~/pybullet-env/bin/python quadruped_dimensions.py
输出：quadruped_dimensions.png
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

plt.rcParams["font.sans-serif"] = ["SimHei"]
plt.rcParams["axes.unicode_minus"] = False

# ---- 参数（与 00_W11_计划.md Day 1 的「建模参考参数」一致） ----
TRUNK_L, TRUNK_W, TRUNK_H = 0.40, 0.20, 0.08   # 全长 / 全宽 / 全高
TRUNK_Z = 0.42                                   # trunk 中心高度
HIP_X, HIP_Y = 0.15, 0.125
L = 0.20                                         # thigh = shin = 0.20
R_CAP = 0.02
KNEE_Z = TRUNK_Z - L                             # 0.22
FOOT_Z = TRUNK_Z - 2 * L                         # 0.02（球心；底 = 0）


def dim(ax, p1, p2, text, tx, ty, fs=9, rot=0):
    """<-> 尺寸线 + 标签"""
    ax.annotate("", xy=p1, xytext=p2,
                arrowprops=dict(arrowstyle="<->", color="k", lw=1.0,
                                shrinkA=0, shrinkB=0))
    ax.text(tx, ty, text, fontsize=fs, ha="center", va="center", rotation=rot,
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.9),
            zorder=10)


fig = plt.figure(figsize=(15.5, 9.6))
gs = fig.add_gridspec(2, 2, width_ratios=[1.3, 1.0], height_ratios=[1.0, 1.05],
                      left=0.03, right=0.985, top=0.92, bottom=0.04,
                      wspace=0.10, hspace=0.25)

# =====================================================================
# 左 · 侧视图（x-z）
# =====================================================================
ax = fig.add_subplot(gs[:, 0])
ax.set_aspect("equal")
ax.set_xlim(-0.58, 0.62)
ax.set_ylim(-0.13, 0.66)
ax.axis("off")
ax.set_title("侧视图（x-z 平面）：x 向右 = 前，z 向上", fontsize=13)

# 地面
ax.plot([-0.58, 0.62], [0, 0], color="k", lw=1.8, zorder=1)
ax.fill_between([-0.58, 0.62], -0.03, 0, hatch="////",
                facecolor="none", edgecolor="0.65", lw=0)
ax.text(-0.56, -0.065, "floor: <geom type=\"plane\">，z = 0", fontsize=9)

# trunk
ax.add_patch(Rectangle((-TRUNK_L / 2, TRUNK_Z - TRUNK_H / 2), TRUNK_L, TRUNK_H,
                       facecolor="#cfe3ff", edgecolor="k", lw=1.5, zorder=3))
ax.text(0, TRUNK_Z, "trunk", fontsize=13, ha="center", va="center", zorder=4)

# 腿
for sx, alpha in [(1, 1.0), (-1, 0.55)]:
    hx = sx * HIP_X
    ax.plot([hx, hx], [TRUNK_Z, KNEE_Z], color="#e07a5f", lw=9,
            solid_capstyle="round", alpha=alpha, zorder=2)
    ax.plot([hx, hx], [KNEE_Z, FOOT_Z], color="#4e9a68", lw=9,
            solid_capstyle="round", alpha=alpha, zorder=2)
    ax.add_patch(Circle((hx, TRUNK_Z), 0.011, color="k", zorder=5))
    ax.add_patch(Circle((hx, KNEE_Z), 0.011, color="k", zorder=5))
    ax.add_patch(Circle((hx, FOOT_Z), R_CAP, facecolor="#4e9a68", edgecolor="k",
                        alpha=0.55 if alpha == 1 else 0.25, zorder=2))

# 部件小标签
ax.text(0.175, 0.478, "hip", fontsize=9, va="center")
ax.text(0.175, 0.235, "knee", fontsize=9, va="center")
ax.text(0.175, 0.035, "foot", fontsize=9, va="center")

# 尺寸线
dim(ax, (-HIP_X, 0.58), (0, 0.58), "0.15", -HIP_X / 2, 0.615)
dim(ax, (0, 0.58), (HIP_X, 0.58), "0.15", HIP_X / 2, 0.615)
dim(ax, (-TRUNK_L / 2, 0.31), (TRUNK_L / 2, 0.31), "0.40", 0, 0.275)
dim(ax, (0.255, TRUNK_Z - TRUNK_H / 2), (0.255, TRUNK_Z + TRUNK_H / 2),
    "0.08", 0.285, TRUNK_Z)
dim(ax, (-0.27, 0), (-0.27, TRUNK_Z), "0.42", -0.305, 0.21, rot=90)
dim(ax, (0.33, TRUNK_Z), (0.33, KNEE_Z), "0.20", 0.375, 0.32)
dim(ax, (0.33, KNEE_Z), (0.33, FOOT_Z), "0.20", 0.375, 0.12)

# 小坐标轴
ax.annotate("", xy=(0.42, -0.09), xytext=(0.34, -0.09),
            arrowprops=dict(arrowstyle="->", lw=1.3, color="0.3"))
ax.text(0.43, -0.09, "x", fontsize=10, va="center")
ax.annotate("", xy=(0.34, -0.01), xytext=(0.34, -0.09),
            arrowprops=dict(arrowstyle="->", lw=1.3, color="0.3"))
ax.text(0.34, 0.0, "z", fontsize=10, ha="center")

# 轴提示
ax.text(0.30, 0.50, "所有 hinge 轴 = (0,1,0)\n（在侧视图里穿入纸面）", fontsize=9,
        bbox=dict(boxstyle="round", fc="#fff6d5", ec="0.6"))

# =====================================================================
# 右上 · 俯视图（x-y）
# =====================================================================
ax2 = fig.add_subplot(gs[0, 1])
ax2.set_aspect("equal")
ax2.set_xlim(-0.36, 0.38)
ax2.set_ylim(-0.25, 0.25)
ax2.axis("off")
ax2.set_title("俯视图（x-y 平面）：x 向右 = 前，y 向上 = 左", fontsize=12)

ax2.add_patch(Rectangle((-TRUNK_L / 2, -TRUNK_W / 2), TRUNK_L, TRUNK_W,
                        facecolor="#cfe3ff", edgecolor="k", lw=1.5, zorder=2))

legs = {"FL": (HIP_X, HIP_Y), "FR": (HIP_X, -HIP_Y),
        "RL": (-HIP_X, HIP_Y), "RR": (-HIP_X, -HIP_Y)}
for k, (x, y) in legs.items():
    ax2.add_patch(Circle((x, y), R_CAP, facecolor="#e07a5f", edgecolor="k",
                         alpha=0.5, zorder=3))
    ax2.plot(x, y, "k.", ms=5, zorder=4)
    ty = 0.175 if y > 0 else -0.215
    ax2.text(x, ty, k, fontsize=11, ha="center",
             fontweight="bold")

dim(ax2, (-0.2, 0.205), (0.2, 0.205), "0.40", 0, 0.23, fs=8)
dim(ax2, (-0.27, -0.1), (-0.27, 0.1), "0.20", -0.305, 0.0, rot=90, fs=8)

ax2.text(0.0, -0.245,
         "hip y = ±0.125  (trunk 半宽 0.10 + 胶囊半径 0.02 = 0.12 -> 间隙 0.005)",
         fontsize=8.5, ha="center")

# =====================================================================
# 右下 · 文字卡
# =====================================================================
axt = fig.add_subplot(gs[1, 1])
axt.axis("off")
txt = (
    "部件参数\n"
    "  trunk: box 半长 0.20 0.10 0.04  (0.40 x 0.20 x 0.08 m)\n"
    "         mass 5.0   diaginertia 0.02 0.07 0.08\n"
    "  hip:   (±0.15, ±0.125, 0)  相对 trunk 中心\n"
    "  thigh: capsule 0 0 0 -> 0 0 -0.20, r=0.02, mass 0.5\n"
    "         diaginertia 0.0017 0.0017 0.0001\n"
    "  shin:  同上 0.20, r=0.02, mass 0.25, 0.00085 0.00085 0.00005\n"
    "  joint: hinge, axis 0 1 0;  hip ±1.2   knee ±2\n"
    "\n"
    "初始（直腿，脚底刚好 z = 0）\n"
    "  trunk 中心 0.42 | hip 0.42 | knee 0.22 | foot 球心 0.02\n"
    "  qpos 15 = 3 位置 + 4 四元数 + 8 关节；qvel 14；nu 8\n"
    "  正角 -> 脚往 -x（后）摆；负角 -> 往 +x（前）摆"
)
axt.text(0.0, 1.0, txt, va="top", ha="left", fontsize=10, linespacing=1.4)

fig.suptitle("W11 Day 1 · 四足模型尺寸参考（2 关节/腿 = 8 DOF，矢状面摆）", fontsize=15)
fig.savefig("quadruped_dimensions.png", dpi=150)
print("saved: quadruped_dimensions.png")
