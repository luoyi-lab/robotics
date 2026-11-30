import numpy as np
import cvxpy as cp
import matplotlib.pyplot as plt
import os

# 1.全局参数设置
DT = 0.1
U_LIM = 2.0
QP_W = 1.0  # 位置误差权重
R_W = 0.1  # 控制量惩罚权重

# 2.参考轨迹生成器
def make_ref(n_steps, kind="sine"):
    """
    生成参考轨迹：同时返回位置和速度。
    n_steps: 生成的步数
    kind: "sine" (正弦波) 或 "line" (匀速直线)
    """
    t = np.arange(n_steps + 1) * DT

    if kind == "line":
        p = 0.5 * t
        v = np.full_like(t, 0.5)  # 直线的速度是常数 0.5
    elif kind == "sine":
        A, w = 3.0, 0.5
        p = A * np.sin(w * t)
        v = A * w * np.cos(w * t)  # v 必须是 p 对 t 的严格导数

    return p, v

# 3.MPC核心 带Qv的求解器

def mpc_track(p, v, p_ref, v_ref, N, qv):
    """
    p, v: 当前真实状态
    p_ref, v_ref: 未来 N 步的参考位置和速度 (长度必须是 N+1)
    N: 预测时域
    qv: 速度误差权重 (0 表示不启用前馈)
    """

    a = cp.Variable(N)  # 决策变量：未来N步的加速度

    # 递推预测未来状态
    ps, vs = [p], [v]
    for k in range(N):
        ps.append(ps[k] + DT * vs[k] + (DT**2 / 2) * a[k])
        vs.append(vs[k] + DT * a[k])

    # 代价函数 位置误差惩罚 + 速度误差惩罚（可选） + 控制量惩罚
    # 坑：p_ref[k] 的索引必须对应，注意循环范围
    cost = sum(QP_W * cp.square(ps[k] - p_ref[k]) for k in range(1, N + 1))
    if qv > 0:
        cost += sum(qv * cp.square(vs[k] - v_ref[k]) for k in range(1, N + 1))
    cost += R_W * cp.sum_squares(a)

    # 约束条件：执行器饱和
    cons = [a >= -U_LIM, a <= U_LIM]

    # 求解
    prob = cp.Problem(cp.Minimize(cost), cons)
    prob.solve()

    # 返回第一步控制量
    return float(a.value[0]) if prob.status == "optimal" else 0.0

# 4.闭环主循环
def run(N=10, qv=0.0, steps=200, kind="sine"):
    # 多生成N+10步 防止切片越界
    p_ref_all, v_ref_all = make_ref(steps + N + 10, kind)

    # 初始状态 从参考轨迹的起点出发
    p, v = p_ref_all[0], v_ref_all[0]
    errs = []

    for k in range(steps):
        #  坑：切片必须是 [k : k+1+N]，长度恰好为 N+1
        p_ref_window = p_ref_all[k : k+1+N]
        v_ref_window = v_ref_all[k : k+1+N]

        # 计算当前拍的控制量 a0
        a0 = mpc_track(p, v, p_ref_window, v_ref_window, N, qv)

        # 记录位置误差
        errs.append(abs(p - p_ref_all[k]))

        # 真实物理系统往前走一步（用 a0 更新真实的 p, v）
        p = p + DT * v + (DT**2 / 2) * a0
        v = v + DT * a0

    return np.array(errs)

# 5.主程序：对比实验与画图

if __name__ == "__main__":
    N = 10
    STEPS = 200
    SKIP = 50  # 跳过起步瞬态，看稳态跟踪误差

    # 分别测试正弦和直线
    for kind in ("sine", "line"):
        print(f"\n===== 参考轨迹: {kind} =====")
        
        # 创建画布
        fig, ax = plt.subplots(figsize=(10, 4))

        # 对比Qv = 0（无速度前馈）和Qv=1（有速度前馈）
        for qv, color in [(0.0, "tab:red"), (1.0, "tab:green")]:
            e = run(N=N, qv=qv, steps=STEPS, kind=kind)

         # 打印平均误差和最大误差
            print(f" Qv={qv}: 平均误差 {e[SKIP:].mean():.4f}  最大误差 {e[SKIP:].max():.4f}")
            
            # 画出误差曲线
            t = np.arange(STEPS) * DT
            ax.plot(t[SKIP:], e[SKIP:], color=color, label=f"Qv={qv}")

        # 图表装饰
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("|p - p_ref|")
        ax.set_title(f"Tracking Error ({kind})")
        ax.legend()
        ax.grid(True)
        plt.tight_layout()
        
        # 保存图片
        HERE = os.path.dirname(os.path.abspath(__file__)) 
        save_path = os.path.join(HERE, f"day1_track_err_{kind}.png")
        plt.savefig(save_path, dpi=150)
        plt.close() # ⚠️ 坑4：WSL 环境千万不要用 plt.show()，会卡死