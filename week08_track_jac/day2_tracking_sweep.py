import numpy as np
import cvxpy as cp
import matplotlib.pyplot as plt
from scipy.signal import correlate
import os

# 0. 全局参数
DT = 0.1
U_LIM = 2.0
QP_W = 1.0  # 位置误差权重
R_W = 0.1   # 控制量惩罚权重

# 1. 轨迹生成器（同 Day 1）
def make_ref(n_steps, kind="sine"):
    t = np.arange(n_steps + 1) * DT
    if kind == "line":
        p = 0.5 * t
        v = np.full_like(t, 0.5)
    elif kind == "sine":
        A, w = 3.0, 0.5
        p = A * np.sin(w * t)
        v = A * w * np.cos(w * t)
    return p, v

# 2. MPC 核心（同 Day 1）
def mpc_track(p, v, p_ref, v_ref, N, qv):
    a = cp.Variable(N)
    ps, vs = [p], [v]
    for k in range(N):
        ps.append(ps[k] + DT * vs[k] + (DT**2 / 2) * a[k])
        vs.append(vs[k] + DT * a[k])

    cost = sum(QP_W * cp.square(ps[k] - p_ref[k]) for k in range(1, N + 1))
    if qv > 0:
        cost += sum(qv * cp.square(vs[k] - v_ref[k]) for k in range(1, N + 1))
    cost += R_W * cp.sum_squares(a)

    cons = [a >= -U_LIM, a <= U_LIM]
    prob = cp.Problem(cp.Minimize(cost), cons)
    prob.solve()
    return float(a.value[0]) if prob.status == "optimal" else 0.0

# 3.全科医生 指标计算函数
def metrics(P, R, skip=50):  # P是实际物理轨迹 R是完美的参考轨迹
    # 忽略前50步起步瞬态
    p = P[skip:]   # P[skip:] 的意思是：“从索引 50 开始，一直取到数组的最后面”  0到49直接扔掉
    r = R[skip:]

    # 1. 平均误差 / 最大误差
    err = np.abs(p - r)
    mean_err = err.mean()
    max_err = err.max()

    # 2. 去均值（防止直流偏置影响互相关）
    a = p - np.mean(p)
    b = r - np.mean(r)

    # 3. 互相关找滞后
    c = correlate(a, b, mode='full')
    i = int(np.argmax(c))

    # 4. 抛物线插值（亚采样点精度）
    y0, y1, y2 = c[i-1], c[i], c[i+1]
    denom = (y0 - 2*y1 + y2)
    delta = 0.5 * (y0 - y2) / denom if denom != 0 else 0.0
    lag = (i + delta - (len(b) - 1)) * DT

    # 5. 幅值比
    amp = np.std(p) / np.std(r)
    
    return mean_err, max_err, lag, amp

# 4. 闭环主循环
# ==========================================
def run(N=10, qv=0.0, steps=200, kind="sine"):
    p_ref_all, v_ref_all = make_ref(steps + N + 10, kind)
    p, v = p_ref_all[0], v_ref_all[0]
    
    P = [] # 记录真实轨迹
    elapsed = 0.0
    
    for k in range(steps):
        p_ref_window = p_ref_all[k : k+1+N]
        v_ref_window = v_ref_all[k : k+1+N]
        
        a0 = mpc_track(p, v, p_ref_window, v_ref_window, N, qv)
        
        P.append(p) # 记录当前真实位置
        
        # 物理系统往前走
        p = p + DT * v + (DT**2 / 2) * a0
        v = v + DT * a0
        
    return np.array(P), p_ref_all[:steps]



# 5. 主程序：打印表格 + 绘制两张图
if __name__ == "__main__":
    N = 10
    STEPS = 200
    SKIP = 50
    
    print("="*65)
    print(" (a) Qv 扫描 —— 看不同权重下的误差指标")
    print("="*65)
    print(f"{'Qv':>6} | {'平均误差':>8} | {'最大误差':>8} | {'相位滞后(s)':>10} | {'幅值比':>8}")
    print("-" * 65)
    
    # 跑 Qv 扫描并打印表格
    for qv in [0.0, 0.1, 1.0, 10.0]:
        P, R = run(N=N, qv=qv, steps=STEPS)
        m_err, max_err, lag, amp = metrics(P, R, SKIP)
        print(f"{qv:>6.1f} | {m_err:>8.4f} | {max_err:>8.4f} | {lag:>+10.4f} | {amp:>8.4f}")

    print("\n" + "="*65)
    print(" (b) N 扫描 —— 看预测时域的影响 (固定 Qv=1)")
    print("="*65)
    print(f"{'N':>6} | {'平均误差':>8} | {'相位滞后(s)':>10} | {'耗时(s)':>8}")
    print("-" * 65)

    import time # 引入时间库来测算耗时
    for n in [5, 10, 20]:
        start_t = time.time()
        P, R = run(N=n, qv=1.0, steps=STEPS)
        elapsed = time.time() - start_t
        m_err, max_err, lag, amp = metrics(P, R, SKIP)
        print(f"N={n:<4d} | {m_err:>8.4f} | {lag:>+10.4f} | {elapsed:>8.2f}")


    # ==========================================
    # 画图部分 (c) 叠图：Qv = 0 / 1 / 10 的对比
    # ==========================================
    print("\n正在生成图像...")
    fig_overlay, ax_overlay = plt.subplots(figsize=(10, 5)) 
    fig_err, ax_err = plt.subplots(figsize=(10, 5))         

    _, R_ref = run(N=N, qv=0.0, steps=STEPS)
    time_axis = np.arange(STEPS) * DT
    
    # 画参考目标
    ax_overlay.plot(time_axis, R_ref, 'k--', label='Reference', linewidth=2)

    # 遍历三个代表性的 Qv 值，分别画位置和误差
    for qv, color in zip([0.0, 1.0, 10.0], ['tab:red', 'tab:green', 'tab:blue']):
        P_actual, _ = run(N=N, qv=qv, steps=STEPS)
        
        # 图 1：位置叠图
        ax_overlay.plot(time_axis, P_actual, color=color, label=f'Qv={qv}', alpha=0.8)
        
        # 图 2：误差曲线
        err_curve = np.abs(P_actual - R_ref)
        ax_err.plot(time_axis, err_curve, color=color, label=f'Qv={qv}')

    # 装饰并保存图 1 (位置叠图)
    ax_overlay.set_xlabel("Time (s)")
    ax_overlay.set_ylabel("Position")
    ax_overlay.set_title("Position Tracking Overlay (Qv Sweep)")
    ax_overlay.legend()
    ax_overlay.grid(True)
    fig_overlay.tight_layout()
    
    # 装饰并保存图 2 (误差曲线)
    ax_err.set_xlabel("Time (s)")
    ax_err.set_ylabel("Absolute Error (|p - p_ref|)")
    ax_err.set_title("Tracking Error Curves (Qv Sweep)")
    ax_err.legend()
    ax_err.grid(True)
    fig_err.tight_layout()

    HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
    fig_overlay.savefig(os.path.join(HERE, "day2_qv_overlay.png"), dpi=150)
    fig_err.savefig(os.path.join(HERE, "day2_error_curves.png"), dpi=150)
    
    plt.close(fig_overlay)
    plt.close(fig_err)
    
    print("\n✅ 任务完成！")
    print(f" 1. 数据表格已打印在终端上方。")
    print(f" 2. 图像已保存至: day2_qv_overlay.png 和 day2_error_curves.png")