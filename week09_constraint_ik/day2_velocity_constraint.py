import numpy as np
import cvxpy as cp
import matplotlib.pyplot as plt
import os

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
DT = 0.1
U_LIM = 2.0
V_MAX = 1.0

# ==========================================
# Part A & B：真实的 infeasible 演示 与 nan 污染
# ==========================================
def run_infeasible_demo():
    print("=== Part A & B: infeasible 及 nan 污染演示 ===")
    
    # 构造一个必定无解的场景：初速度 3.0，限速 1.0，电机再猛也刹不住
    def mpc_step(v0, return_nan=False):
        a = cp.Variable(1) # 只解一步
        v_next = v0 + DT * a[0]
        
        # 约束：上界和下界都要有！
        cons = [a >= -U_LIM, a <= U_LIM, v_next <= V_MAX, v_next >= -V_MAX]
        prob = cp.Problem(cp.Minimize(cp.sum_squares(a)), cons)
        prob.solve()
        
        if prob.status != 'optimal':
            return np.nan if return_nan else 0.0
        return float(a.value[0])

    # 场景：初速度 3.0
    v_init = 3.0
    
    # 1. 旧写法：失败返回 0.0（静默失败）
    v_old = v_init
    a_old = mpc_step(v_old, return_nan=False)
    v_old = v_old + DT * a_old
    print(f"旧写法 (返回 0.0): 求解状态 infeasible -> 加速度 a={a_old:.2f} -> 下一步速度 v={v_old:.2f}")
    print("  ⚠️ 发现没？程序没报错，小车继续超速飞驰，你根本不知道求解器已经放弃了。")
    
    # 2. 新写法：失败返回 nan（崩溃报警）
    v_new = v_init
    a_new = mpc_step(v_new, return_nan=True)
    v_new = v_new + DT * a_new
    print(f"新写法 (返回 nan): 求解状态 infeasible -> 加速度 a={a_new} -> 下一步速度 v={v_new}")
    print("  ✅ 发现没？nan 会污染后续所有计算，立刻暴露问题！")
    print()

# ==========================================
# Part C：软约束扫描（补全了位置项和速度下界）
# ==========================================
def run_soft_constraint_sweep():
    print("=== Part C: 软约束扫描 (含位置项) ===")
    N = 10
    rho_list = [0.001, 0.01, 0.1, 1.0, 10.0, 100.0]
    
    s_max_list = []
    v_final_list = []
    
    print(f"{'rho':>8} | {'max s':>10} | {'末端 v':>10}")
    print("-" * 35)
    
    for rho in rho_list:
        a = cp.Variable(N)
        v = cp.Variable(N + 1)
        p = cp.Variable(N + 1)
        s = cp.Variable(N + 1, nonneg=True) # 松弛变量，必须 >= 0
        
        cons = [v[0] == 0.0, p[0] == 0.0] # 初始状态
        
        for k in range(N):
            cons.append(v[k+1] == v[k] + DT * a[k])
            cons.append(p[k+1] == p[k] + DT * v[k] + 0.5 * DT**2 * a[k])
            cons.append(a[k] >= -U_LIM)
            cons.append(a[k] <= U_LIM)
            
            # 软约束：上下界都要加，且都要带松弛变量 s
            cons.append(v[k+1] <= V_MAX + s[k+1])
            cons.append(v[k+1] >= -V_MAX - s[k+1])
            
        # 代价函数：补全位置项和速度项
        cost = 0
        # ⚠️ p_ref 和 v_ref 必须自洽：v_ref = 3 匀速时，p_ref 必须是 3*t。
        #    原来写 p_ref=0 + v_ref=3，两条目标互相打架，实验就不可信了。
        V_REF = 3.0
        for k in range(1, N + 1):
            cost += 1.0 * cp.square(p[k] - V_REF * k * DT)  # 位置项：跟 p_ref = 3t
            cost += 1.0 * cp.square(v[k] - V_REF)           # 速度项：跟 v_ref = 3
        cost += rho * cp.sum_squares(s)
        
        prob = cp.Problem(cp.Minimize(cost), cons)
        prob.solve()
        
        if prob.status == 'optimal':
            max_s = float(np.max(s.value))
            v_end = float(v.value[-1])
            s_max_list.append(max_s)
            v_final_list.append(v_end)
            print(f"{rho:>8.3f} | {max_s:>10.4f} | {v_end:>10.4f}")
        else:
            print(f"{rho:>8.3f} | 求解失败")
            
    # 画图
    plt.figure(figsize=(8, 4))
    plt.plot(rho_list, s_max_list, 'o-', color='orange')
    plt.xscale('log')
    plt.xlabel('Rho (Penalty for violation)')
    plt.ylabel('Max Soft Constraint Violation (s)')
    plt.title('Soft Constraint Violation vs Rho (with Position Term)')
    plt.grid(True)
    plt.savefig(os.path.join(HERE, "day2_soft_constraint_rho.png"), dpi=150)
    plt.close()
    print(f"\n✅ 图像已保存至: day2_soft_constraint_rho.png")

if __name__ == "__main__":
    run_infeasible_demo()
    run_soft_constraint_sweep()