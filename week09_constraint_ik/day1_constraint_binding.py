# 约束绑定

import numpy as np
import cvxpy as cp
import pybullet as p
import pybullet_data
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import os

# 0.参数设置
DT = 0.1  # 时间步长
U_LIM = 2.0  
N = 10  # 预测时域 控制器每次往后看10步来规划未来
QV = 1.0  # 速度前馈权重
R_W = 0.1  # 控制代价权重：越大越"心疼"用力，饱和越少（W8 的默认值）
STEPS = 200  # 总步数
SKIP = 50  # 起步跳过的步数
A = 3.0
OMEGA_LIST = [0.5, 0.75, 1.0, 1.25, 1.5]  # 频率列表 今天的扫描对象
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."  # 自动获取当前脚本所在的绝对路径，用来保存后面的图表

# 1.轨迹与MPC
def make_ref(n_steps, A, w):
    t = np.arange(n_steps + 1) * DT
    return A * np.sin(w * t), A * w * np.cos(w * t)

def mpc_track(p_now, v_now, p_ref, v_ref, N, qv, u_lim, r_w):
    a = cp.Variable(N)
    ps, vs = [p_now], [v_now]
    for k in range(N):
        ps.append(ps[k] + DT * vs[k] + (DT**2 / 2) * a[k])
        vs.append(vs[k] + DT * a[k])

    cost = sum(cp.square(ps[k] - p_ref[k]) for k in range(1, N + 1))
    if qv > 0:
        cost += sum(qv * cp.square(vs[k] - v_ref[k]) for k in range(1, N + 1))

    # 控制代价：R_W 越大，控制器越"心疼"用力，越不肯踩满油门
    cost += r_w * cp.sum_squares(a)

    # 这里把 u_lim 作为参数传进来
    cons = [a >= -u_lim, a <= u_lim]
    prob = cp.Problem(cp.Minimize(cost), cons)
    prob.solve()
    return float(a.value[0]) if prob.status == "optimal" else 0.0

# 2.跑闭环仿真
def run_closed_loop(w):
    p.connect(p.DIRECT)
    p.setGravity(0, 0, 0)
    p.setTimeStep(DT)
    
    body = p.createMultiBody(baseMass=1.0, baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1]*3), basePosition=[0,0,0])
    p.changeDynamics(body, -1, linearDamping=0.0, angularDamping=0.0) # 关掉隐藏阻尼
    
    p_ref, v_ref = make_ref(STEPS + N + 10, A, w)
    # 坑1：初速度必须是 A * w
    p.resetBasePositionAndOrientation(body, [p_ref[0], 0, 0], [0, 0, 0, 1])
    p.resetBaseVelocity(body, [v_ref[0], 0, 0], [0, 0, 0])
    
    P_actual, a_log = [], []
    
    for k in range(STEPS):
        pos, _ = p.getBasePositionAndOrientation(body)
        lin, _ = p.getBaseVelocity(body)
        p_now, v_now = pos[0], lin[0]
        
        a0 = mpc_track(p_now, v_now, p_ref[k:k+1+N], v_ref[k:k+1+N], N, QV, U_LIM, R_W)
        P_actual.append(p_now)
        a_log.append(a0)
        
        p.applyExternalForce(body, -1, [1.0 * a0, 0, 0], [pos[0], 0, 0], p.WORLD_FRAME)  # [pos[0],0,0] = 不管箱子在哪，我都推它质心
        p.stepSimulation()
        
    p.disconnect() # 坑2：每次都断开，防止串台
    return np.array(P_actual), np.array(a_log), p_ref[:STEPS]

# 3.统计与画图
if __name__ == "__main__":
    w_list, a_max_list, sat_pct_list, err_list = [], [], [], []
    
    print(f"成本函数：Qp=1.0  Qv={QV}  R_W={R_W}   限幅 U_LIM={U_LIM}   时域 N={N}")
    print()
    print(f"{'w':>5} | {'峰值加速度(A*w^2)':>15} | {'实际最大|a|':>10} | {'饱和比例':>8} | {'平均误差':>8}")
    print("-" * 65)
    
    for w in OMEGA_LIST:
        P, a_log, R_ref = run_closed_loop(w)
        
        a_arr = np.array(a_log)
        a_max = np.abs(a_arr).max()
        
        # 坑3：饱和判断容差
        sat_pct = 100.0 * np.mean(np.abs(a_arr) > U_LIM * 0.999)
        err = np.abs(P[SKIP:] - R_ref[SKIP:]).mean()
        
        w_list.append(w)
        a_max_list.append(a_max)
        sat_pct_list.append(sat_pct)
        err_list.append(err)
        
        print(f"{w:>5.2f} | {A * w**2:>15.2f} | {a_max:>10.2f} | {sat_pct:>7.1f}% | {err:>8.4f}")

    # 画图 1：误差 vs omega
    plt.figure(figsize=(8, 4))
    plt.plot(w_list, err_list, 'o-', color='r')
    plt.axvline(0.8165, color='k', linestyle='--', label='Theory Bound (0.8165)')
    plt.xlabel('Omega (rad/s)')
    plt.ylabel('Mean Tracking Error')
    plt.title('Tracking Error vs Omega')
    plt.legend()
    plt.grid(True)
    plt.savefig(os.path.join(HERE, "day1_err_vs_omega.png"), dpi=150)
    plt.close()
    
    # 画图 2：饱和比例 vs omega
    plt.figure(figsize=(8, 4))
    plt.plot(w_list, sat_pct_list, 's-', color='b')
    plt.axvline(0.8165, color='k', linestyle='--', label='Theory Bound (0.8165)')
    plt.xlabel('Omega (rad/s)')
    plt.ylabel('Saturation Percentage (%)')
    plt.title('Saturation Percentage vs Omega')
    plt.legend()
    plt.grid(True)
    plt.savefig(os.path.join(HERE, "day1_sat_vs_omega.png"), dpi=150)
    plt.close()
    
    print("\n✅ 两张图已保存！")