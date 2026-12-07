import numpy as np
import cvxpy as cp
import pybullet as p
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import os

# ==========================================
# 0. 参数设置
# ==========================================
DT = 0.1
U_LIM = 2.0
N = 10
QV = 1.0
STEPS = 200
SKIP = 50
A = 3.0
OMEGA = 1.0  # 固定频率
R_W_LIST = [0.0, 0.001, 0.01, 0.03, 0.1, 0.3, 1.0] # 扫描 R_W
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."

# ==========================================
# 1. 轨迹与 MPC
# ==========================================
def make_ref(n_steps, A, w):
    t = np.arange(n_steps + 1) * DT
    return A * np.sin(w * t), A * w * np.cos(w * t)

def mpc_track(p_now, v_now, p_ref, v_ref, N, qv, u_lim, r_w):
    a = cp.Variable(N)
    ps, vs = [p_now], [v_now]
    for k in range(N):
        ps.append(ps[k] + DT * vs[k] + (DT**2 / 2) * a[k])
        vs.append(vs[k] + DT * a[k])
    
    # 代价函数：位置误差 + 速度误差 + 控制量惩罚 (R_W 发挥作用的地方)
    cost = sum(cp.square(ps[k] - p_ref[k]) for k in range(1, N + 1))
    if qv > 0:
        cost += sum(qv * cp.square(vs[k] - v_ref[k]) for k in range(1, N + 1))
    
    # 核心：R_W 越大，控制器越“心疼”用力，越不愿意踩大油门
    cost += r_w * cp.sum_squares(a) 
    
    cons = [a >= -u_lim, a <= u_lim]
    prob = cp.Problem(cp.Minimize(cost), cons)
    prob.solve()
    return float(a.value[0]) if prob.status == "optimal" else 0.0

# ==========================================
# 2. 跑闭环仿真
# ==========================================
def run_closed_loop(w, r_w):
    p.connect(p.DIRECT)
    p.setGravity(0, 0, 0)
    p.setTimeStep(DT)
    
    body = p.createMultiBody(baseMass=1.0, baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1]*3), basePosition=[0,0,0])
    p.changeDynamics(body, -1, linearDamping=0.0, angularDamping=0.0)
    
    p_ref, v_ref = make_ref(STEPS + N + 10, A, w)
    p.resetBasePositionAndOrientation(body, [p_ref[0], 0, 0], [0, 0, 0, 1])
    p.resetBaseVelocity(body, [v_ref[0], 0, 0], [0, 0, 0])
    
    P_actual, a_log = [], []
    
    for k in range(STEPS):
        pos, _ = p.getBasePositionAndOrientation(body)
        lin, _ = p.getBaseVelocity(body)
        p_now, v_now = pos[0], lin[0]
        
        a0 = mpc_track(p_now, v_now, p_ref[k:k+1+N], v_ref[k:k+1+N], N, QV, U_LIM, r_w)
        P_actual.append(p_now)
        a_log.append(a0)
        
        p.applyExternalForce(body, -1, [1.0 * a0, 0, 0], [pos[0], 0, 0], p.WORLD_FRAME)
        p.stepSimulation()
        
    p.disconnect()
    return np.array(P_actual), np.array(a_log), p_ref[:STEPS]

# ==========================================
# 3. 执行扫描并画图
# ==========================================
if __name__ == "__main__":
    rw_list, sat_list, err_list = [], [], []
    
    print(f"{'R_W':>5} | {'实际最大|a|':>10} | {'饱和比例':>8} | {'平均误差':>8}")
    print("-" * 50)
    
    for r_w in R_W_LIST:
        P, a_log, R_ref = run_closed_loop(OMEGA, r_w)
        
        a_max = np.abs(a_log).max()
        sat_pct = 100.0 * np.mean(np.abs(a_log) > U_LIM * 0.999)
        err = np.abs(P[SKIP:] - R_ref[SKIP:]).mean()
        
        rw_list.append(r_w)
        sat_list.append(sat_pct)
        err_list.append(err)
        
        print(f"{r_w:>5.2f} | {a_max:>10.2f} | {sat_pct:>7.1f}% | {err:>8.4f}")

    # 画图：R_W vs 饱和比例
    plt.figure(figsize=(8, 4))
    plt.plot(rw_list, sat_list, 'o-', color='purple', linewidth=2)
    plt.xlabel('R_W (Control Penalty Weight)')
    plt.ylabel('Saturation Percentage (%)')
    plt.title(f'Saturation vs R_W (A={A}, Omega={OMEGA})')
    plt.xscale('symlog')
    plt.grid(True)
    plt.savefig(os.path.join(HERE, "day1_sat_vs_rw.png"), dpi=150)
    plt.close()
    
    print("\n✅ 图像已保存至 day1_sat_vs_rw.png")