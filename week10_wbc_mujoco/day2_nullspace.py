import numpy as np
import pybullet as p
import os

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."
URDF_PATH = os.path.join(HERE, "..", "week09_constraint_ik", "arm2link.urdf")

# ==========================================
# Part 1: tau = J^T F + PyBullet 静平衡验证
# ==========================================
def fk_2link(q):
    q1, q2 = q
    L1 = L2 = 1.0
    return np.array([
        L1*np.cos(q1) + L2*np.cos(q1+q2),
        L1*np.sin(q1) + L2*np.sin(q1+q2)
    ])

def jacobian_2link(q):
    q1, q2 = q
    L1 = L2 = 1.0
    s1, c1 = np.sin(q1), np.cos(q1)
    s12, c12 = np.sin(q1+q2), np.cos(q1+q2)
    return np.array([
        [-L1*s1 - L2*s12, -L2*s12],
        [ L1*c1 + L2*c12,  L2*c12]
    ])

def part1_tau_jtf():
    print("=== Part 1: tau = J^T F 静平衡验证 ===")
    p.connect(p.DIRECT)
    p.setGravity(0, 0, 0)
    p.setTimeStep(0.005)

    arm = p.loadURDF(URDF_PATH, useFixedBase=True)
    for j in range(2):
        p.setJointMotorControl2(arm, j, p.VELOCITY_CONTROL, force=0)

    q0 = np.array([0.5, 0.7])
    F = np.array([3.0, -2.0])

    ee = fk_2link(q0)
    J = jacobian_2link(q0)
    tau = J.T @ F

    print(f"F = {F}")
    print(f"tau = J^T F = [{tau[0]:.8f}, {tau[1]:.8f}]")

    def run_case(apply_tau):
        for j in range(2):
            p.resetJointState(arm, j, q0[j], 0.0)
        for _ in range(100):  # 跑 0.5 秒
            # 施加外力 -F 在末端世界坐标
            p.applyExternalForce(
                arm, 1,
                [-F[0], -F[1], 0],
                [ee[0], ee[1], 0],
                p.WORLD_FRAME
            )
            if apply_tau:
                p.setJointMotorControlArray(
                    arm, [0, 1], p.TORQUE_CONTROL, forces=tau
                )
            else:
                # 只加外力时，电机不出力（也不加默认阻尼）
                p.setJointMotorControlArray(
                    arm, [0, 1], p.VELOCITY_CONTROL, forces=[0.0, 0.0]
                )
            p.stepSimulation()

        q_after = np.array([p.getJointState(arm, j)[0] for j in range(2)])
        drift = np.linalg.norm(q_after - q0)
        return drift, q_after

    drift_no_tau, _ = run_case(False)
    drift_with_tau, _ = run_case(True)

    print(f"只加外力 F，不加力矩: 漂移 = {drift_no_tau:.3e}")
    print(f"外力 F + 关节力矩 tau = J^T F: 漂移 = {drift_with_tau:.3e}")
    print("验证标准: ② 漂移 < 1e-6, 且 ① 漂移 >> 0\n")

    p.disconnect()


# ==========================================
# Part 2: 三连杆零空间投影
# ==========================================
def fk_3link(q, L):
    q1, q2, q3 = q
    c1, s1 = np.cos(q1), np.sin(q1)
    c12, s12 = np.cos(q1+q2), np.sin(q1+q2)
    c123, s123 = np.cos(q1+q2+q3), np.sin(q1+q2+q3)
    x = L[0]*c1 + L[1]*c12 + L[2]*c123
    y = L[0]*s1 + L[1]*s12 + L[2]*s123
    return np.array([x, y])

def jacobian_3link(q, L):
    q1, q2, q3 = q
    s1, c1 = np.sin(q1), np.cos(q1)
    s12, c12 = np.sin(q1+q2), np.cos(q1+q2)
    s123, c123 = np.sin(q1+q2+q3), np.cos(q1+q2+q3)
    return np.array([
        [-L[0]*s1 - L[1]*s12 - L[2]*s123,
         -L[1]*s12 - L[2]*s123,
         -L[2]*s123],
        [ L[0]*c1 + L[1]*c12 + L[2]*c123,
          L[1]*c12 + L[2]*c123,
          L[2]*c123]
    ])

def part2_nullspace():
    print("=== Part 2: 三连杆零空间投影 ===")
    L = np.array([1.0, 0.8, 0.6])
    target = np.array([0.8, 0.6])
    q0 = np.array([0.2, -0.5, 1.2])
    q_comfort = np.array([np.pi/4, np.pi/3, np.pi/4])
    K, k2, dt, steps = 2.0, 1.0, 0.005, 2000

    def run(mode):
        q = q0.copy()
        for _ in range(steps):
            J = jacobian_3link(q, L)
            # 右伪逆 J^+ = J^T (J J^T)^-1
            J_pinv = J.T @ np.linalg.inv(J @ J.T)
            # 零空间投影 N = I - J^+ J
            N = np.eye(3) - J_pinv @ J

            x_des = K * (target - fk_3link(q, L))
            q_second = k2 * (q_comfort - q)

            if mode == "A":
                dq = J_pinv @ x_des
            elif mode == "B":
                dq = J_pinv @ x_des + q_second
            elif mode == "C":
                dq = J_pinv @ x_des + N @ q_second
            else:
                raise ValueError

            q = q + dq * dt

        ee = fk_3link(q, L)
        err = np.linalg.norm(target - ee)
        dist_comfort = np.linalg.norm(q - q_comfort)
        return err, dist_comfort, J, N

    # 验证 J*N = 0
    _, _, J0, N0 = run("A")
    print(f"max |J·N| = {np.max(np.abs(J0 @ N0)):.2e} (标准 < 1e-15)")

    print(f"{'写法':<20} | {'末端误差':>12} | {'||q-q_comfort||':>15}")
    print("-" * 55)
    for mode, name in [("A", "A 只主任务"), ("B", "B 加权相加"), ("C", "C 零空间投影")]:
        err, dc, _, _ = run(mode)
        print(f"{name:<18} | {err:>12.2e} | {dc:>15.2f}")

    print("\n结论：")
    print("- B 破坏主任务（末端误差极大）")
    print("- C 末端误差与 A 同量级，且舒适度距离比 A 小（次任务只在零空间干活）")


if __name__ == "__main__":
    part1_tau_jtf()
    part2_nullspace()