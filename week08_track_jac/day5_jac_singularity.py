import numpy as np
import matplotlib
matplotlib.use('Agg')  # WSL环境防卡死
import matplotlib.pyplot as plt
import os

# ==========================================
# 雅可比矩阵函数
# ==========================================
def jacobian2link(theta1, theta2, L1, L2):
    s1 = np.sin(theta1)
    c1 = np.cos(theta1)
    s12 = np.sin(theta1 + theta2)
    c12 = np.cos(theta1 + theta2)
    
    J = np.zeros((2, 2))
    J[0, 0] = -L1 * s1 - L2 * s12
    J[0, 1] = -L2 * s12
    J[1, 0] = L1 * c1 + L2 * c12
    J[1, 1] = L2 * c12
    return J

# ==========================================
# 3.1 画 det(J) 曲线
# ==========================================
def plot_det_curve():
    print("--- 3.1 绘制 det(J) 曲线 ---")
    theta1 = 0.3
    L1 = L2 = 1.0
    
    # 生成 theta2 的数组：从 -pi 到 pi，2000个点
    theta2_array = np.linspace(-np.pi, np.pi, 2000)
    
    # 计算对应的行列式
    det_array = []
    for t2 in theta2_array:
        J = jacobian2link(theta1, t2, L1, L2)
        det_array.append(np.linalg.det(J))
    det_array = np.array(det_array)
    
    # 画图
    plt.figure(figsize=(8, 4))
    plt.plot(theta2_array, det_array, color='b', label='det(J)')
    plt.axhline(0, color='k', linestyle='--', linewidth=1)
    
    # 标出零点
    plt.axvline(0,      color='r',      linestyle=':', label='theta2 = 0 (straight)')
    plt.axvline(np.pi,  color='orange', linestyle=':', label='theta2 = pi (folded)')
    plt.axvline(-np.pi, color='orange', linestyle=':')
    
    plt.title('Jacobian Determinant vs Theta2 (Theta1=0.3, L1=L2=1)')
    plt.xlabel('Theta2 (rad)')
    plt.ylabel('det(J)')
    plt.legend()
    plt.grid(True)
    
    # 保存图片
    HERE = os.path.dirname(os.path.abspath(__file__))
    save_path = os.path.join(HERE, "day5_det_curve.png")
    plt.savefig(save_path, dpi=150)
    plt.close()
    print(f"✅ 曲线图已保存至: {save_path}\n")


# ==========================================
# 3.2 打印放大倍数表
# ==========================================
def print_amplification_table():
    print("--- 3.2 打印放大倍数表 ---")
    theta1 = 0.3
    L1 = L2 = 1.0
    dx = np.array([0.001, 0.0]) # 末端想往前挪 1 毫米
    
    # 要测试的 theta2 序列
    theta2_list = [1.0, 0.5, 0.1, 0.01, 1e-3, 1e-4, 1e-5]
    
    print(f"{'Theta2':>8} | {'关节变化量范数':>15} | {'放大倍数':>12}")
    print("-" * 45)
    
    for t2 in theta2_list:
        J = jacobian2link(theta1, t2, L1, L2)
        
        # 用 solve 解方程，千万别用 inv
        # 计算 dq = J^-1 * dx
        try:
            dq = np.linalg.solve(J, dx)
            amp = np.linalg.norm(dq) / np.linalg.norm(dx)
            print(f"{t2:>8.1e} | {np.linalg.norm(dq):>15.4f} | {amp:>12.1f} 倍")
        except np.linalg.LinAlgError:
            print(f"{t2:>8.1e} | 矩阵奇异，无法求解")
    print()


# ==========================================
# 3.3 随机验证 det(J) = L1 * L2 * sin(theta2)
# ==========================================
def random_validation():
    print("--- 3.3 随机验证公式 ---")
    max_error = 0.0
    n_tests = 100
    
    for _ in range(n_tests):
        # 随机生成参数
        theta1 = np.random.uniform(-3, 3)
        theta2 = np.random.uniform(-3, 3)
        L1 = np.random.uniform(0.3, 2.0)
        L2 = np.random.uniform(0.3, 2.0)
        
        # 数值计算行列式
        J = jacobian2link(theta1, theta2, L1, L2)
        det_numeric = np.linalg.det(J)
        
        # 解析公式计算
        det_formula = L1 * L2 * np.sin(theta2)
        
        # 计算误差
        error = abs(det_numeric - det_formula)
        if error > max_error:
            max_error = error
            
    print(f"跑了 {n_tests} 组随机数，最大误差: {max_error:.2e}")
    if max_error < 1e-12:
        print("✅ 验证通过：det(J) = L1 * L2 * sin(theta2) 完全一致！\n")
    else:
        print("❌ 验证失败：公式推导有问题！\n")


if __name__ == "__main__":
    plot_det_curve()
    print_amplification_table()
    random_validation()