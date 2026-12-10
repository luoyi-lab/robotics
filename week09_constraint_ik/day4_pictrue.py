import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import os

# Part A 的 10 个随机种子 × 每个 100 组，取平均
# （旧数据是单种子 42 跑的，λ=0.1 那个 95% 是单次抽样的运气，已作废）
lambdas = [0, 0.0001, 0.001, 0.01, 0.1, 1.0]
success_rates = [91.5, 91.7, 92.1, 91.2, 89.7, 85.0]
avg_iters = [8.3, 8.2, 8.3, 8.5, 11.4, 82.4]

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."

# log 轴画不了 0，把 λ=0 挪到 1e-5 的位置（图注里说明）
plot_lambdas = [1e-5 if x == 0 else x for x in lambdas]

fig, ax1 = plt.subplots(figsize=(8, 5))

# 画收敛率
color = 'tab:red'
ax1.set_xlabel('Lambda (log scale; lambda=0 plotted at 1e-5)')
ax1.set_ylabel('Convergence Rate (%)', color=color)
ax1.plot(plot_lambdas, success_rates, 'o-', color=color, label='Convergence Rate')
ax1.tick_params(axis='y', labelcolor=color)
ax1.set_xscale('log')
ax1.set_xlim(1e-5, 2.0)

# 画迭代次数（双 Y 轴）
ax2 = ax1.twinx()
color = 'tab:blue'
ax2.set_ylabel('Avg Iterations', color=color)
ax2.plot(plot_lambdas, avg_iters, 's--', color=color, label='Avg Iterations')
ax2.tick_params(axis='y', labelcolor=color)

plt.title('DLS: Lambda Trade-off (Convergence vs Iterations)')
fig.tight_layout()
plt.savefig(os.path.join(HERE, "day4_lambda_tradeoff.png"), dpi=150)
print("✅ 图像已保存至: day4_lambda_tradeoff.png")