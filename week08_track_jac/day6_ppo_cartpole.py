import os
import numpy as np
import gymnasium as gym
import matplotlib
matplotlib.use('Agg') # WSL环境防卡死
import matplotlib.pyplot as plt

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in locals() else "."

# ==========================================
# 核心零件：记录每回合的奖励
# ==========================================
class RewardLogger(BaseCallback):
    def __init__(self):
        super().__init__()
        self.returns = []

    def _on_step(self):
        # SB3 的 info 里带 "episode" 说明这一回合结束了
        for info in self.locals.get("infos", []):
            if "episode" in info:
                self.returns.append(info["episode"]["r"])
        return True

# ==========================================
# 主程序
# ==========================================
def main():
    # 1. 创建环境
    env = gym.make("CartPole-v1")
    
    # 2. 初始化 PPO 模型
    # MlpPolicy 代表使用多层感知机（神经网络）
    model = PPO("MlpPolicy", env, n_steps=2048, batch_size=64, verbose=1, seed=0)
    # 上一行非常关键 首先召唤PPO算法 然后把神经网络确定为多层感知机 MLP 而非CNN等复杂的结构
    # env 确定滚雪球大小是2048 每次收集完这 2048 步的数据后，统一给大脑更新一次参数
    # batch_size=64：更新参数时的一口大小。这 2048 步数据不是一口气全喂进去的，而是切分成每份 64 步来学，学得更细、更稳
    # verbose=1：告诉代码：在终端里把那些 ep_rew_mean、approx_kl 打印出来给我看
    # seed=0：固定随机种子。因为强化学习充满了随机性，设成 0 可以保证你每次跑出来的结果一模一样，方便调试找 Bug
    
    # 3. 开始训练！总共跑 50000 步，并带上记录器
    logger = RewardLogger()
    print("开始训练，大约需要几十秒...")
    model.learn(total_timesteps=50000, callback=logger)
    
    # 4. 保存训练好的模型
    model.save(os.path.join(HERE, "ppo_cartpole"))
    
    # ==========================================
    # 💥 神坑 1：画图平滑处理
    # ==========================================
    print("正在生成训练曲线图...")
    plt.figure(figsize=(8, 4))
    
    # 原始曲线（极度抖动，没法看）
    # plt.plot(logger.returns, color='lightgray', label='Raw')
    
    # 【坑 1 修复】：用滑动平均（窗口20）把锯齿抹平，看整体趋势
    if len(logger.returns) >= 20:
        smoothed_returns = np.convolve(logger.returns, np.ones(20)/20, mode='valid')
        plt.plot(smoothed_returns, color='b', label='Smoothed (window=20)')
    
    plt.title("PPO Training on CartPole")
    plt.xlabel("Episodes")
    plt.ylabel("Reward")
    plt.legend()
    plt.grid(True)
    plt.savefig(os.path.join(HERE, "day6_ppo_curve.png"), dpi=150)
    plt.close()

    # ==========================================
    # 💥 神坑 2 & 3：训练后的实战测试
    # ==========================================
    print("\n开始测试 5 个回合：")
    for i in range(5):
        obs, _ = env.reset()
        steps = 0
        done = False
        
        while not done:
            # 【坑 2 修复】：必须加 deterministic=True，让它选最优动作，而不是瞎抽奖
            action, _ = model.predict(obs, deterministic=True)
            
            obs, reward, terminated, truncated, _ = env.step(action)
            steps += 1
            
            # 【坑 3 修复】：终止条件必须把 terminated（倒了）和 truncated（超时）都算上
            done = terminated or truncated
            
        print(f" 回合 {i+1}: 存活 {steps} 步")

if __name__ == "__main__":
    main()