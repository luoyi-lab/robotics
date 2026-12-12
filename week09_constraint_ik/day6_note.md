今天是W9的收官之日 不写新算法 任务是产出别人看得懂的东西
把之前大量的C++/Python代码 复杂的闭环实验 整理成文档、动图和笔记

# 第一部分 补全README的IK段

# 第二部分 录制 project_a_demo.gif
2.1 模型 —— week09_constraint_ik/arm2link.urdf
2.2 代码 day6_project_demo.py

# 第三部分 技术笔记 MPC从原理到实现.md

[上层大脑] MPC 或 在线IK 
   │  算出目标位置/速度 (q_ref)
   ▼
[底层肌肉] PID 控制器 
   │  算出实际需要施加的力矩 (tau)
   ▼
[物理世界] 电机 / PyBullet

# 第四部分 RL四要素

# 第五部分 梳理我做的简单RL项目