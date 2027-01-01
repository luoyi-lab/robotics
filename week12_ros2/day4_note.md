今天做python节点：MPC 高层规划 + 仿真交互 → 三节点闭环
昨天 C++ pid_node 内部塞了一个“假被控对象”；今天把它拆掉，换成真正独立的 Python MuJoCo 仿真节点 sim_node + 高层规划节点 mpc_node，三个节点通过 ROS 2 话题连成完整闭环

# 第一部分 三节点架构与数据流
mpc_node (Python, 20 Hz)
   │ 发布 /joint_ref  (std_msgs/Float64MultiArray, 2 个目标角)
   ▼
pid_node (C++, 500 Hz)
   │ 发布 /joint_cmd  (std_msgs/Float64MultiArray, 2 个力矩 τ)
   ▼
sim_node (Python, MuJoCo)
   │ 发布 /joint_state (sensor_msgs/JointState, 500 Hz, position/velocity/name)
   │   （原计划 50 Hz → 反馈延迟 20 ms 会让 PID 振，改成每步都发 500 Hz，见第四部分坑 1）
   ▼
   ├──▶ pid_node 订阅（做反馈）
   └──▶ mpc_node 订阅（可读 q 做反馈）

分工：
C++ pid_node：500 Hz 热路径，低延迟 PID，发关节力矩；

Python mpc_node：20 Hz 高层参考生成（今天先发正弦，名字叫 mpc，不要求真写 MPC）；

Python sim_node：MuJoCo 单腿 2 hinge 仿真，订阅力矩、步进物理、发关节状态。

# 第二部分 建包与各节点代码

## 1. 建 Python 包 ros2_py_sim

```bash
cd ~/robotics/week12_ros2/ros2_ws/src
ros2 pkg create --build-type ament_python ros2_py_sim --dependencies rclpy std_msgs sensor_msgs
```

```
ros2_py_sim/
├── ros2_py_sim/
│   ├── mpc_node.py
│   ├── sim_node.py
│   └── single_leg.xml        ← W11 单腿 XML 精简版（2 hinge：FL_hip / FL_knee）
├── launch/sim_demo.launch.py
└── setup.py
```

`setup.py` 改三处：`console_scripts` 加 `mpc_node = ros2_py_sim.mpc_node:main`、`sim_node = ros2_py_sim.sim_node:main`；
`data_files` 加 `('share/' + package_name + '/launch', glob('launch/*.launch.py'))`；
`package_data={'': ['py.typed'], 'ros2_py_sim': ['single_leg.xml']}`
（`package.xml` 的依赖来自 `--dependencies rclpy std_msgs sensor_msgs`）

## 2. sim_node.py（MuJoCo 仿真节点）

- 载入 `single_leg.xml`：`mujoco.MjModel.from_xml_path(os.path.join(os.path.dirname(__file__), 'single_leg.xml'))`；`nq=2、nu=2、dt=0.002`
- 订阅 `/joint_cmd`（Float64MultiArray）→ `data.ctrl[:] = tau`
- 2 ms 定时器（500 Hz）→ `mj_step` 一步 → **每步**发 `/joint_state`：
  - `position = [qpos[0], qpos[1]]`、`velocity = [qvel[0], qvel[1]]`
  - `name = ['FL_hip', 'FL_knee']`、`header.stamp = now`

## 3. mpc_node.py（高层规划，20 Hz）

- 20 Hz 定时器 → 发 `/joint_ref`（Float64MultiArray）：`q1 = 0.30·sin(2π·0.25·t)`、`q2 = 0.20·sin(2π·0.25·t)`
- 订阅 `/joint_state`（存 q；目前没参与控制）
- 参数：amplitude1 0.30 / amplitude2 0.20 / freq 0.25 / rate_hz 20.0

## 4. 修改 ros2_cpp_pid/src/pid_node.cpp（1 关节 → 2 关节；假被控对象 → 真反馈）

- 订阅 `/joint_ref`（Float64MultiArray）→ `q_ref[2]`
- 订阅 `/joint_state`（JointState）→ `q[2]`
- **删掉**内置假被控对象、**删掉**自己发 `/joint_state`
- 每 2 ms 两关节各算一套 PID：`e = q_ref − q`；`de = (e − e_prev)/dt`；`I += e·dt`；`τ = kp·e + kd·de + ki·I`；clamp ±tau_max
- 发 `/joint_cmd`（Float64MultiArray: `[τ1, τ2]`）
- 参数：**kp 10 / kd 0.5 / ki 10 / tau_max 20**；每 1 s 打两个关节的 `e_rms` / `e_max`
- 依赖：`package.xml` 加 `<depend>sensor_msgs</depend>`；`CMakeLists.txt` 加 `find_package(sensor_msgs REQUIRED)` +
  `target_link_libraries(pid_node PUBLIC rclcpp::rclcpp std_msgs::std_msgs sensor_msgs::sensor_msgs)`

## 5. sim_demo.launch.py（一条命令起三个节点）

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='ros2_py_sim', executable='mpc_node', name='mpc_node', output='screen'),
        Node(package='ros2_cpp_pid', executable='pid_node', name='pid_node', output='screen'),
        Node(package='ros2_py_sim', executable='sim_node', name='sim_node', output='screen'),
    ])
```

跑：`ros2 launch ros2_py_sim sim_demo.launch.py`

# 第三部分 验证

| 检查 | 实测 |
|---|---|
| `ros2 node list` | `/mpc_node`、`/pid_node`、`/sim_node` |
| `ros2 topic hz /joint_ref` | **20.000** |
| `ros2 topic hz /joint_cmd` | **500.224** |
| `ros2 topic hz /joint_state` | **500.402** |
| e_rms（kp 10 / kd 0.5 / ki 10） | **[2.2e-2, 7.1e-3]** rad；e_max [3.8e-2, 1.8e-2] |
| e_rms（kp 5 / kd 0.3 / ki 5） | [4.0e-2, 1.2e-2] rad |
| `ros2 topic echo /joint_state --once` | position ≈ `[-0.24, -0.18]`，name `[FL_hip, FL_knee]` |

# 第四部分 踩的坑

1. **`/joint_state` 发 50 Hz → PID 振**：按原计划每 10 步发一次（50 Hz）→ 反馈延迟 20 ms → e_rms 冲到 **0.38 / 2.1 rad**；
   改成**每步都发（500 Hz）** → 回到 2.2e-2 / 7e-3
2. **系统 python 没有 mujoco**：`/usr/bin/python3`（3.14）没有 mujoco 也没有 pip；venv（3.11）有 mujoco 但没有 rclpy
   → `uv pip install --python /usr/bin/python3 --target ~/.local/lib/python3.14/site-packages mujoco`
   → `/usr/bin/python3 -c "import mujoco"` OK（mujoco 4.2.0）
3. pid_node 新增订阅 `/joint_state` → `package.xml` 加 `sensor_msgs`、CMakeLists 加 `find_package(sensor_msgs REQUIRED)` + `sensor_msgs::sensor_msgs`（否则编不过）
4. `single_leg.xml` 放 `ros2_py_sim/ros2_py_sim/`（Python 模块目录）→ `setup.py` 的 `package_data` 加 `'ros2_py_sim': ['single_leg.xml']`；sim_node 用 `os.path.dirname(__file__)` 找
5. `ros2_py_sim` 的 `.py` 要放 `ros2_py_sim/ros2_py_sim/`，launch 放 `launch/`，`setup.py` 加 `mpc_node` / `sim_node` 两条 console_scripts + launch 的 data_files
6. 别在错的目录 `colcon build`（在 `week12_ros2` 下 build 会把 build/install/log 建到错的地方）→ 要在 `ros2_ws` 下 build
7. 跑 `ros2 topic hz` / `echo` 时 e_rms 偶尔有 spike（CPU 抢占、timer 延迟）—— 正常

# 第五部分 总结

- 三节点闭环：mpc_node(20 Hz) → `/joint_ref` → pid_node(C++ 500 Hz) → `/joint_cmd` → sim_node(MuJoCo 500 Hz) → `/joint_state` → 回去
- 验证：20 / 500 / 500 Hz；e_rms **[2.2e-2, 7.1e-3]** rad（kp 10 / kd 0.5 / ki 10）；e_max [3.8e-2, 1.8e-2]
- 分工：**C++ = 500 Hz PID 热路径；Python = 20 Hz 高层规划 + MuJoCo 仿真**
- 产出：`ros2_py_sim`（`mpc_node.py` / `sim_node.py` / `single_leg.xml` / `launch/sim_demo.launch.py`）、`pid_node.cpp`（2 关节版）、`day4_note.md`
- 下一步：**W12 Day 5** · 01/01 周五 · 简历定稿 + 目标公司