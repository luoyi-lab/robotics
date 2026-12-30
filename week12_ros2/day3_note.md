今天做C++节点：PID 控制循环 / 轨迹插补。昨天是 Python 节点（ament_python）；今天用 C++ 写一个包 ros2_cpp_pid（ament_cmake），核心节点 pid_node：

500 Hz 跑 PID；
订阅 /joint_ref（来自昨天的 traj_pub）；
订阅 /waypoints（Float64MultiArray）做线性轨迹插补；
发布 /joint_cmd（力矩 τ）和 /joint_state（假被控对象角度 q）；
内置一个单关节假被控对象做闭环：Jq¨=τ−bq˙，欧拉积分

# 要完成的四件事情
	做什么	                                                 产物（week12_ros2/ros2_ws/src/ros2_cpp_pid/）
1	建 ament_cmake 包 ros2_cpp_pid	                                               CMakeLists.txt、package.xml
2	src/pid_node.cpp：订阅 /joint_ref → 500 Hz PID → 发 /joint_cmd + 内置假被控对象	        src/pid_node.cpp
3	轨迹插补：订阅 /waypoints（Float64MultiArray）→ 线性插值出 q_ref	                       同上
4	笔记	                                                                   week12_ros2/day3_note.md


数据流：
 traj_pub（D2）── /joint_ref (Float64) ──┐
                                          ▼
 /waypoints (Float64MultiArray) ──►  pid_node  ── /joint_cmd (Float64, τ) ──►（D4 的 sim_node 来接）
                                      500 Hz  
                                    ▲   └── /joint_state (Float64, q) ──►
                                        │  
                                        └── q, q̇  ← 今天内置「假被控对象」

# 第二部分 pid_node.cpp

| 项 | 内容 |
| :--- | :--- |
| 订阅 | `/joint_ref`（Float64，来自 traj_pub）；`/waypoints`（Float64MultiArray） |
| 定时器 | 2 ms → **500 Hz** |
| 控制 | `e = q_ref − q`；`τ = Kp·e + Kd·ė + Ki·∫e`；clamp ±tau_max |
| 假被控对象 | `J·q̈ = τ − b·q̇`，J=0.01、b=0.05，欧拉积分 dt=0.002 |
| 发布 | `/joint_cmd`（τ）、`/joint_state`（q） |
| 轨迹插补 | 收到 waypoints → 每段 `seg_time`（1 s）线性插值 → 走完 hold 最后一点 |
| 打印 | 每 500 拍（1 s）打 `e_rms` / `e_max` |
| 参数 | kp 20 / kd 0.6 / ki 0 / tau_max 5 / J 0.01 / b 0.05 / seg_time 1.0 |

- 线性插值：`i = floor(t/seg_time); s = t/seg_time − i; q_ref = p[i] + (p[i+1] − p[i])·s`
  （`[0.0, 0.5, 0.0]`：0→0.5 用 1 s，0.5→0 用 1 s，之后 hold 0）
- `CMakeLists.txt` 要加的三段（加在 `if(BUILD_TESTING)` 之前）：

  ```cmake
  set(Python3_EXECUTABLE "/usr/bin/python3")     # ⚠️ 见总结里的坑 3
  add_executable(pid_node src/pid_node.cpp)
  target_link_libraries(pid_node PUBLIC rclcpp::rclcpp std_msgs::std_msgs)
  install(TARGETS pid_node DESTINATION lib/${PROJECT_NAME})
  ```

  （`ament_target_dependencies` 在 Lyrical 里已经没有了）

# 第三部分 验证

| 检查 | 实测 |
|---|---|
| `colcon build --packages-select ros2_cpp_pid` | `Finished [12.9s]`，无 warning |
| `ros2 topic hz /joint_cmd` | **500.172** |
| 50 Hz 正弦跟踪（traj_pub） | e_rms **1.74e-2**，e_max **4.30e-2** rad |
| `traj_pub --ros-args -p rate_hz:=500.0` | e_rms **3.27e-3**，e_max **5.0e-3** rad |
| waypoints `[0, 0.5, 0]` | q: 0 → 0.5（max **0.5014**）→ 0，hold 0 |
| 示例值 | `/joint_cmd` ≈ −0.174；`/joint_state` ≈ −0.360；`kp` 20.0 |

# 第四部分 总结

- 今天：C++ 包 `ros2_cpp_pid` + `pid_node.cpp`（500 Hz PID + `/waypoints` 线性插值 + 假被控对象）
- 验证：`/joint_cmd` 500.172 Hz；e_rms 1.74e-2（50 Hz 参考）/ 3.27e-3（500 Hz）；waypoints 0→0.5→0
- 踩的坑：
  1. `CMakeLists.txt` 缺 `add_executable` / `install` → 没有可执行文件，`ros2 run` 找不到
  2. `ament_target_dependencies` 在 Lyrical 已移除 → `target_link_libraries(pid_node PUBLIC rclcpp::rclcpp std_msgs::std_msgs)`
  3. FindPython3 抓到 `~/.local/bin/python3.11`（uv 的，没 catkin_pkg）→ `No module named catkin_pkg` → `set(Python3_EXECUTABLE "/usr/bin/python3")` 要写在 `find_package(ament_cmake)` **之前**
  4. `on_ref()` 里 `wp_hold_ = false` → traj_pub 还在发时，waypoint 插值完 ≤20 ms 就被 `/joint_ref` 拉回正弦 → 测 waypoints 时先停 traj_pub
  5. 50 Hz 参考时 e_rms 1.74e-2 不是 PID 不行 → 是 `/joint_ref` 零阶保持（≤20 ms 滞后）；`rate_hz:=500` → 3.27e-3
- 产出：`ros2_cpp_pid`（CMakeLists.txt、package.xml、src/pid_node.cpp）、`day3_note.md`
- 下一步：**W12 Day 4** · 12/31 周四 · Python 节点 `mpc_node` + `sim_node`（MuJoCo）→ 三节点闭环

