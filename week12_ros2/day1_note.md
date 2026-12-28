今天是环境安装日：ROS2安装 + talker/listener 

# 第一部分 ROS2是啥 今天验证的是啥
ROS2不是编程语言，也不是操作系统内核，它是机器人软件框架和中间件

操作系统：管 CPU、内存、文件、网卡（如 Ubuntu Linux）。
编程语言：写逻辑的工具（Python、C++）。
ROS 2：跑在 Linux 之上、由 Python/C++ 库组成的一套“机器人程序通信与组织框架”。

目前学会的Python和C++，能写控制算法，能调MuJoCo，但基本上都是单脚本、单进程
day3_stand.py:
  读状态 → 解 QP → 发力矩 → mj_step → 循环

W11 里所有东西挤在一个 Python 文件里，变量直接共享。
到了真实机器人上就不行了：

相机驱动可能是 C++ 独立进程；
IMU 驱动是另一个进程；
路径规划可能是 Python 脚本；
WBC 控制器要求 C++ 实时运行；
可视化/记录用 Python；
它们可能运行在不同 CPU 核、甚至不同电脑上。
这些独立进程怎么互相传传感器、目标、力矩、状态？
如果自己写 socket、共享内存、序列化，会非常痛苦。ROS 2 就是解决这个问题的。

用已经做过的东西对比：单脚本 vs ROS 2
现在的写法（W11）

一个进程里：
data = read_sensor()
tau = solve_wbc(data.qpos, data.qvel)
apply_torque(tau)
mujoco.mj_step(model, data)
所有模块强耦合在同一个循环里，同一门语言，共享内存。

ROS 2 的分工写法
text
[传感器节点] --发布 /joint_states--> [WBC 控制器节点] --发布 /motor_torque--> [电机驱动节点]
       ▲                                   │
       └──────── 订阅 /robot_state ◄───────┘

每个方框是一个独立程序（Node/节点）
节点之间不直接调用函数，也不共享变量，而是通过 Topic / Service 传递消息（Message）
语言可以不同：传感器节点 C++，控制器节点 C++，监控节点 Python，互相完全兼容

每个介绍：
1.Node（节点）
一个独立运行的机器人模块进程

例如：
talker 节点：负责发布消息；
listener 节点：负责接收消息；

将来你的四足系统可能是：
imu_node
joint_state_node
wbc_controller_node
trot_gait_node
logger_node

每个节点可以独立启动、停止、崩溃，互不拖死

2.Topic（话题）：异步发布/订阅总线
Topic 是一个带名字的数据通道，发布者（Publisher）往里发，订阅者（Subscriber）从里面收。

特点：
发布者不知道谁在听；订阅者也不需要知道谁在发。
多对多：多个节点可同时发/收同一个 topic。
异步：发完就走，不等待回复。
连续流式数据最适合 Topic：传感器、关节状态、力矩指令、速度指令。

今天例子：
demo_nodes_cpp talker 创建发布者，周期往 /chatter 发字符串 Hello World: N；
demo_nodes_py listener 创建订阅者，订阅 /chatter，每收到一条就打印 I heard: [...]。

这里：

/chatter 是 Topic 名；
传输内容是 ROS 2 Message（如 std_msgs/msg/String）；

两个节点甚至不同语言，但通过 DDS 通信。

3.Service（服务）：同步请求/响应
和 Topic 不同：

客户端发一个 Request，服务端处理，返回一个 Response。
一般用于一次性操作：切换模式、触发标定、查询参数、复位。

例子：
/reset_odometry：请求清零里程计，返回成功/失败；
/set_controller_mode：请求切换 WBC/PD，返回当前模式。

它不适合高频连续数据流，因为会阻塞等待。
（再往后还会遇到 Action：长时间任务，支持中途反馈和取消，如“走到某点”；它建立在 Topic + Service 之上。）

4.DDS：底层通信协议
ROS 2 底层默认用 DDS（Data Distribution Service） 做节点发现和数据传输。

关键点：
没有中心 master。ROS 1 有 roscore，挂了全系统挂；ROS 2 用 DDS 动态发现，节点自己找到彼此。
支持同机进程、跨机器通信。
支持 QoS 配置：可靠性、队列深度、截止时间、历史记录等。
自动序列化/反序列化消息，屏蔽语言差异。

在 ROS 2 里 Python 和 C++ 怎么用
ROS 2 提供两套官方客户端库：
C++：rclcpp
用于实时控制、高性能节点；
WBC/MPC 控制器通常用 C++ 写；
通过 ament_cmake、colcon 编译。

Python：rclpy
用于快速原型、脚本、可视化、数据处理、强化学习推理等；
通过 ament_python / setuptools 打包。
它们使用同一套底层 DDS 和消息定义，所以 C++ talker 发的消息，Python listener 能直接收，反之亦然。


今天的验证：


ROS 2 系统
├── 功能包 demo_nodes_cpp
│   └── 可执行文件 talker
│       └── 运行时节点 talker（Publisher → /chatter）
└── 功能包 demo_nodes_py
    └── 可执行文件 listener
        └── 运行时节点 listener（Subscriber ← /chatter）

两个终端 = 两个独立进程；
两个进程 = 两个 ROS 2 节点；
节点之间 = 通过 Topic /chatter 的 Pub/Sub 通信；
这个最小 demo 验证了 C++/Python 节点能跨语言、跨进程在 DDS 上正常通信。

一句话：今天开的两个终端里，分别运行了一个 ROS 2 节点：C++ 的 talker 发布节点和 Python 的 listener 订阅节点；它们通过 /chatter 话题通信，属于 ROS 2 最小 pub/sub  (Publisher) (Subscriber) 演示

# 第二部分 验证

## 环境（2026-12-28 装好）

- ROS 2 **Lyrical Luth**（Ubuntu 26.04 原生）：`ros-lyrical-desktop` + `ros-dev-tools` + `ros-lyrical-rmw-cyclonedds-cpp`
- `ros2 pkg list | wc -l` → 288
- `~/.bashrc` 末尾：
  ```
  source /opt/ros/lyrical/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  ```
- `echo $ROS_DISTRO` → `lyrical`；`echo $RMW_IMPLEMENTATION` → `rmw_cyclonedds_cpp`

## 验证 1 · ros2 doctor

```
$ ros2 doctor
... UserWarning: Subscriber without publisher detected on /chatter.
All 5 checks passed
```

（warning 是因为当时 talker 已经停了，只看到 listener 订阅者 → 不影响）

## 验证 2 · talker ↔ listener

终端 1：

```
$ ros2 run demo_nodes_cpp talker
[INFO] [1798446742.257368040] [talker]: Publishing: 'Hello World: 72'
[INFO] [1798446743.257345821] [talker]: Publishing: 'Hello World: 73'
[INFO] [1798446744.257366632] [talker]: Publishing: 'Hello World: 74'
```

终端 2：

```
$ ros2 run demo_nodes_py listener
[INFO] [1798446742.258323152] [listener]: I heard: [Hello World: 72]
[INFO] [1798446743.258097232] [listener]: I heard: [Hello World: 73]
[INFO] [1798446744.258091289] [listener]: I heard: [Hello World: 74]
```

## 验证 3 · topic list / echo

```
$ ros2 topic list
/chatter
/parameter_events
/rosout

$ ros2 topic echo /chatter --once
data: 'Hello World: 106'
---
```

## 通过标准

- [x] listener 端不断打出 `I heard: [Hello World: N]`
- [x] `ros2 topic list` 里看到 `/chatter`
- [x] `ros2 topic echo /chatter --once` 有输出
- [x] `ros2 doctor` 没有致命 error（all 5 checks passed）

## ⚠️ 踩的坑

1. **Fast DDS 在这台 WSL 里发现不了节点**：talker 在发，但 `ros2 topic list` 只有 `/parameter_events` `/rosout`，listener 收不到
   - 试过：`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` ❌；FastDDS 白名单 127.0.0.1 的 XML profile（`~/.fastdds_loopback.xml`）❌
   - 解法：换 RMW → `ros-lyrical-rmw-cyclonedds-cpp` + `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` ✅
2. **apt 源慢**：官方 packages.ros.org ~150 kB/s → 换 USTC 镜像（`ubuntu.sources` + `ros2.sources`）~10 MB/s；
   `ros2.sources` 的 `deb-src` 要去掉（USTC 没 source 包 → 404）
3. **旧终端没有环境**：`.bashrc` 改完之前开的终端 → `ros2: command not found` → `source ~/.bashrc` 或重开
4. `(pybullet-env)` 不影响：ros2 的 shebang 是 `/usr/bin/python3`，venv 的 py3.11 不会被用到

# 第三部分 总结

- 今天：装好 ROS 2 **Lyrical**（Ubuntu 26.04 原生支持）；跑通 talker(C++) → `/chatter` → listener(Python)；`ros2 doctor` 全过
- 学到的：Node / Topic / Service / DDS；rclcpp vs rclpy；`ros2 run <pkg> <exe>`；`ros2 topic list / echo / hz`；`ros2 node list`
- 验证：C++ 发布 → Python 订阅，编号对得上（72/73/74）；`topic list` 见 `/chatter`；`topic echo --once` 有数据；doctor 5/5
- 坑：Fast DDS 发现失败 → 换 CycloneDDS；apt 换 USTC 源；旧终端要 `source ~/.bashrc`
- 产出：`week12_ros2/day1_note.md`
- 下一步：**W12 Day 2** · 节点 / 话题 / 服务 / launch + 写一个 publisher + subscriber