今天学习：节点/话题/服务/launch + 自己写一个publisher + subscriber
昨天装好 ROS 2 并验证了自带 talker/listener；今天开始自己建工作空间和 Python 包 ros2_demo，写：

1.一个发布者 + 服务节点 traj_pub
2.一个订阅者节点 state_sub
3.一个 launch 文件一次启动两个节点
4.验证 topic / service / param / launch

# 第一部分 速查
四件套速查（先理解概念）
概念	                  一句话	                         命令
Node 节点	           一个独立进程	             ros2 node list / ros2 node info <名>
Topic 话题	          异步 pub/sub 数据流	    ros2 topic list / echo / hz
Service 服务	        同步请求—应答	        ros2 service list / call
Launch	              一条命令起多个节点    	ros2 launch <包> <文件>            就是开始多个进程的意思
Param 参数	              节点配置参数	        ros2 param list / get / set

# 第二部分 建workspace + 包
昨天跑的是：

ros2 run demo_nodes_cpp talker
#         └─ 包名 ─┘     └可执行文件名
ros2 run 不接收文件路径，它按「包名 + 可执行文件名」去查找。所以想让自己写的节点能被 ros2 run（以及 ros2 launch）调用，就得：

建一个包 → ros2_demo（相当于给 demo_nodes_cpp 换个名字）
在包里登记一个可执行文件 → traj_pub（指向 traj_pub.py 里的 main()）
昨天跑的是别人的包（demo_nodes_cpp / demo_nodes_py，装系统时自带的），今天建的是你自己的包 ros2_demo；里面将来装 traj_pub、state_sub 两个可执行文件和 demo.launch.py。

具体结构如下：
ros2_ws/                        ← workspace（工作空间）——「一个工程」
├── src/                        ← 源码区：只放包
│   └── ros2_demo/              ← package（包）——「一个能被 ros2 管理的零件盒」
│       ├── package.xml         ← 包的身份卡（名字、依赖）
│       ├── setup.py            ← Python 包的安装脚本 + 可执行文件登记表
│       ├── setup.cfg           ← setuptools 的配置（模板自带，不用动）
│       ├── resource/ros2_demo  ← 空文件，标记「这个包在」
│       ├── ros2_demo/          ← 【你的 .py 放这里】__init__.py / py.typed
│       └── test/               ← 自动生成的 5 个 lint 测试（今天不用管）
├── build/                      ← colcon build 生成（别手改）
├── install/                    ← colcon build 生成（source 的就是它）
└── log/                        ← colcon build 生成（别手改）

包就是个让 ROS 2 能按名字找到你节点的「包装盒」：
package.xml 说它叫啥/依赖啥 → setup.py 说 traj_pub/state_sub 两个命令对应哪个函数 → colcon build 把它装进 install/ → source 让终端看得见 → 然后 ros2 run ros2_demo traj_pub 就能跑了

# 第三部分 写节点代码
1.ros2_demo/traj_pub.py（Publisher + Service）
功能：
节点名 traj_pub
50 Hz 定时器向 /joint_ref 发布 std_msgs/msg/Float64：
            q_ref = A · sin(2π f t)
参数 amplitude（默认 0.5）、freq（默认 0.5）
服务 /enable（std_srvs/srv/SetBool）：false 暂停发布，true 恢复

2.ros2_demo/state_sub.py（Subscriber）
功能：
节点名 state_sub
订阅 /joint_ref（std_msgs/msg/Float64）
每 25 条打印一行： #25: q_ref = +0.5000  (min +0.032 / max +0.500)
Ctrl+C 时打印：共收到 N 条：min -0.500, max +0.500

3.launch/demo.launch.py（一条命令起两个）
LaunchDescription 里两个 Node（traj_pub + state_sub）
支持参数：ros2 launch ros2_demo demo.launch.py amplitude:=0.3 freq:=1.0
（用 DeclareLaunchArgument 声明 amplitude / freq，默认 0.5 / 0.5）

4.setup.py 改三处（不改 → ros2 run / ros2 launch 找不到东西）

| 改什么 | 内容 |
| :--- | :--- |
| 文件头 | `from glob import glob` |
| data_files | `('share/' + package_name + '/launch', glob('launch/*.launch.py')),` |
| console_scripts | `'traj_pub = ros2_demo.traj_pub:main'`、`'state_sub = ros2_demo.state_sub:main'` |

另外：`launch/` 目录要自己 mkdir（pkg create 不给）；`package.xml` 的依赖来自 `--dependencies rclpy std_msgs std_srvs`。

# 第四部分 验证

## 编译 + 可执行文件

```bash
cd ~/robotics/week12_ros2/ros2_ws
colcon build --packages-select ros2_demo
source install/setup.bash
ros2 pkg executables ros2_demo
```

```
Summary: 1 package finished [1.40s]
ros2_demo state_sub
ros2_demo traj_pub
```

## 手动模式（两个终端，各先 source install/setup.bash）

终端 1：`ros2 run ros2_demo traj_pub`

```
[INFO] [...] [traj_pub]: traj_pub up: /joint_ref @ 50 Hz, A=0.5, f=0.5 Hz
[INFO] [...] [traj_pub]: #100: q_ref = +0.0008
```

终端 2：`ros2 run ros2_demo state_sub`

```
[INFO] [...] [state_sub]: #25: q_ref = +0.5000  (min +0.032 / max +0.500)
[INFO] [...] [state_sub]: #50: q_ref = -0.0006  (min -0.001 / max +0.500)
```

其它检查（另开终端）：

| 命令 | 实测 |
|---|---|
| `ros2 node list` | `/traj_pub`、`/state_sub` |
| `ros2 topic list` | `/enable`、`/joint_ref`、`/parameter_events`、`/rosout` |
| `ros2 topic echo /joint_ref --once` | `data: -0.12357783421467171` |
| `ros2 topic hz /joint_ref` | `average rate: 50.004` |
| `ros2 param get /traj_pub amplitude` | `Double value is: 0.5` |
| `ros2 service call /enable std_srvs/srv/SetBool '{data: false}'` | `SetBool_Response(success=True, message='paused')` |

## launch 模式

```bash
ros2 launch ros2_demo demo.launch.py
```

两个节点的输出都在同一个终端里（前缀 `[traj_pub-1]` / `[state_sub-2]`）：

```
[INFO] [traj_pub-1]: process started with pid [..]
[INFO] [state_sub-2]: process started with pid [..]
[traj_pub-1] [INFO] [...] [traj_pub]: traj_pub up: /joint_ref @ 50 Hz, A=0.5, f=0.5 Hz
[state_sub-2] [INFO] [...] [state_sub]: #25: q_ref = +0.5000  (min +0.032 / max +0.500)
```

- 带参数：`ros2 launch ros2_demo demo.launch.py amplitude:=0.3 freq:=1.0` → `ros2 param get /traj_pub amplitude` 得 0.3；state_sub 的 min/max 变 ±0.300
- Ctrl+C：state_sub 打 `共收到 N 条：min -0.500, max +0.500`；launch 会报两行 `process has died [exit code -2]` —— 正常

## 踩的坑

1. `build/` `install/` `log/` 不是 pkg create 生成的 —— `colcon build` 才出现
2. `entry_points` 没填 → `ros2 run ros2_demo traj_pub` 报 No executable found；`launch/` 不在骨架里要自己 mkdir；`data_files` 没加 glob → `ros2 launch` 找不到 launch 文件
3. 改代码 / 改 setup.py 后要重新 `colcon build` + `source install/setup.bash`
4. 每条新终端都要 `source install/setup.bash`（overlay），否则 `Package 'ros2_demo' not found`；`/opt/ros/lyrical/setup.bash` 已在 ~/.bashrc
5. Ctrl+C 时 `node.destroy_node()` 可能被 SIGINT 打断吐 Traceback → 用官方 `demo_nodes_py/listener.py` 同款 `with rclpy.init(...)` + `except (KeyboardInterrupt, ExternalShutdownException)` 写法
6. launch 退出时 `[ERROR] ... process has died [exit code -2]` 正常（SIGINT 杀的）
7. 别同时 `ros2 run traj_pub` + `ros2 launch`（会多出一个同名节点）
8. `(pybullet-env)` 激不激活都不影响

# 第五部分 总结
所谓ROS2 我自己的理解：
以后做机器人项目，就是把一大堆各模块，比如MPC、WBC、PID、URDF等等，放进工作空间的包里面，这里面能跑起来的叫节点，
ROS做了啥事：
1.约定接口：大家说好 /joint_ref 这个话题发 Float64（类型、名字一致）
2.各自干活：每个节点自己循环（publisher 定时发、subscriber 收）
3.launch 文件兜底：一条命令把所有节点一起起
简单说就是把各个模块单独放置，不混在一起，然后一起组成一个机器人系统，ROS负责各个节点的通信协调

对照 W11（单进程）来看
W11 的 day3_stand.py：

读状态 → 解 QP → 发力矩 → mj_step → 循环     ← 一个 Python 文件、共享变量、强耦合

到 ROS 2 里，同一个系统会拆成：

sim_node（MuJoCo 仿真）──/joint_state──► controller_node（WBC / PID）──/motor_cmd──► sim_node
                    ▲                                    │
                    └──────── /joint_ref ◄── planner_node（MPC）
每个方框是一个独立进程（可以不同语言、不同机器）—— 各自崩了不会拖死别人，可以单独 restart / 单独 log

也别把它神化
不是必须：像 W11 那样一个脚本跑通，做实验、调参数完全够用；ROS 2 是给「多进程 + 多语言 + 要接真机硬件 + 要复用别人现成的包」的场景
ROS 2 不帮你写控制：WBC、PID、MPC 还是你自己那些代码；它只管「进程之间怎么把数据传过去 + 一堆工具（ros2 CLI、rviz、rosbag、tf2…）」
真机上的分工通常是：底层驱动/实时控制用 C++ 节点（频率高：500 Hz~1 kHz），高层规划/原型用 Python 节点（20~100 Hz）—— 就是 W12 计划里写的那句「热路径用 C++，原型用 Python」