"""W12 Day 4 · MuJoCo 仿真节点 sim_node

做什么：
  - 载入 single_leg.xml（W11 单腿：FL_hip / FL_knee 两个 hinge，nq=2, nu=2）
  - 订阅 /joint_cmd（Float64MultiArray: [tau1, tau2]）→ data.ctrl[:] = tau
  - 2 ms 定时器（500 Hz）→ mj_step 一步
  - 每步都发 /joint_state（sensor_msgs/JointState: position / velocity，500 Hz）
    （原计划 50 Hz → 反馈延迟 20 ms，PID 会振；改成 500 Hz）

跑：
    ros2 run ros2_py_sim sim_node
"""

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
XML_PATH = os.path.join(HERE, 'single_leg.xml')
JOINT_NAMES = ['FL_hip', 'FL_knee']


class SimNode(Node):
    def __init__(self):
        super().__init__('sim_node')

        self.model = mujoco.MjModel.from_xml_path(XML_PATH)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        self.sub = self.create_subscription(
            Float64MultiArray, '/joint_cmd', self.on_cmd, 10)
        self.pub = self.create_publisher(JointState, '/joint_state', 10)

        self.tau = [0.0, 0.0]
        self.step_count = 0
        self.create_timer(0.002, self.tick)          # 500 Hz

        self.get_logger().info(
            f'sim_node up: nq={self.model.nq}, nu={self.model.nu}, '
            f'dt={self.model.opt.timestep}')

    def on_cmd(self, msg):
        if len(msg.data) >= 2:
            self.tau[0] = float(msg.data[0])
            self.tau[1] = float(msg.data[1])

    def tick(self):
        self.data.ctrl[:] = self.tau
        mujoco.mj_step(self.model, self.data)
        self.step_count += 1

        # 每步都发（500 Hz）：原计划 50 Hz → 反馈延迟 20 ms，PID 会振，所以改成每拍发
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINT_NAMES
        js.position = [float(self.data.qpos[0]), float(self.data.qpos[1])]
        js.velocity = [float(self.data.qvel[0]), float(self.data.qvel[1])]
        self.pub.publish(js)


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SimNode()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
