"""W12 Day 4 · 高层规划节点 mpc_node

20 Hz 定时器 → 发 /joint_ref（Float64MultiArray，2 个参考关节角）:
    q1_ref = 0.30·sin(2π·0.25·t)     (FL_hip)
    q2_ref = 0.20·sin(2π·0.25·t)     (FL_knee)

订阅 /joint_state（JointState）—— 读当前 q（今天先存着，以后要换成 MPC 时用）

跑：
    ros2 run ros2_py_sim mpc_node
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


class MpcNode(Node):
    def __init__(self):
        super().__init__('mpc_node')
        self.declare_parameter('amplitude1', 0.30)   # FL_hip
        self.declare_parameter('amplitude2', 0.20)   # FL_knee
        self.declare_parameter('freq', 0.25)         # Hz
        self.declare_parameter('rate_hz', 20.0)      # 高层频率

        self.pub = self.create_publisher(Float64MultiArray, '/joint_ref', 10)
        self.sub = self.create_subscription(
            JointState, '/joint_state', self.on_state, 10)

        self.q = [0.0, 0.0]
        self.t0 = time.monotonic()
        rate = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0 / rate, self.tick)

    def on_state(self, msg):
        if len(msg.position) >= 2:
            self.q = [float(msg.position[0]), float(msg.position[1])]

    def tick(self):
        a1 = float(self.get_parameter('amplitude1').value)
        a2 = float(self.get_parameter('amplitude2').value)
        f = float(self.get_parameter('freq').value)
        t = time.monotonic() - self.t0
        w = 2.0 * math.pi * f
        self.pub.publish(Float64MultiArray(
            data=[a1 * math.sin(w * t), a2 * math.sin(w * t)]))


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = MpcNode()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
