"""W12 Day 2 · 轨迹发布节点 traj_pub

做什么：
  - 50 Hz 往 /joint_ref 发 std_msgs/msg/Float64：q_ref = A·sin(2π f t)
  - 参数：amplitude（默认 0.5）、freq（默认 0.5）、rate_hz（默认 50.0）
  - 服务 /enable（std_srvs/srv/SetBool）：false 停发、true 恢复

跑：
    ros2 run ros2_demo traj_pub
    ros2 param set /traj_pub amplitude 0.3
    ros2 service call /enable std_srvs/srv/SetBool "{data: false}"
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from std_srvs.srv import SetBool


class TrajPub(Node):
    def __init__(self):
        super().__init__('traj_pub')

        # 参数：可以用 ros2 param get/set 看/改
        self.declare_parameter('amplitude', 0.5)   # A
        self.declare_parameter('freq', 0.5)        # f（Hz）
        self.declare_parameter('rate_hz', 50.0)   # 发布频率

        self.pub = self.create_publisher(Float64, '/joint_ref', 10)
        self.srv = self.create_service(SetBool, '/enable', self.on_enable)

        self.enabled = True
        self.t0 = time.monotonic()
        self.count = 0

        rate = float(self.get_parameter('rate_hz').value)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'traj_pub up: /joint_ref @ {rate:.0f} Hz, '
            f"A={self.get_parameter('amplitude').value}, "
            f"f={self.get_parameter('freq').value} Hz")

    def on_enable(self, request, response):
        """服务 /enable：SetBool(data) → success / message"""
        self.enabled = bool(request.data)
        response.success = True
        response.message = 'publishing' if self.enabled else 'paused'
        self.get_logger().info(f'/enable -> {response.message}')
        return response

    def tick(self):
        """定时器回调：发一条 q_ref = A·sin(2π f t)"""
        if not self.enabled:
            return
        amp = float(self.get_parameter('amplitude').value)
        freq = float(self.get_parameter('freq').value)
        t = time.monotonic() - self.t0
        q = amp * math.sin(2.0 * math.pi * freq * t)
        self.pub.publish(Float64(data=q))
        self.count += 1
        if self.count % 100 == 0:        # 50 Hz → 每 2 s 打一行
            self.get_logger().info(f'#{self.count}: q_ref = {q:+.4f}')


def main(args=None):
    # 跟官方 demo_nodes_py/listener.py 同款写法：with rclpy.init() 退出时自动 shutdown，
    # 外面兜住 Ctrl+C / ExternalShutdownException（不然 destroy_node 时可能再被 SIGINT 打断）
    try:
        with rclpy.init(args=args):
            node = TrajPub()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
