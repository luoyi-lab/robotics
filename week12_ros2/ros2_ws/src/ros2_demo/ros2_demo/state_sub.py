"""W12 Day 2 · 状态订阅节点 state_sub

订阅 /joint_ref（std_msgs/msg/Float64）：
  - 每收到一条就计数
  - 每 25 条打一行（50 Hz → 2 Hz 打印）
  - Ctrl+C 时打印一共收到多少条 + min / max

跑：
    ros2 run ros2_demo state_sub
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64


class StateSub(Node):
    def __init__(self):
        super().__init__('state_sub')
        self.sub = self.create_subscription(Float64, '/joint_ref', self.on_msg, 10)
        self.count = 0
        self.vmin = float('inf')
        self.vmax = float('-inf')

    def on_msg(self, msg):
        self.count += 1
        v = float(msg.data)
        self.vmin = min(self.vmin, v)
        self.vmax = max(self.vmax, v)
        if self.count % 25 == 0:
            self.get_logger().info(
                f'#{self.count}: q_ref = {v:+.4f}  '
                f'(min {self.vmin:+.3f} / max {self.vmax:+.3f})')


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = StateSub()
            try:
                rclpy.spin(node)
            finally:
                if node.count:
                    print(f'[state_sub] 共收到 {node.count} 条：'
                          f'min {node.vmin:+.3f}, max {node.vmax:+.3f}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
