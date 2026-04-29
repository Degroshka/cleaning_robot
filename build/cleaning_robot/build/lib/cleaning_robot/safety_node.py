import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class SafetyNode(Node):

    def __init__(self):
        super().__init__('safety_node')
        self.declare_parameter('use_sim_time', True)

        self.scan = None
        self.min_distance = 0.35

        self.sub = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            10
        )
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.get_logger().info('Safety Node started')

    def scan_callback(self, msg: LaserScan):
        self.scan = msg
        self.check_stop()

    def check_stop(self):
        if not self.scan:
            return

        values = [r for r in self.scan.ranges if r > 0.0 and not math.isinf(r) and not math.isnan(r)]
        if not values:
            return

        min_range = min(values)
        if min_range < self.min_distance:
            self.get_logger().warn(f'Obstacle too close: {min_range:.2f} m. STOP!')
            stop = Twist()
            self.cmd_pub.publish(stop)


def main():
    rclpy.init()
    node = SafetyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
