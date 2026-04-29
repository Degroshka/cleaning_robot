import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('use_sim_time', True)

        self.state = 'IDLE'
        self.last_turn = 'right'
        self.last_scan = None
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = None
        self.map_yaw = None
        self.map_info = None
        self.map_data = None
        self.scan_warned = False

        self.front_clear_distance = 0.45
        self.side_clear_distance = 0.5
        self.reverse_time = 1.0
        self.turn_speed = 0.6
        self.linear_speed = 0.25
        self.current_state_start = self.get_clock().now()
        self.turn_target_yaw = None

        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            10
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            1
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Mission Manager started')

    def scan_callback(self, msg: LaserScan):
        self.last_scan = msg
        self.scan_warned = False

    def odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.odom_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def map_callback(self, msg: OccupancyGrid):
        self.map_info = msg.info
        self.map_data = msg.data

    def normalize_angle(self, angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def get_map_pose(self):
        try:
            if self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
                transform = self.tf_buffer.lookup_transform(
                    'map',
                    'base_link',
                    rclpy.time.Time()
                )
                tx = transform.transform.translation.x
                ty = transform.transform.translation.y
                q = transform.transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                )
                return tx, ty, yaw
        except Exception:
            return None
        return None

    def get_current_pose(self):
        pose = self.get_map_pose()
        if pose is not None:
            return pose
        return self.odom_x, self.odom_y, self.odom_yaw

    def map_coord_to_index(self, x: float, y: float):
        if not self.map_info:
            return None
        origin = self.map_info.origin
        res = self.map_info.resolution
        mx = int((x - origin.position.x) / res)
        my = int((y - origin.position.y) / res)
        if mx < 0 or my < 0 or mx >= self.map_info.width or my >= self.map_info.height:
            return None
        return my * self.map_info.width + mx

    def get_map_free_score(self, yaw: float) -> float:
        if not self.map_data or not self.map_info:
            return 0.0
        pose = self.get_current_pose()
        if not pose or pose[2] is None:
            return 0.0
        x, y, _ = pose
        free = 0
        total = 0
        for dist in [0.5, 1.0, 1.5]:
            for offset in [-0.2, 0.0, 0.2]:
                rx = x + dist * math.cos(yaw) - offset * math.sin(yaw)
                ry = y + dist * math.sin(yaw) + offset * math.cos(yaw)
                index = self.map_coord_to_index(rx, ry)
                if index is None:
                    continue
                value = self.map_data[index]
                if value >= 0 and value < 50:
                    free += 1
                total += 1
        return free / total if total else 0.0

    def get_cardinal_yaw(self, yaw: float) -> float:
        return round(yaw / (math.pi / 2)) * (math.pi / 2)

    def get_sector_min(self, start_angle: float, end_angle: float) -> float:
        if not self.last_scan:
            return float('inf')
        scan = self.last_scan
        start_index = int(max(0, math.floor((start_angle - scan.angle_min) / scan.angle_increment)))
        end_index = int(min(len(scan.ranges) - 1, math.ceil((end_angle - scan.angle_min) / scan.angle_increment)))
        if start_index > end_index:
            start_index, end_index = end_index, start_index
        values = [r for r in scan.ranges[start_index:end_index + 1]
                  if r > 0.0 and not math.isinf(r) and not math.isnan(r)]
        if not values:
            return float('inf')
        return min(values)

    def choose_turn_direction(self, left_distance: float, right_distance: float) -> str:
        pose = self.get_current_pose()
        if self.map_data and pose and pose[2] is not None:
            current_yaw = pose[2]
            left_yaw = self.normalize_angle(self.get_cardinal_yaw(current_yaw) + math.pi / 2)
            right_yaw = self.normalize_angle(self.get_cardinal_yaw(current_yaw) - math.pi / 2)
            left_score = self.get_map_free_score(left_yaw)
            right_score = self.get_map_free_score(right_yaw)
            if left_score > right_score + 0.1:
                return 'left'
            if right_score > left_score + 0.1:
                return 'right'
        if left_distance > right_distance + 0.05:
            return 'left'
        if right_distance > left_distance + 0.05:
            return 'right'
        return 'left' if self.last_turn == 'right' else 'right'

    def control_loop(self):
        msg = String()
        msg.data = self.state
        self.state_pub.publish(msg)

        twist = Twist()
        now = self.get_clock().now()
        elapsed = (now - self.current_state_start).nanoseconds / 1e9

        if self.state == 'IDLE':
            self.get_logger().info('Robot is idle. Starting cleaning mission...')
            self.state = 'CLEANING'
            self.current_state_start = now
            return

        front = self.get_sector_min(-0.35, 0.35)
        left = self.get_sector_min(0.5, 1.5)
        right = self.get_sector_min(-1.5, -0.5)
        pose = self.get_current_pose()
        current_yaw = pose[2] if pose else None

        if self.state == 'CLEANING':
            if front > self.front_clear_distance:
                if current_yaw is not None and self.map_data:
                    target_cardinal = self.get_cardinal_yaw(current_yaw)
                    heading_error = self.normalize_angle(target_cardinal - current_yaw)
                    if abs(heading_error) > 0.2:
                        self.state = 'TURNING'
                        self.current_state_start = now
                        self.turn_target_yaw = target_cardinal
                        self.get_logger().info(f'Aligning to cardinal yaw {target_cardinal:.2f}')
                        return
                twist.linear.x = self.linear_speed
                self.cmd_pub.publish(twist)
                self.get_logger().info(f'Moving forward: front={front:.2f}, left={left:.2f}, right={right:.2f}')
                return
            self.get_logger().info(f'Obstacle ahead at {front:.2f} m. Choosing turn...')
            self.state = 'REVERSING'
            self.current_state_start = now
            twist.linear.x = -0.1
            self.cmd_pub.publish(twist)
            return

        if self.state == 'REVERSING':
            if elapsed < self.reverse_time:
                twist.linear.x = -0.1
                self.cmd_pub.publish(twist)
                self.get_logger().info('Reversing from obstacle')
                return
            self.state = 'TURNING'
            self.current_state_start = now
            direction = self.choose_turn_direction(left, right)
            self.last_turn = direction
            if current_yaw is not None:
                delta = math.pi / 2 if direction == 'left' else -math.pi / 2
                self.turn_target_yaw = self.normalize_angle(self.get_cardinal_yaw(current_yaw) + delta)
                self.get_logger().info(f'Starting turn to the {direction}; target yaw {self.turn_target_yaw:.2f}')
            else:
                self.turn_target_yaw = None
                self.get_logger().warn('Starting timed turn because yaw is unavailable')
            twist.angular.z = self.turn_speed if direction == 'left' else -self.turn_speed
            self.cmd_pub.publish(twist)
            return

        if self.state == 'TURNING':
            if self.turn_target_yaw is not None and current_yaw is not None:
                error = self.normalize_angle(self.turn_target_yaw - current_yaw)
                if abs(error) < 0.05:
                    self.cmd_pub.publish(Twist())
                    self.state = 'CLEANING'
                    self.current_state_start = now
                    self.turn_target_yaw = None
                    self.get_logger().info('Completed 90° turn using map-aligned heading')
                    return
                twist.angular.z = self.turn_speed if error > 0 else -self.turn_speed
                self.cmd_pub.publish(twist)
                self.get_logger().info(f'Turning {self.last_turn}: yaw error={error:.2f}')
                return
            if elapsed < 1.2:
                twist.angular.z = self.turn_speed if self.last_turn == 'left' else -self.turn_speed
                self.cmd_pub.publish(twist)
                self.get_logger().info(f'Turning {self.last_turn} (timed)')
                return
            self.state = 'CLEANING'
            self.current_state_start = now
            self.turn_target_yaw = None
            self.get_logger().info('Completed timed turn, continue cleaning')
            return

    def publish_stop(self):
        twist = Twist()
        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
