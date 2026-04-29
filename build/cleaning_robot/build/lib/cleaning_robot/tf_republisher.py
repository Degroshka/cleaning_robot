#!/usr/bin/env python3
"""
Republishes TF frames and LaserScan with corrected frame IDs.
Converts Gazebo namespace frames to standard ROS frames.
"""
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import math


class TFRepublisher(Node):
    def __init__(self):
        super().__init__('tf_republisher')
        self.declare_parameter('use_sim_time', True)
        
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Subscribe to odometry and republish as TF
        self.odom_sub = self.create_subscription(
            Odometry,
            '/model/cleaning_robot/odom',
            self.odom_callback,
            10
        )
        
        # Subscribe to LaserScan and republish with corrected frame_id
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/model/cleaning_robot/scan',
            self.scan_callback,
            10
        )
        
        self.scan_pub = self.create_publisher(
            LaserScan,
            '/scan',
            10
        )
        
        self.get_logger().info('TF Republisher started')
    
    def odom_callback(self, msg: Odometry):
        """Republish odometry as dynamic TF: odom -> base_link"""
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        
        # Position
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        
        # Orientation
        transform.transform.rotation = msg.pose.pose.orientation
        
        self.tf_broadcaster.sendTransform(transform)
    
    def scan_callback(self, msg: LaserScan):
        """Republish LaserScan with corrected frame_id"""
        msg.header.frame_id = 'laser_link'
        self.scan_pub.publish(msg)


def main():
    rclpy.init()
    node = TFRepublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
