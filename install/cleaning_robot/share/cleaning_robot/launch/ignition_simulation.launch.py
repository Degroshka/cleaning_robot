import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('cleaning_robot')

    # Launch Gazebo Sim (Ignition)
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', os.path.join(pkg_dir, 'worlds', 'cleaning_world.sdf')],
        output='screen'
    )

    # Spawn the robot
    spawn_robot = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-file', os.path.join(pkg_dir, 'urdf', 'cleaning_robot.urdf'),
            '-name', 'cleaning_robot'
        ],
        output='screen'
    )

    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': open(os.path.join(pkg_dir, 'urdf', 'cleaning_robot.urdf')).read(),
            'use_sim_time': True
        }]
    )

    # Bridge for cmd_vel and scan
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/model/cleaning_robot/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/cleaning_robot/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/model/cleaning_robot/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry'
        ],
        output='screen'
    )

    # SLAM toolbox mapper
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'map_frame': 'map',
            'scan_topic': '/scan',
            'mode': 'mapping',
            'publish_tf': True,
            'transform_timeout': 0.2
        }],
        remappings=[
            ('scan', '/scan')
        ]
    )

    # TF Republisher (converts Gazebo TF to standard frames and republishes scan)
    tf_republisher = Node(
        package='cleaning_robot',
        executable='tf_republisher',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }]
    )

    # Mission Manager
    mission_manager = Node(
        package='cleaning_robot',
        executable='mission_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }],
        remappings=[
            ('/cmd_vel', '/model/cleaning_robot/cmd_vel'),
            ('/scan', '/scan'),
            ('/odom', '/model/cleaning_robot/odom')
        ]
    )

    # Safety Node
    safety_node = Node(
        package='cleaning_robot',
        executable='safety_node',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }],
        remappings=[
            ('/scan', '/model/cleaning_robot/scan'),
            ('/cmd_vel', '/model/cleaning_robot/cmd_vel')
        ]
    )

    return LaunchDescription([
        gz_sim,
        spawn_robot,
        robot_state_publisher,
        bridge,
        tf_republisher,
        slam_toolbox,
        mission_manager,
        safety_node
    ])