import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('cleaning_robot')

    urdf_path = os.path.join(pkg_dir, 'urdf', 'cleaning_robot.urdf')
    world_path = os.path.join(pkg_dir, 'worlds', 'cleaning_world.sdf')

    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', world_path],
        output='screen'
    )

    spawn_robot = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-file', urdf_path,
            '-name', 'cleaning_robot'
        ],
        output='screen'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/model/cleaning_robot/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/cleaning_robot/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/model/cleaning_robot/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen'
    )

    static_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_odom_tf',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'cleaning_robot/odom',
            'odom'
        ],
        output='screen'
    )

    static_base_link_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_base_link_tf',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'cleaning_robot/base_link',
            'base_link'
        ],
        output='screen'
    )

    tf_republisher = Node(
        package='cleaning_robot',
        executable='tf_republisher',
        name='tf_republisher',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }]
    )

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
            'transform_timeout': 0.5
        }],
        remappings=[
            ('scan', '/scan')
        ]
    )

    mission_manager = Node(
        package='cleaning_robot',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }],
        remappings=[
            ('/cmd_vel', '/cmd_vel_raw'),
            ('/scan', '/scan'),
            ('/odom', '/model/cleaning_robot/odom')
        ]
    )

    safety_node = Node(
        package='cleaning_robot',
        executable='safety_node',
        name='safety_node',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }],
        remappings=[
            ('/cmd_vel_in', '/cmd_vel_raw'),
            ('/cmd_vel', '/model/cleaning_robot/cmd_vel'),
            ('/scan', '/scan')
        ]
    )

    start_tf_republisher_after_bridge = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=bridge,
            on_start=[tf_republisher]
        )
    )

    return LaunchDescription([
        gz_sim,
        spawn_robot,
        robot_state_publisher,
        bridge,
        static_odom_tf,
        static_base_link_tf,
        start_tf_republisher_after_bridge,
        slam_toolbox,
        mission_manager,
        safety_node
    ])