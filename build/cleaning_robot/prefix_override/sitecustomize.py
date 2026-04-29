import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/dmflow/ros2_ws/src/cleaning_robot/install/cleaning_robot'
