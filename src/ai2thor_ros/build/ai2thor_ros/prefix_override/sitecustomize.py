import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/andy/Desktop/ros2_ws/src/ai2thor_ros/install/ai2thor_ros'
