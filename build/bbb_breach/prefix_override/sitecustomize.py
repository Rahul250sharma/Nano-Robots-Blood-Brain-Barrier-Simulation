import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/rahul_sharma/ros2_nanobot_ws/install/bbb_breach'
