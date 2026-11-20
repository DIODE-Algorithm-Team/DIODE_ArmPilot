ros2 launch robot_moveit_config demo.launch.py

说明下面这个error可以忽略，因为本来也没有3d传感器，也不会影响运行
[move_group-2] [ERROR] [1794822482.720579419] [move_group.moveit.moveit.ros.occupancy_map_monitor]: No 3D sensor plugin(s) defined for octomap updates

发送目标点
ros2 topic pub --once /arm0/targetpose geometry_msgs/msg/Pose \
"{position: {x: -0.386, y: 0.005, z: 1.10}, orientation: {w: 1.0}}"

具体可达目标点请看robot_movieit_config的readme.md