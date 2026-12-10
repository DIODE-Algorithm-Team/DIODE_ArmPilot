"""Compatibility entry point for the continuous Servo mock regression.

The former plan/execute log assertions are obsolete. This runs the same actual
controller/TF checks as check_servo_teleop.py, including its domain and mock guards.
Usage: ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_cartesian_teleop.py
"""
from check_servo_teleop import main


if __name__ == '__main__':
    main()
