"""Actual ros2_control + PTY MCU check; requires isolated ROS_DOMAIN_ID=49."""
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import tempfile
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint
from diode_arm_teleop_app.serial_protocol import Parser, COMMAND
from diode_arm_teleop_app.serial_mcu_sim import VirtualMCU

assert os.environ.get('ROS_DOMAIN_ID') == '49', 'test domain required'
root = Path(__file__).resolve().parents[3]
master, slave = pty.openpty(); tty.setraw(slave); os.set_blocking(master, False)
port = os.ttyname(slave)
stop = threading.Event(); drop = threading.Event()
mcu, parser, counts = VirtualMCU(), Parser(), {'commands': 0}

def device():
    pending = bytearray(); next_state = 0.
    while not stop.is_set():
        now = time.monotonic()
        ready, _, _ = select.select([master], [], [], .002)
        if ready:
            for f in parser.feed(os.read(master, 4096)):
                if f.kind == COMMAND: counts['commands'] += 1
                for response in mcu.handle(f, now): pending.extend(response.encode())
        if mcu.session and now >= next_state and not drop.is_set():
            pending.extend(mcu.feedback(now).encode()); next_state = now+.01
        mcu.tick(now)
        if pending:
            try:
                count = os.write(master, pending); del pending[:count]
            except BlockingIOError: pass

thread = threading.Thread(target=device, daemon=True); thread.start()
procs = []
logfile = tempfile.NamedTemporaryFile(prefix='diode-serial-test-', suffix='.log', delete=False)
rclpy.init(); node = Node('check_serial_hardware')
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
description = node.create_publisher(String, '/serial_test/robot_description', qos)
feedback = []
node.create_subscription(JointState, '/serial_test/joint_states', lambda m: feedback.append(m), 10)

def pump(seconds=.05):
    end = time.monotonic()+seconds
    while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.01)

def wait(predicate, seconds=15):
    end = time.monotonic()+seconds
    while not predicate():
        if time.monotonic() >= end: raise AssertionError('timeout; log '+logfile.name)
        pump()

def spawn(command):
    p = subprocess.Popen(command, stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
    procs.append(p); return p

try:
    xml = subprocess.check_output(['xacro', str(root/'src/robot_moveit_config/config/dual_arm_native_assembly.urdf.xacro'),
        'initial_positions_file:='+str(root/'src/robot_moveit_config/config/initial_positions.yaml'),
        'hardware_plugin:=diode_arm_hardware/SerialSystem', 'serial_port:='+port, 'enable_commands:=true'], text=True)
    assert port.startswith('/dev/pts/') and 'diode_arm_hardware/SerialSystem' in xml
    manager = spawn(['ros2', 'run', 'controller_manager', 'ros2_control_node', '--ros-args',
        '-r', '__ns:=/serial_test', '--params-file', str(root/'src/robot_moveit_config/config/ros2_controllers.yaml')])
    for _ in range(30):
        description.publish(String(data=xml)); pump(.1)
        if mcu.session: break
    spawner = spawn(['ros2', 'run', 'controller_manager', 'spawner', 'joint_state_broadcaster',
        'arm1_controller', '-c', '/serial_test/controller_manager', '--controller-manager-timeout', '15'])
    wait(lambda: spawner.poll() is not None, 25)
    assert spawner.returncode == 0, logfile.name
    wait(lambda: len(feedback) > 5)
    assert mcu.enabled and counts['commands'] > 0
    client = ActionClient(node, FollowJointTrajectory, '/serial_test/arm1_controller/follow_joint_trajectory')
    assert client.wait_for_server(timeout_sec=3)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ['A2_J'+str(i) for i in range(1, 8)]
    for i in range(11):
        p = JointTrajectoryPoint(); p.positions = [.001*i]+[0.]*6
        p.velocities = [0.]*7
        nanos = 100_000_000+i*100_000_000
        p.time_from_start.sec, p.time_from_start.nanosec = divmod(nanos, 10**9)
        goal.trajectory.points.append(p)
    future = client.send_goal_async(goal); wait(future.done)
    handle = future.result(); assert handle.accepted
    result = handle.get_result_async(); wait(result.done, 10)
    assert result.result().result.error_code == 0, str(result.result())
    assert abs(mcu.positions[8]-.01) < 1e-5
    latest = dict(zip(feedback[-1].name, feedback[-1].position))
    assert abs(latest['A2_J1']-.01) < .002
    drop.set(); pump(.5)
    assert not mcu.enabled, 'feedback timeout did not stop MCU'
    assert 'feedback timeout' in Path(logfile.name).read_text(), logfile.name
    print(json.dumps(dict(result='PASS', commands=counts['commands'], final_A2_J1=mcu.positions[8], feedback_timeout_stopped=True)))
finally:
    for p in reversed(procs):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL); p.wait(timeout=3)
    stop.set(); thread.join(timeout=2)
    os.close(master); os.close(slave)
    node.destroy_node(); rclpy.shutdown(); logfile.close()
