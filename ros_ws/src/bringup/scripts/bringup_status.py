#!/usr/bin/env python3
"""Bringup check, started by robot.launch.py: one line per part as it comes up, then the arm to stow, then a green
BRINGUP READY (or a yellow list of what failed). The launch keeps the start-up chatter of the other nodes (controller
loading, joint limiter settings, the spawner) out of the screen, so these lines are what shows; warnings and errors
still do.
    ros2 run waffle_bringup bringup_status.py --ros-args -p mode:=hardware -p stow:=true
"""
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Imu, JointState, LaserScan
from trajectory_msgs.msg import JointTrajectoryPoint

GREEN, YELLOW, RED, BOLD, RESET = '\033[32m', '\033[33m', '\033[31m', '\033[1m', '\033[0m'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'wheel_left_joint', 'wheel_right_joint']
GRIPPER_OPEN = 0.0225  # model/waffle.srdf group_state "open" (gripper_left_joint, m): just below the 0.0229 limit,
                       # the real gripper reads 0.022908 fully open and the limiter then logs out of limits every second
WAIT_S = 120.0  # wall time: a GUI Isaac runs several times slower than real time
RATE_S = 2.0  # wall seconds a topic is counted for its rate


class Status:
    def __init__(self):
        self.node = rclpy.create_node('bringup_status')
        p = self.node.declare_parameter
        self.mode = p('mode', 'hardware').value
        self.stow = p('stow', True).value
        self.stow_joints = p('stow_joints', ['joint1']).value
        self.stow_positions = p('stow_positions', [0.0]).value
        self.controllers = p('controllers', ['joint_state_broadcaster']).value
        self.failed = []

    def line(self, ok, what, detail=''):
        mark = f'{GREEN}OK  {RESET}' if ok else f'{RED}FAIL{RESET}'
        print(f'[bringup] {mark} {what}{"  " + detail if detail else ""}', flush=True)
        if not ok:
            self.failed.append(what)

    def rate(self, msg_type, topic, sensor_qos=False):
        """(messages per second over RATE_S, last message) once the first one is in; (0, None) after WAIT_S."""
        got = []
        sub = self.node.create_subscription(msg_type, topic, lambda m: got.append((time.monotonic(), m)),
                                            qos_profile_sensor_data if sensor_qos else 10)
        end = time.monotonic() + WAIT_S
        while not got and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if not got:
            self.node.destroy_subscription(sub)
            return 0.0, None
        t0, n0 = time.monotonic(), len(got)
        while time.monotonic() - t0 < RATE_S:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(sub)
        return (len(got) - n0) / RATE_S, got[-1][1]

    def topic(self, what, msg_type, topic, sensor_qos=False):
        hz, _ = self.rate(msg_type, topic, sensor_qos)
        self.line(hz > 0, what, f'{topic} {hz:.0f} Hz' if hz else f'nothing on {topic} after {WAIT_S:.0f} s')

    def run(self):
        print(f'[bringup] checking ({self.mode})', flush=True)
        if self.mode == 'virtual':
            self.topic('Isaac clock', Clock, '/clock')
        # the board: the hardware plugin activates only when the board answers and finds its servos
        hz, m = self.rate(JointState, '/joint_states')
        missing = [j for j in JOINTS if m is None or j not in m.name]
        board = {'hardware': 'OpenCR + servos', 'virtual': 'virtual OpenCR + servos', 'mock': 'mock joints'}[self.mode]
        self.line(hz > 0 and not missing, board,
                  f'/joint_states {hz:.0f} Hz, {len(JOINTS) - len(missing)}/{len(JOINTS)} joints'
                  + (f', missing {missing}' if missing else ''))
        if self.mode != 'mock':
            self.topic('IMU', Imu, '/imu', sensor_qos=True)
            self.topic('LiDAR', LaserScan, '/scan', sensor_qos=True)
            self.topic('camera color', CameraInfo, '/camera/wrist/color/camera_info', sensor_qos=True)
            self.topic('camera depth', CameraInfo, '/camera/wrist/aligned_depth_to_color/camera_info', sensor_qos=True)
            if self.mode == 'hardware':  # Isaac has no Pi camera sensor (only its model)
                self.topic('Pi camera', CameraInfo, '/camera/front/camera_info', sensor_qos=True)
        self.topic('odometry', Odometry, '/odom')
        self.check_controllers()
        if self.stow:
            self.to_stow()
        if self.failed:
            print(f'[bringup] {YELLOW}{BOLD}==== BRINGUP UP WITH PROBLEMS: {", ".join(self.failed)} ===={RESET}',
                  flush=True)
        else:
            print(f'[bringup] {GREEN}{BOLD}==== BRINGUP READY ===={RESET}', flush=True)

    def check_controllers(self):
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        end, active = time.monotonic() + WAIT_S, set()
        while time.monotonic() < end:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
                if future.result() is not None:
                    active = {c.name for c in future.result().controller if c.state == 'active'}
                    if set(self.controllers) <= active:
                        break
            time.sleep(1.0)
        inactive = [c for c in self.controllers if c not in active]
        self.line(not inactive, 'controllers',
                  f'{len(self.controllers) - len(inactive)}/{len(self.controllers)} active'
                  + (f', not active: {inactive}' if inactive else ''))

    def to_stow(self):
        """The stack starts by holding the present pose; the arm goes to the SRDF stow pose over 5 s."""
        client = ActionClient(self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        if 'arm_controller' in self.failed or not client.wait_for_server(timeout_sec=10.0):
            self.line(False, 'arm to stow', 'no arm controller')
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.stow_joints)
        goal.trajectory.points = [JointTrajectoryPoint(positions=list(self.stow_positions),
                                                       time_from_start=Duration(sec=5))]
        handle = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, handle, timeout_sec=WAIT_S)
        if handle.result() is None or not handle.result().accepted:
            self.line(False, 'arm to stow', 'goal rejected (a joint outside its URDF limits?)')
            return
        result = handle.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=WAIT_S)
        code = result.result().result.error_code if result.result() is not None else None
        self.line(code == 0, 'arm to stow', '' if code == 0 else f'error code {code}')
        self.open_gripper()

    def open_gripper(self):
        """Gripper fully open (SRDF group_state "open") with the bringup pose."""
        client = ActionClient(self.node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        if 'gripper_controller' in self.failed or not client.wait_for_server(timeout_sec=10.0):
            self.line(False, 'gripper open', 'no gripper controller')
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper_left_joint']
        goal.trajectory.points = [JointTrajectoryPoint(positions=[GRIPPER_OPEN], time_from_start=Duration(sec=2))]
        handle = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, handle, timeout_sec=WAIT_S)
        if handle.result() is None or not handle.result().accepted:
            self.line(False, 'gripper open', 'goal rejected')
            return
        result = handle.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=WAIT_S)
        code = result.result().result.error_code if result.result() is not None else None
        self.line(code == 0, 'gripper open', f'{GRIPPER_OPEN} m' if code == 0 else f'error code {code}')


def main():
    rclpy.init()
    status = Status()
    try:
        status.run()
    except KeyboardInterrupt:
        pass
    finally:
        status.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
