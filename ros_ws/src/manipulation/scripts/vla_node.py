#!/usr/bin/env python3
"""vla_node (flowchart, PC GPU): /manipulation/pick, SmolVLA picks the object in front of the gripper.

    ros2 run recycling_manipulation vla_node.py --python <VLA venv python> --policy <checkpoint pretrained_model>
        [--ros-args -p use_sim_time:=true]

Goes to autobot-smrt-rycl: ros_ws/src/manipulation/scripts/vla_node.py. Per goal: the policy is reset, then 15 times a
second the newest wrist colour image and /joint_states go to SmolVLA (vla_worker.py, in the VLA venv's Python) and
its next joint target goes out as a one-point JointTrajectory to /arm_controller/joint_trajectory (joint1..4) and
/gripper_controller/joint_trajectory (gripper_left_joint), clamped to the URDF limits. It stops after --steps steps
(the timeout: about 1.5-2 x the longest successful pick, SESSION_HANDOFF 3.4) or on cancel. Grasp check by rule: the
gripper closed on something, i.e. it stopped more than GRASP_MARGIN short of its closed stop (the servo runs in current
limit mode, so an object stops it). Task text: "pick up the <item name>", the template of the training data.
"""
import argparse
import base64
import json
import os
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from recycling_interfaces.action import Pick
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HERE = Path(__file__).resolve().parent
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
# model/waffle.urdf limits
LIMITS = [(-2.827, 2.827), (-2.1, 1.5708), (-0.9425, 1.55), (-1.5, 2.042), (-0.018, 0.0229)]
CLOSED = -0.0063  # m, the gripper's closed stop
GRASP_MARGIN = 0.003  # m short of closed = something is in the gripper
ITEM_NAME = {'can': 'can', 'pet': 'plastic bottle', 'carton': 'carton'}  # vla/robot/demo_pick.py --item
HZ = 15.0


class Worker:
    def __init__(self, python, policy):
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH')}
        self.proc = subprocess.Popen([python, '-I', str(HERE / 'vla_worker.py'), policy], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True, env=env)
        self.lock = threading.Lock()
        self.ready = self.read(300.0)

    def read(self, timeout):
        box = []
        t = threading.Thread(target=lambda: box.append(self.proc.stdout.readline()), daemon=True)
        t.start()
        t.join(timeout)
        try:
            return json.loads(box[0]) if box and box[0] else None
        except json.JSONDecodeError:
            return None

    def ask(self, request, timeout=5.0):
        with self.lock:
            if self.proc.poll() is not None:
                return None
            self.proc.stdin.write(json.dumps(request) + '\n')
            self.proc.stdin.flush()
            reply = self.read(timeout)
            if reply is None:
                self.proc.kill()
            return reply


class VlaNode(Node):
    def __init__(self, worker, steps):
        super().__init__('vla_node')
        self.worker, self.steps = worker, steps
        self.image = self.joints = None
        self.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed',
                                 lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', QoSProfile(depth=1))
        self.gripper = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', QoSProfile(depth=1))
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=ReentrantCallbackGroup(),
                     cancel_callback=lambda _: CancelResponse.ACCEPT)

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joints = [pos[j] for j in JOINTS]

    def send(self, target):
        dt = Duration(sec=0, nanosec=int(1e9 / HZ * 1.5))  # a little past the next step: no stop between points
        arm = JointTrajectory(joint_names=JOINTS[:4],
                              points=[JointTrajectoryPoint(positions=target[:4], time_from_start=dt)])
        grip = JointTrajectory(joint_names=JOINTS[4:], points=[JointTrajectoryPoint(positions=target[4:], time_from_start=dt)])
        self.arm.publish(arm)
        self.gripper.publish(grip)

    def pick(self, goal_handle):
        task = f'pick up the {ITEM_NAME.get(goal_handle.request.category, goal_handle.request.category)}'
        fb = Pick.Feedback()
        if self.image is None or self.joints is None or not self.worker.ask({'reset': True}):
            goal_handle.abort()
            return Pick.Result(success=False, message='no wrist image, no /joint_states or no policy')
        self.get_logger().info(f'"{task}": {self.steps} steps at {HZ:.0f} Hz')
        for step in range(self.steps):
            t0 = time.monotonic()
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Pick.Result(success=False, message='cancelled')
            reply = self.worker.ask({'jpeg': base64.b64encode(bytes(self.image.data)).decode(), 'state': self.joints,
                                     'task': task})
            if not reply or 'action' not in reply:
                goal_handle.abort()
                return Pick.Result(success=False, message=f'policy failed: {reply}')
            target = [min(max(v, lo), hi) for v, (lo, hi) in zip(reply['action'], LIMITS)]
            self.send(target)
            fb.step, fb.stage = step + 1, 'grasp' if target[4] < 0.01 else 'reach'
            goal_handle.publish_feedback(fb)
            time.sleep(max(0.0, 1.0 / HZ - (time.monotonic() - t0)))
        time.sleep(0.5)
        fb.stage = 'check'
        goal_handle.publish_feedback(fb)
        gripper = self.joints[4]
        held = gripper > CLOSED + GRASP_MARGIN and gripper < 0.012  # closed on something, not left open
        if held:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return Pick.Result(success=held, message=f'gripper at {gripper * 1000:.1f} mm ({"holding" if held else "empty"})')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--python', default=os.environ.get('VLA_PYTHON'), help='VLA venv python (default $VLA_PYTHON)')
    ap.add_argument('--policy', default=os.environ.get('VLA_POLICY'), help='checkpoint pretrained_model dir')
    ap.add_argument('--steps', type=int, default=100, help='action steps per pick (timeout, 15 per second)')
    args, _ = ap.parse_known_args()
    if not args.python or not args.policy:
        ap.error('--python and --policy (or VLA_PYTHON, VLA_POLICY): the lerobot venv and a fine-tuned SmolVLA')
    rclpy.init()
    worker = Worker(os.path.expanduser(args.python), os.path.expanduser(args.policy))
    if not worker.ready:
        raise SystemExit('vla_worker did not start: the venv needs lerobot[smolvla], --policy a pretrained_model dir')
    node = VlaNode(worker, args.steps)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    worker.proc.kill()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
