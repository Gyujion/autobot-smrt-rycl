#!/usr/bin/env python3
"""vla_node(플로우차트, PC GPU): /manipulation/pick에서 SmolVLA로 그리퍼 앞 물체를 집음.

    ros2 run recycling_manipulation vla_node.py --python <VLA venv python> --policy <checkpoint pretrained_model>
        [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/manipulation/scripts/vla_node.py.
목표마다 정책을 초기화한 뒤, 초당 15회 최신 손목 컬러 영상과 /joint_states를 SmolVLA에 전달한다.
vla_worker.py는 VLA 가상환경의 Python으로 실행된다. 다음 관절 목표는 URDF 한계로 제한한 뒤
/arm_controller/joint_trajectory(joint1..4)와 /gripper_controller/joint_trajectory(gripper_left_joint)에
점 하나짜리 JointTrajectory로 발행한다. --steps 스텝을 실행하거나 취소되면 정지한다.
시간 제한은 성공한 집기 중 가장 오래 걸린 시간의 약 1.5~2배로 설정한다(SESSION_HANDOFF 3.4).
파지 판정: 그리퍼가 완전히 닫힌 위치에서 GRASP_MARGIN 이상 남은 채 멈추고, 그리퍼 전류(/joint_states effort)가
HELD_A 이상이면 물체를 잡았다고 본다.
서보가 전류 제한 모드로 동작하므로 물체에 닿으면 멈춘다.
작업 문장은 학습 데이터 템플릿인 "pick up the <item name>"을 사용한다.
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
# model/waffle.urdf의 관절 한계. 그리퍼 상한만 0.0225(SRDF open): 실물이 0.0229 끝에서 0.022908로 읽혀 한계 초과 에러
LIMITS = [(-2.827, 2.827), (-2.1, 1.5708), (-0.9425, 1.55), (-1.5, 2.042), (-0.018, 0.0225)]
CLOSED = -0.0063  # 단위 m, 그리퍼가 완전히 닫히는 위치
GRASP_MARGIN = 0.003  # 완전히 닫힌 위치까지 남은 거리(m): 이만큼 남으면 물체를 잡은 것으로 판단
HELD_A = 0.1  # 단위 A. 물체를 쥐면 전류 제한값(약 0.21 A)까지 오름. 열림·빈손으로 끝까지 닫힘은 0.02 A 이하(12-05 teleop·시뮬)
ITEM_NAME = {'can': 'can', 'pet': 'plastic bottle', 'carton': 'carton'}  # vla/robot/demo_pick.py의 --item 항목
HZ = 15.0


class Worker:
    def __init__(self, python, policy):
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH')}
        self.proc = subprocess.Popen([python, '-I', str(HERE / 'vla_worker.py'), policy], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True, env=env)
        self.lock = threading.Lock()
        self.ready = self.read(300.0)

    def read(self, timeout):
        # 라이브러리가 stdout에 찍는 로그 줄(정책 로드 중 lerobot·transformers 경고 등)은 건너뛰고 JSON 줄만 응답으로 봄
        end = time.monotonic() + timeout
        while True:
            box = []
            t = threading.Thread(target=lambda: box.append(self.proc.stdout.readline()), daemon=True)
            t.start()
            t.join(max(0.0, end - time.monotonic()))
            if not box or not box[0]:
                return None
            try:
                return json.loads(box[0])
            except json.JSONDecodeError:
                continue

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
        self.image = self.joints = self.grip_current = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', QoSProfile(depth=1))
        self.gripper = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', QoSProfile(depth=1))
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=ReentrantCallbackGroup(),
                     cancel_callback=lambda _: CancelResponse.ACCEPT)

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joints = [pos[j] for j in JOINTS]
        if JOINTS[4] in pos and len(msg.effort) == len(msg.name):
            self.grip_current = msg.effort[msg.name.index(JOINTS[4])]

    def send(self, target):
        dt = Duration(sec=0, nanosec=int(1e9 / HZ * 1.5))  # 다음 스텝보다 약간 길게 지정하여 궤적점 사이에서 멈추지 않도록 함
        arm = JointTrajectory(joint_names=JOINTS[:4],
                              points=[JointTrajectoryPoint(positions=target[:4], time_from_start=dt)])
        grip = JointTrajectory(joint_names=JOINTS[4:], points=[JointTrajectoryPoint(positions=target[4:], time_from_start=dt)])
        self.arm.publish(arm)
        self.gripper.publish(grip)

    def pick(self, goal_handle):
        # color 는 잡는 동안만 구독(PATROL · SCAN · APPROACH 는 depth 만 Wi-Fi 로)
        self.image = None
        sub = self.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed',
                                       lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        end = time.monotonic() + 2.0
        while self.image is None and time.monotonic() < end:
            time.sleep(0.02)
        try:
            return self.grasp(goal_handle)
        finally:
            self.destroy_subscription(sub)

    def grasp(self, goal_handle):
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
        # 위치 상한(0.012)으로 보면 35 mm 면을 가볍게 쥔 경우(약 12 mm)를 놓침: 물체에 막혀 멈췄는지는 전류로 봄
        current = self.grip_current
        held = gripper > CLOSED + GRASP_MARGIN and current is not None and current >= HELD_A
        if held:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return Pick.Result(success=held, message=f'gripper at {gripper * 1000:.1f} mm, {current} A ({"holding" if held else "empty"})')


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
