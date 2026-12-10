#!/usr/bin/env python3
"""vla_node(플로우차트, PC GPU): /manipulation/pick에서 SmolVLA로 그리퍼 앞 물체 바로 위(잡기 직전 자세)까지 팔을 접근.

    ros2 run recycling_manipulation vla_node.py --python <VLA venv python> --policy <checkpoint pretrained_model>
        [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/manipulation/scripts/vla_node.py.
12-08: 데이터셋 = 팀 리더-팔로워 시연 v3(docs/data/teleop_v3.md, 변환 vla/robot/teleop2lerobot.py. 녹화 도구 armdash 는
상대 조와 데이터 수집만 협업): 시작 자세(0, -0.446, -1.072, 1.985 = SRDF ready)에서 손가락이 물체 양옆에 오는
잡기 직전 자세까지, joint1..4 만(그리퍼 없음), 10 fps. 그리퍼 닫기 · 잡기 판정 · 들기는 mission_fsm PICK 이 한다.
목표마다 정책을 초기화한 뒤, 초당 HZ회 최신 손목 컬러 영상과 /joint_states(joint1..4)를 SmolVLA에 전달한다.
vla_worker.py는 VLA 가상환경의 Python으로 실행된다. 다음 관절 목표는 URDF 한계로 제한한 뒤
/arm_controller/joint_trajectory(joint1..4)에 점 하나짜리 JointTrajectory로 발행한다.
끝: 정책이 멈춤(최근 STILL_STEPS 스텝 동안 목표가 관절마다 STILL_RAD 폭 안에 있고, 목표와 현재 관절 차이 < GAP_RAD) -> 성공,
--steps 스텝을 다 써도 안 멈추면 실패, 취소되면 정지.
작업 문장 = 학습 지시문 "approach the {standing|lying} {can|bottle|carton}"(12-08 결정, 팀 변환기 vla/robot/teleop2lerobot.py 가
시연 원문 "pick up the {standing|lying} {item}" 을 이 형식으로 바꿔 저장). {pose} = 꼭대기 높이(goal.target z) > --upright-m 이면
standing, 아니면 lying(0 = 모름 -> standing). 자세 단어 없이 학습한 체크포인트(상대 조 grid_v1)는 --task-template "approach the {item}".
12-10 기본 = v4(--adapter v4, 체크포인트 teleop_v4_0_s20k): 수용님 vla_run_v4.py 접근 단계 그대로(pa06 선 캔 3/3 잡음).
  지시문 "pick up the {pose} {item}"(명세 v1.2). 시작 자세 [0, -0.46, -1.05, 2.04] 에서 0.05 rad 넘게 벗어나 있으면 먼저 그리로.
  반복(최대 --max-chunks): 영상 · 관절 -> state(ROS) - OFFSET -> 청크 50 -> 이동평균 5 -> 앞 --exec-steps 스텝 + OFFSET
  -> adapter_v4 검사(범위 · 속도 · 손끝 높이, 걸리면 보내지 않고 실패) -> 0.1 s / --speed 간격 궤적으로 보냄.
  끝 = 2번째 청크부터 실행 구간 손끝 이동 < --still-cm, 또는 --max-chunks 를 다 씀(둘 다 성공: 잡았는지는 FSM 이 그리퍼로 판정).
  예전 v3 흐름(스텝마다 select_action, "approach the ...")은 --adapter v3.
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

import numpy as np
from adapter_v4 import SMOOTH, START_POSE_ROS, adapt, fk, make_limits, smooth_chunk, to_model_state

HERE = Path(__file__).resolve().parent
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']  # 팔만: 그리퍼는 FSM
LIMITS = [(-2.827, 2.827), (-2.1, 1.5708), (-1.83, 1.55), (-1.53, 2.18)]  # model/waffle.urdf (12-08 PR #40: teleop 데이터 범위)
ITEM_NAME = {'can': 'can', 'pet': 'bottle', 'carton': 'carton'}  # 시연 데이터 지시문(12-08 meta.json)
IMAGE_TOPIC = '/camera/wrist/color/image_raw/compressed'  # 손목 D435 컬러(JPEG). 정책 학습 영상 = 시연 rgb/*.jpg 640x480
HZ = 10.0  # 데이터셋 fps(teleop_v3: 10, 두 조 통일): 배포 주기를 녹화 주기와 같게
# 정책이 멈춘 것으로 볼 값(12-08). 실물 grid_v1 실행: 자세는 50 스텝쯤 자리 잡지만 목표가 스텝마다 0.02 rad 씩 떪
# (시연 끝은 p90 0.009) -> 스텝 간 변화가 아니라 1 s 창의 폭으로 봄. 목표-실제 차이는 처짐 보정 없이 0.03~0.06.
# MOVED_RAD: 시작 자세에서 이만큼은 움직인 뒤에만(시작 직후 머뭇거림을 멈춤으로 보지 않게).
# 재생(handoff_tools/settle_replay.py 계열): 시연 1060 개 중 70% 전 멈춤 3%, 실물 덤프 2 개는 65 · 73 스텝에서 멈춤.
STILL_RAD, GAP_RAD, MOVED_RAD, STILL_STEPS = 0.06, 0.08, 0.1, 10
START_TOL = 0.05  # v4: 시작 자세에서 이보다(rad) 벗어나면 학습 분포 밖 -> 먼저 시작 자세로(vla_run_v4.py 와 같음)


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
    def __init__(self, worker, steps, template, upright_m, dump=None, v4=None):
        super().__init__('vla_node')
        self.worker, self.steps, self.template, self.upright_m, self.dump = worker, steps, template, upright_m, dump
        self.v4 = v4  # None = v3 흐름, 아니면 {'speed', 'exec_steps', 'max_chunks', 'still_cm', 'seed'}
        self.lim = make_limits({j: lim for j, lim in zip(JOINTS, LIMITS)})  # 데이터 범위(ROS 기준) ∩ URDF 한계
        self.image = self.joints = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', QoSProfile(depth=1))
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=ReentrantCallbackGroup(),
                     cancel_callback=lambda _: CancelResponse.ACCEPT)

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joints = [pos[j] for j in JOINTS]

    def send(self, target):
        dt = Duration(sec=0, nanosec=int(1e9 / HZ * 1.5))  # 다음 스텝보다 약간 길게 지정하여 궤적점 사이에서 멈추지 않도록 함
        self.arm.publish(JointTrajectory(joint_names=JOINTS,
                                         points=[JointTrajectoryPoint(positions=target, time_from_start=dt)]))

    def send_path(self, points, dt):
        """v4: 점 여러 개를 dt 간격 궤적 하나로(vla_run_v4.py send 와 같음)."""
        pts = []
        for k, p in enumerate(points, 1):
            ns = int(round(k * dt * 1e9))
            pts.append(JointTrajectoryPoint(positions=[float(v) for v in p],
                                            time_from_start=Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)))
        self.arm.publish(JointTrajectory(joint_names=JOINTS, points=pts))

    def pick(self, goal_handle):
        # color 는 잡는 동안만 구독(PATROL · SCAN · APPROACH 는 depth 만 Wi-Fi 로)
        self.image = None
        sub = self.create_subscription(CompressedImage, IMAGE_TOPIC,
                                       lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        end = time.monotonic() + 2.0
        while self.image is None and time.monotonic() < end:
            time.sleep(0.02)
        try:
            return self.approach_v4(goal_handle) if self.v4 else self.approach(goal_handle)
        finally:
            self.destroy_subscription(sub)

    def approach(self, goal_handle):
        top = goal_handle.request.target.pose.position.z  # 물체 꼭대기 높이(m), 0 = 모름
        pose = 'lying' if 0.0 < top <= self.upright_m else 'standing'  # 템플릿에 {pose} 가 있을 때만 쓰임
        task = self.template.format(pose=pose, item=ITEM_NAME.get(goal_handle.request.category, goal_handle.request.category))
        fb = Pick.Feedback()
        if self.image is None or self.joints is None or not self.worker.ask({'reset': True}):
            goal_handle.abort()
            return Pick.Result(success=False, message='no wrist image, no /joint_states or no policy')
        self.get_logger().info(f'"{task}": up to {self.steps} steps at {HZ:.0f} Hz')
        recent, last, start = [], None, list(self.joints)
        log = None
        if self.dump:  # 매 스텝 받은 영상 · 관절 · 목표, 새 청크(50 스텝) · 모델이 본 영상 · 토큰 저장(handoff_tools/vla_dump_view.py)
            d = self.dump / time.strftime('%m%d_%H%M%S')
            (d / 'rgb').mkdir(parents=True, exist_ok=True)
            (d / 'meta.json').write_text(json.dumps({
                'task': task, 'template': self.template, 'category': goal_handle.request.category, 'object_top_m': top,
                'pose': pose, 'image_topic': IMAGE_TOPIC, 'image_format': self.image.format, 'policy': self.worker.ready,
                'hz': HZ, 'start_joints': start}, indent=1))
            log = open(d / 'steps.jsonl', 'w')
            self.get_logger().info(f'dump -> {d}')
        t_start = time.monotonic()
        for step in range(self.steps):
            t0 = time.monotonic()
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Pick.Result(success=False, message='cancelled')
            img, state = self.image, list(self.joints)
            reply = self.worker.ask({'jpeg': base64.b64encode(bytes(img.data)).decode(), 'state': state,
                                     'task': task, 'debug': log is not None})
            if not reply or 'action' not in reply:
                goal_handle.abort()
                return Pick.Result(success=False, message=f'policy failed: {reply}')
            target = [min(max(v, lo), hi) for v, (lo, hi) in zip(reply['action'][:4], LIMITS)]
            self.send(target)
            if log:
                (d / 'rgb' / f'{step:03d}.jpg').write_bytes(bytes(img.data))
                if 'seen' in reply:
                    (d / f'seen_{step:03d}.jpg').write_bytes(base64.b64decode(reply.pop('seen')))
                    self.get_logger().info(f'step {step + 1}: new chunk {len(reply["chunk"])} steps, tokens {reply["tokens"]!r}, '
                                           f'chunk end {reply["chunk"][-1]}')
                stamp = img.header.stamp.sec + img.header.stamp.nanosec * 1e-9
                log.write(json.dumps({'step': step, 't': round(time.monotonic() - t_start, 3), 'image_stamp': stamp,
                                      'state': state, 'action': reply['action'], 'target': target, 'ms': reply.get('ms'),
                                      **{k: reply[k] for k in ('chunk', 'tokens') if k in reply}}) + '\n')
                log.flush()
            fb.step, fb.stage = step + 1, 'reach'
            goal_handle.publish_feedback(fb)
            # 멈춤 = 정책 목표가 거의 안 바뀌고(이전 목표와 차이) 팔도 그 목표에 와 있음. 느린 접근 중에는 목표가 계속 바뀜
            move = max(abs(a - b) for a, b in zip(target, last)) if last else float('inf')
            gap = max(abs(a - b) for a, b in zip(target, self.joints))
            moved = max(abs(a - b) for a, b in zip(self.joints, start))
            recent, last = (recent + [target])[-STILL_STEPS:], target
            spread = max(max(c) - min(c) for c in zip(*recent))  # 최근 1 s 동안 목표가 움직인 폭(관절별 최대)
            still = len(recent) == STILL_STEPS and spread < STILL_RAD and gap < GAP_RAD and moved >= MOVED_RAD
            if step % 10 == 9:
                self.get_logger().info(f'step {step + 1}: target {[round(v, 3) for v in target]} '
                                       f'move {move:.3f} spread {spread:.3f} gap {gap:.3f} moved {moved:.2f}')
            if still:  # 정책이 잡기 직전 자세에서 멈춤
                goal_handle.succeed()
                return Pick.Result(success=True, message=f'approach done in {step + 1} steps')
            time.sleep(max(0.0, 1.0 / HZ - (time.monotonic() - t0)))
        goal_handle.abort()
        return Pick.Result(success=False, message=f'policy still moving after {self.steps} steps (last 1 s spread {spread:.3f}, gap {gap:.3f} rad)')

    def approach_v4(self, goal_handle):
        """v4: 청크 단위 접근(수용님 vla_run_v4.py 3) 단계). 맨 위 docstring 참고."""
        v4 = self.v4
        top = goal_handle.request.target.pose.position.z
        pose = 'lying' if 0.0 < top <= self.upright_m else 'standing'
        task = self.template.format(pose=pose, item=ITEM_NAME.get(goal_handle.request.category, goal_handle.request.category))
        fb = Pick.Feedback()
        if self.image is None or self.joints is None:
            goal_handle.abort()
            return Pick.Result(success=False, message='no wrist image or no /joint_states')
        dev = float(np.max(np.abs(np.array(self.joints) - START_POSE_ROS)))
        if dev > START_TOL:  # FSM ready(SRDF) 는 joint4 가 0.055 다름
            self.send_path([START_POSE_ROS], 2.0)
            time.sleep(2.5)
            dev = float(np.max(np.abs(np.array(self.joints) - START_POSE_ROS)))
            if dev > START_TOL:
                goal_handle.abort()
                return Pick.Result(success=False, message=f'start pose not reached (max {dev:.3f} rad)')
        dt = 0.1 / v4['speed']  # 녹화 10 fps 를 speed 배로
        self.get_logger().info(f'"{task}": v4 up to {v4["max_chunks"]} chunks x {v4["exec_steps"]} steps, dt {dt:.2f} s')
        log = d = None
        if self.dump:
            d = self.dump / time.strftime('%m%d_%H%M%S')
            d.mkdir(parents=True, exist_ok=True)
            log = open(d / 'chunks.jsonl', 'w')
            self.get_logger().info(f'dump -> {d}')
        end = 'max_chunks'
        for c in range(v4['max_chunks']):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Pick.Result(success=False, message='cancelled')
            img, state = self.image, np.array(self.joints)
            sm = to_model_state(state)
            reply = self.worker.ask({'jpeg': base64.b64encode(bytes(img.data)).decode(), 'state': sm.tolist(),
                                     'task': task, 'whole': True, 'seed': v4['seed'] + c}, timeout=10.0)
            if not reply or 'chunk' not in reply:
                goal_handle.abort()
                return Pick.Result(success=False, message=f'policy failed: {reply}')
            raw = np.array(reply['chunk'])[:, :4]
            k = min(v4['exec_steps'], len(raw))
            cmd, ok, reasons, notes = adapt(smooth_chunk(raw, sm, SMOOTH)[:k], state, dt, self.lim)
            ee_cm = float(np.linalg.norm(fk(cmd[-1]) - fk(cmd[0])) * 100) if ok else None
            if log:
                (d / f'c{c:02d}.jpg').write_bytes(bytes(img.data))
                log.write(json.dumps({'chunk': c, 'task': task, 'state_ros': state.round(5).tolist(), 'ms': reply.get('ms'),
                                      'raw_chunk': raw.round(5).tolist(), 'cmd_exec': cmd.round(5).tolist(), 'ok': ok,
                                      'reasons': reasons[:10], 'notes': notes, 'ee_move_cm': ee_cm}) + '\n')
                log.flush()
            self.get_logger().info(f'chunk {c}: ok {ok} {reply.get("ms")} ms ' + (f'reject {reasons[0]}' if reasons else
                                   f'ee move {ee_cm:.1f} cm ' + ' '.join(n for n in notes if not n.startswith('ee_end'))))
            if not ok:  # 검사에 걸린 청크는 보내지 않음
                goal_handle.abort()
                return Pick.Result(success=False, message=f'adapter rejected chunk {c}: {reasons[0]}')
            self.send_path(cmd, dt)
            fb.step, fb.stage = (c + 1) * k, 'reach'
            goal_handle.publish_feedback(fb)
            time.sleep(k * dt + 0.3)  # 궤적이 끝날 때까지(+ 여유)
            if c >= 1 and ee_cm < v4['still_cm']:
                end = 'still'
                break
        goal_handle.succeed()
        return Pick.Result(success=True, message=f'approach done ({end}, {c + 1} chunks)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--python', default=os.environ.get('VLA_PYTHON'), help='VLA venv python (default $VLA_PYTHON)')
    ap.add_argument('--policy', default=os.environ.get('VLA_POLICY'), help='checkpoint pretrained_model dir')
    ap.add_argument('--steps', type=int, default=150, help='action steps per approach (timeout, HZ per second)')
    ap.add_argument('--adapter', default='v4', choices=['v4', 'v3'],
                    help='v4 = chunk + OFFSET + smoothing + adapter_v4 checks (teleop_v4_0); v3 = per-step select_action')
    ap.add_argument('--task-template', default=None,
                    help='task text, {item} = can | bottle | carton; {pose} = standing | lying '
                         '(default v4 "pick up the {pose} {item}", v3 "approach the {pose} {item}")')
    ap.add_argument('--speed', type=float, default=0.5, help='v4: 1.0 = recorded speed, 0.5 = twice as slow')
    ap.add_argument('--exec-steps', type=int, default=20, help='v4: steps of each 50-step chunk to execute')
    ap.add_argument('--max-chunks', type=int, default=6, help='v4: chunks per approach')
    ap.add_argument('--still-cm', type=float, default=1.5, help='v4: approach ends when a chunk moves the tip less (cm)')
    ap.add_argument('--seed', type=int, default=1000, help='v4: inference seed (+ chunk index)')
    ap.add_argument('--dump', default=os.environ.get('VLA_DUMP'),
                    help='save every approach here (images, joints, targets, chunks; $VLA_DUMP): vla_dump_view.py')
    ap.add_argument('--upright-m', type=float, default=0.10, help='object top above this (m) = standing (localizer)')
    args, _ = ap.parse_known_args()
    if not args.python or not args.policy:
        ap.error('--python and --policy (or VLA_PYTHON, VLA_POLICY): the lerobot venv and a fine-tuned SmolVLA')
    rclpy.init()
    worker = Worker(os.path.expanduser(args.python), os.path.expanduser(args.policy))
    if not worker.ready:
        raise SystemExit('vla_worker did not start: the venv needs lerobot[smolvla], --policy a pretrained_model dir')
    v4 = None
    if args.adapter == 'v4':
        v4 = {'speed': args.speed, 'exec_steps': args.exec_steps, 'max_chunks': args.max_chunks,
              'still_cm': args.still_cm, 'seed': args.seed}
    template = args.task_template or ('pick up the {pose} {item}' if v4 else 'approach the {pose} {item}')
    node = VlaNode(worker, args.steps, template, args.upright_m,
                   Path(os.path.expanduser(args.dump)) if args.dump else None, v4)
    node.get_logger().info(f"policy {worker.ready.get('image_key')} state {worker.ready.get('state_dim')} "
                           f"action {worker.ready.get('action_dim')} on {worker.ready.get('device')}")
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
