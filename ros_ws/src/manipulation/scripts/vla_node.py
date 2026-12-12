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
기록(12-12, 제출 bag 재현): 접근 회차마다 /autobot/vla_log(std_msgs/String JSON, vla_pick_server 와 같은 토픽)에
  kind=step: 회차 ID · 스텝 · 입력 영상 시각 · 관절 상태 · 모델 원출력(raw) · 한계로 자른 전송값(cmd) · 잘렸는지(clipped) · 전송 여부(sent)
  kind=run_summary: 회차 결과 · 끝난 이유 · 지시문 · 자세 · 스텝 수 · 시간 · 잘린 스텝 수 · 모델 경로 · 환경(real/sim) · 입력 출처(live_model)
모델이 본 손목 영상 그대로를 /autobot/vla_image(CompressedImage, 원래 header stamp)로: PC 안에서만 나가 Wi-Fi 부하 없음,
bagall 이 카메라 없이도 녹화(이름이 */image_raw/compressed 가 아님). 범위 밖 값은 거부하지 않고 URDF 한계로 잘라 보냄(clipped 로 표시).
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
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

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
    def __init__(self, worker, steps, template, upright_m, dump=None, policy=''):
        super().__init__('vla_node')
        self.worker, self.steps, self.template, self.upright_m, self.dump = worker, steps, template, upright_m, dump
        self.policy = policy
        self.pub_log = self.create_publisher(String, '/autobot/vla_log', QoSProfile(depth=200))
        self.pub_img = self.create_publisher(CompressedImage, '/autobot/vla_image', QoSProfile(depth=10))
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

    def pick(self, goal_handle):
        # color 는 잡는 동안만 구독(PATROL · SCAN · APPROACH 는 depth 만 Wi-Fi 로)
        self.image = None
        sub = self.create_subscription(CompressedImage, IMAGE_TOPIC,
                                       lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        end = time.monotonic() + 2.0
        while self.image is None and time.monotonic() < end:
            time.sleep(0.02)
        try:
            return self.approach(goal_handle)
        finally:
            self.destroy_subscription(sub)

    def record(self, **rec):
        self.pub_log.publish(String(data=json.dumps(rec, ensure_ascii=False)))

    def approach(self, goal_handle):
        top = goal_handle.request.target.pose.position.z  # 물체 꼭대기 높이(m), 0 = 모름
        pose = 'lying' if 0.0 < top <= self.upright_m else 'standing'  # 템플릿에 {pose} 가 있을 때만 쓰임
        task = self.template.format(pose=pose, item=ITEM_NAME.get(goal_handle.request.category, goal_handle.request.category))
        fb = Pick.Feedback()
        trial = 'mission_' + time.strftime('%m%d_%H%M%S')
        sim = self.get_parameter('use_sim_time').value
        info = dict(trial_id=trial, task=task, category=goal_handle.request.category, pose=pose, object_top_m=round(top, 3),
                    env='sim' if sim else 'real', input_source='live_model', policy=self.policy, hz=HZ, limits=LIMITS)
        t_start, n_clipped, step = time.monotonic(), 0, -1

        def finish(ok, why, result):  # 모든 끝에서 회차 요약 한 줄(bag 재현 · 결과표)
            self.record(kind='run_summary', **info, success=ok, reason=why, steps=step + 1, clipped_steps=n_clipped,
                        seconds=round(time.monotonic() - t_start, 2))
            return result
        if self.image is None or self.joints is None or not self.worker.ask({'reset': True}):
            goal_handle.abort()
            return finish(False, 'no wrist image, no /joint_states or no policy',
                          Pick.Result(success=False, message='no wrist image, no /joint_states or no policy'))
        self.record(kind='run_start', **info, start_joints=[round(v, 4) for v in self.joints])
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
        for step in range(self.steps):
            t0 = time.monotonic()
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return finish(False, 'cancelled', Pick.Result(success=False, message='cancelled'))
            img, state = self.image, list(self.joints)
            reply = self.worker.ask({'jpeg': base64.b64encode(bytes(img.data)).decode(), 'state': state,
                                     'task': task, 'debug': log is not None})
            if not reply or 'action' not in reply:
                goal_handle.abort()
                return finish(False, 'policy failed', Pick.Result(success=False, message=f'policy failed: {reply}'))
            raw = [float(v) for v in reply['action'][:4]]
            target = [min(max(v, lo), hi) for v, (lo, hi) in zip(raw, LIMITS)]
            clipped = [j for j, a, b in zip(JOINTS, raw, target) if a != b]
            n_clipped += bool(clipped)
            self.send(target)
            self.pub_img.publish(img)  # 모델이 본 영상 그대로(stamp 유지)
            self.record(kind='step', trial_id=trial, step=step, t=round(time.monotonic() - t_start, 3),
                        image_stamp=img.header.stamp.sec + img.header.stamp.nanosec * 1e-9,
                        state=[round(v, 4) for v in state], raw=[round(v, 4) for v in raw],
                        cmd=[round(v, 4) for v in target], clipped=clipped, sent=True, ms=reply.get('ms'))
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
                return finish(True, 'still', Pick.Result(success=True, message=f'approach done in {step + 1} steps'))
            time.sleep(max(0.0, 1.0 / HZ - (time.monotonic() - t0)))
        goal_handle.abort()
        msg = f'policy still moving after {self.steps} steps (last 1 s spread {spread:.3f}, gap {gap:.3f} rad)'
        return finish(False, 'max_steps', Pick.Result(success=False, message=msg))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--python', default=os.environ.get('VLA_PYTHON'), help='VLA venv python (default $VLA_PYTHON)')
    ap.add_argument('--policy', default=os.environ.get('VLA_POLICY'), help='checkpoint pretrained_model dir')
    ap.add_argument('--steps', type=int, default=150, help='action steps per approach (timeout, HZ per second)')
    ap.add_argument('--task-template', default='approach the {pose} {item}',
                    help='task text, {item} = can | bottle | carton (teleop2lerobot TRAIN_TASK); {pose} = standing | lying')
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
    node = VlaNode(worker, args.steps, args.task_template, args.upright_m,
                   Path(os.path.expanduser(args.dump)) if args.dump else None, os.path.expanduser(args.policy))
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
