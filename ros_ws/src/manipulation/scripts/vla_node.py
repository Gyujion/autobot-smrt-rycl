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
벽 가리기(12-11 사용자, bag 1211_12: I2 구석 PET 를 두 번 다 빗나감, 파란 아크릴 벽에 비친 빨간 뚜껑 쪽으로 팔이 감): 정책에 넣기
전 영상에서 경기장 바닥이 아닌 곳(그 화소의 시선이 바닥 z 0 과 만나는 점이 /map 의 빈 칸이 아님 = 벽 · 수거함 · 경기장 밖,
또는 수평선 위)을 바닥 평균색으로 칠함. 카메라 자세는 TF map -> camera_color_optical_frame. --no-mask-walls 로 끔.
"""
import argparse
import base64
import json
import os
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from recycling_interfaces.action import Pick
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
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
CAMERA_FRAME, MASK_STEP = 'camera_color_optical_frame', 8  # 벽 가리기: 이 화소 간격으로 시선을 계산해 키움(부드럽게)
# 시선이 바닥에 닿기 전에 지도 벽 칸(이 높이 아래에서)을 지나면 벽을 본 것(12-11 bag 1211_12: I2 처럼 얇은 안쪽 벽은 시선이 벽 너머
# 빈 바닥에 닿아 안 칠해져 빨간 뚜껑 반사가 남음). 벽 칸은 WALL_PAD 만큼 넓혀 봄(지도 · AMCL 오차로 벽 아래 띠가 남지 않게)
WALL_H, WALL_PAD = 0.40, 0.03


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
    def __init__(self, worker, steps, template, upright_m, dump=None, mask_walls=True):
        super().__init__('vla_node')
        self.worker, self.steps, self.template, self.upright_m, self.dump = worker, steps, template, upright_m, dump
        self.image = self.joints = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.mask_walls, self.map, self.k = mask_walls, None, None
        if mask_walls:
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(CameraInfo, '/camera/wrist/color/camera_info',
                                     lambda m: setattr(self, 'k', list(m.k)), qos_profile_sensor_data)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', QoSProfile(depth=1))
        # 디버그: 정책에 실제로 넣은 영상(벽 가리기 뒤) — RViz Image(…/compressed) · rqt_image_view · bag 으로 봄
        self.input_pub = self.create_publisher(CompressedImage, '/manipulation/vla_input/compressed', QoSProfile(depth=1))
        ActionServer(self, Pick, '/manipulation/pick', self.pick, callback_group=ReentrantCallbackGroup(),
                     cancel_callback=lambda _: CancelResponse.ACCEPT)

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joints = [pos[j] for j in JOINTS]

    def masked(self, data):
        """JPEG -> 바닥이 아닌 곳을 바닥 평균색으로 칠한 JPEG. 지도 · 카메라 정보 · TF 가 없으면 그대로."""
        import cv2
        m, k = self.map, self.k
        if m is None or k is None:
            return data, None
        try:
            t = self.tf.lookup_transform(m.header.frame_id or 'map', CAMERA_FRAME, Time())
        except Exception:
            return data, None
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return data, None
        h, w = img.shape[:2]
        q, o = t.transform.rotation, t.transform.translation
        x, y, z, qw = q.x, q.y, q.z, q.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * qw), 2 * (x * z + y * qw)],
                        [2 * (x * y + z * qw), 1 - 2 * (x * x + z * z), 2 * (y * z - x * qw)],
                        [2 * (x * z - y * qw), 2 * (y * z + x * qw), 1 - 2 * (x * x + y * y)]])
        us, vs = np.meshgrid(np.arange(MASK_STEP / 2, w, MASK_STEP), np.arange(MASK_STEP / 2, h, MASK_STEP))
        rays = np.stack([(us - k[2]) / k[0], (vs - k[5]) / k[4], np.ones_like(us)], -1) @ rot.T  # map 방향
        down = rays[..., 2] < -1e-3
        s = np.where(down, -o.z / np.where(down, rays[..., 2], -1.0), 0.0)
        info = m.info
        i = ((o.x + s * rays[..., 0] - info.origin.position.x) / info.resolution).astype(int)
        j = ((o.y + s * rays[..., 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = down & (i >= 0) & (i < info.width) & (j >= 0) & (j < info.height)
        grid = np.asarray(m.data, np.int8).reshape(info.height, info.width)
        if getattr(self, '_wall_key', None) != (id(m), info.width, info.height):  # 벽 칸(넓힘), 지도가 바뀔 때만
            pad = max(1, int(round(WALL_PAD / info.resolution)))
            self._walls = cv2.dilate((grid != 0).astype(np.uint8), np.ones((2 * pad + 1, 2 * pad + 1), np.uint8)) > 0
            self._wall_key = (id(m), info.width, info.height)
        walls = self._walls
        floor = np.zeros_like(inside)
        floor[inside] = grid[j[inside], i[inside]] == 0
        # 시선이 카메라에서 바닥 점까지 가는 동안 WALL_H 아래로 지나는 벽 칸이 있으면 벽(바닥 점까지 지도 칸 간격으로 훑음)
        n = int(np.ceil(np.nanmax(np.where(inside, s, 0.0)) * np.abs(rays[..., :2]).max() / info.resolution)) + 1 if inside.any() else 1
        frac = np.linspace(0.0, 1.0, max(2, min(n, 400)))[:, None, None]
        px = o.x + frac * s * rays[..., 0]
        py = o.y + frac * s * rays[..., 1]
        pz = o.z + frac * s * rays[..., 2]
        pi_ = np.clip(((px - info.origin.position.x) / info.resolution).astype(int), 0, info.width - 1)
        pj = np.clip(((py - info.origin.position.y) / info.resolution).astype(int), 0, info.height - 1)
        blocked = ((pz < WALL_H) & walls[pj, pi_]).any(axis=0)
        floor &= ~blocked
        mask = cv2.resize((~floor).astype(np.float32), (w, h), interpolation=cv2.INTER_LINEAR) > 0.5
        img[mask] = img[~mask].mean(axis=0).astype(np.uint8) if not mask.all() else 128
        ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        return (enc.tobytes(), float(mask.mean())) if ok else (data, None)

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
            jpeg, share = self.masked(bytes(img.data)) if self.mask_walls else (bytes(img.data), None)
            if step == 0:
                self.get_logger().info('wall mask: ' + (f'{share * 100:.0f} % of the image' if share is not None
                                                        else 'off (no map, camera_info or TF)'))
            self.input_pub.publish(CompressedImage(header=img.header, format='jpeg', data=jpeg))
            reply = self.worker.ask({'jpeg': base64.b64encode(jpeg).decode(), 'state': state,
                                     'task': task, 'debug': log is not None})
            if not reply or 'action' not in reply:
                goal_handle.abort()
                return Pick.Result(success=False, message=f'policy failed: {reply}')
            target = [min(max(v, lo), hi) for v, (lo, hi) in zip(reply['action'][:4], LIMITS)]
            self.send(target)
            if log:
                (d / 'rgb' / f'{step:03d}.jpg').write_bytes(jpeg)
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
    ap.add_argument('--no-mask-walls', action='store_true', help='feed the raw image (no wall / acrylic reflection mask)')
    args, _ = ap.parse_known_args()
    if not args.python or not args.policy:
        ap.error('--python and --policy (or VLA_PYTHON, VLA_POLICY): the lerobot venv and a fine-tuned SmolVLA')
    rclpy.init()
    worker = Worker(os.path.expanduser(args.python), os.path.expanduser(args.policy))
    if not worker.ready:
        raise SystemExit('vla_worker did not start: the venv needs lerobot[smolvla], --policy a pretrained_model dir')
    node = VlaNode(worker, args.steps, args.task_template, args.upright_m,
                   Path(os.path.expanduser(args.dump)) if args.dump else None, mask_walls=not args.no_mask_walls)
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
