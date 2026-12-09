#!/usr/bin/env python3
"""vlm_node(플로우차트, PC GPU): 손목 카메라로 후보 위치의 물체를 판별하는 /perception/inspect 서버.

    ros2 run recycling_perception vlm_node.py --python <VLM venv python> [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/vlm_node.py.
요청 시 TF와 camera_info로 map 목표 위치를 투영하여 최신 손목 컬러 영상을 대상 주변으로 자른다.
대상이 시야 밖이면 전체 영상을 사용한다. vlm_worker.py 가 "What is this object?" → "The object is a ..." 뒤에 올
종류(can | bottle | carton | box | none) 점수를 낸다(판정 방식은 vlm_worker 설명). VLM 가상환경의 Python으로 실행하며 JSON 한 줄씩 주고받는다.
판정(팀 규칙, 12-08): 1 등이 none 이거나 1·2 등 차이가 --margin(기본 0.2) 미만이면 '모름' = category '' · confidence 0
  -> FSM 이 REINSPECT(두 번이면 UNKNOWN_OBJECT). 그 밖이면 category(can | pet | carton | box, bottle = pet, box = 장애물 상자) · confidence 1.
  물체 유무는 깊이(localizer 후보)로 이미 정해졌으므로 present 는 항상 true: VLM 으로 '없음' 을 판정하지 않음
  (VLM 은 잡음 영상에도 자신 있게 답함, 팀 VLM 문서 1-1).
pose는 localizer가 검출한 목표에서 0.15 m 이내 후보를 사용하고, 없으면 요청 목표를 그대로 사용한다.
모델이 무거워 매 프레임 실행하지 않고 요청이 있을 때만 추론한다(약 1.2 s).
--ask (또는 VLM_ASK=1): 기록용으로 자유 답도 생성해 로그에 남김(판정에는 안 씀, +0.3 s).
--save DIR (또는 VLM_SAVE): 판정에 쓴 영상과 점수를 DIR 에 저장(시험용).
디버그 토픽(bag): /perception/inspect_image(판정에 쓴 손목 컬러 그대로) · /perception/inspect_result(JSON: 점수 · 자른 영역 · 결과).
"""
import argparse
import base64
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from recycling_interfaces.srv import Inspect
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
CATEGORY = {'can': 'can', 'bottle': 'pet', 'carton': 'carton', 'box': 'box'}  # vlm_worker 종류 -> FSM 분류(box = 장애물 상자)
TALL_TOP = 0.17  # 단위 m: LoRA(객관식, box 종류 없음)가 carton 이라 해도 이보다 높으면 장애물 상자(세워서 20.5 cm, 종이팩은 10 cm 안팎)
SMALL_TOP = 0.15  # 단위 m: 요청 target z(FSM 이 기억한 꼭대기 높이)가 이보다 낮으면 box(장애물 상자, 세워서 20.5 cm)일 수 없음
CROP = 160  # 대상 중심으로 자를 정사각형 영역의 반쪽 길이(px)
TIMEOUT = 30.0  # 응답 한 번의 제한 시간(s)(동의어 15 개 점수 약 1.2 s + --ask 면 자유 답)


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Worker:
    def __init__(self, python, adapter=''):
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH')}
        cmd = [python, '-I', str(HERE / 'vlm_worker.py')] + (['--adapter', adapter] if adapter else [])
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True, env=env)
        self.lock = threading.Lock()
        self.ready = self.read(180.0)

    def read(self, timeout):
        box = []
        t = threading.Thread(target=lambda: box.append(self.proc.stdout.readline()), daemon=True)
        t.start()
        t.join(timeout)
        try:
            return json.loads(box[0]) if box and box[0] else None
        except json.JSONDecodeError:
            return None

    def ask(self, request):
        with self.lock:
            if self.proc.poll() is not None:
                return None
            self.proc.stdin.write(json.dumps(request) + '\n')
            self.proc.stdin.flush()
            reply = self.read(TIMEOUT)
            if reply is None:
                self.proc.kill()  # 늦게 도착한 줄을 다음 요청의 응답으로 잘못 읽을 수 있음
            return reply


class VlmNode(Node):
    def __init__(self, worker, ask=False, save=None, margin=0.2):
        super().__init__('vlm_node')
        self.worker, self.ask, self.save, self.n, self.margin = worker, ask, save, 0, margin
        self.image = self.info = None
        self.candidates = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # color 는 요청 동안만 구독: 구독자가 없으면 Pi 가 Wi-Fi 로 보내지 않음(PATROL · SCAN · APPROACH 는 depth 만)
        self.create_subscription(CameraInfo, '/camera/wrist/color/camera_info', lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(PoseArray, '/perception/recycling_candidates',
                                 lambda m: setattr(self, 'candidates', m), 1)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=ReentrantCallbackGroup())
        # 디버그(bag): 판정에 쓴 영상 그대로와 판정 내용(점수 · 자른 영역 · 대상 · 결과)을 INSPECT 마다 한 번씩
        self.image_pub = self.create_publisher(CompressedImage, '/perception/inspect_image', 10)
        self.result_pub = self.create_publisher(String, '/perception/inspect_result', 10)

    def crop_box(self, target, image):
        """영상에서 대상 주변의 픽셀 영역을 반환. 투영할 수 없으면 None."""
        info = self.info
        if info is None:
            return None
        try:
            t = self.tf.lookup_transform(image.header.frame_id or info.header.frame_id, target.header.frame_id, Time())
        except Exception:
            return None
        p = target.pose.position
        c = quat_matrix(t.transform.rotation) @ [p.x, p.y, p.z] + [t.transform.translation.x,
                                                                   t.transform.translation.y, t.transform.translation.z]
        if c[2] <= 0.05:
            return None
        u = info.k[0] * c[0] / c[2] + info.k[2]
        v = info.k[4] * c[1] / c[2] + info.k[5]
        if not (0 <= u < info.width and 0 <= v < info.height):
            return None
        return [int(max(0, u - CROP)), int(max(0, v - CROP)), int(min(info.width, u + CROP)),
                int(min(info.height, v + CROP))]

    def fresh_image(self, timeout=3.0):
        """color 를 잠깐 구독해 지금 이후의 영상 한 장을 받음. 없으면 None."""
        self.image = None
        sub = self.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed',
                                       lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        end = time.monotonic() + timeout
        try:
            while self.image is None and time.monotonic() < end:
                time.sleep(0.02)
        finally:
            self.destroy_subscription(sub)
        return self.image

    def inspect(self, request, response):
        image = self.fresh_image()
        response.pose = request.target
        response.present = True  # 유무는 깊이(localizer)로: 답을 못 내면 '모름'(category '') -> FSM REINSPECT
        if image is None:
            self.get_logger().warning('no wrist image')
            return response
        box = self.crop_box(request.target, image)
        reply = self.worker.ask({'jpeg': base64.b64encode(bytes(image.data)).decode(), 'box': box, 'ask': self.ask})
        if not reply or 'probs' not in reply:
            self.get_logger().warning(f'no VLM answer: {reply}')
            return response
        top = request.target.pose.position.z
        if 0.0 < top < SMALL_TOP and 'box' in reply['probs']:
            # 12-09 bag 1209_8: 누운 주스 종이팩(높이 3 cm)이 carton 0.33 / box 0.28 로 갈려 '모름'. 상자는 세워서만 나오고 작은
            # 상자 모양은 종이팩뿐 -> 낮은 물체의 box 점수는 carton 으로 합침(경기 물체는 can · pet · carton · 장애물 상자뿐)
            probs = dict(reply['probs'])
            probs['carton'] = probs.get('carton', 0.0) + probs.pop('box')
            probs['box'] = 0.0
            top2 = sorted(probs.values(), reverse=True)
            reply = dict(reply, probs=probs, margin=round(top2[0] - top2[1], 4), merged_box=True, top=round(top, 3))
        label = max(reply['probs'], key=reply['probs'].get)
        if label == 'none' or reply['margin'] < self.margin:
            label = 'unknown'
        tall = label == 'carton' and 'box' not in reply['probs'] and top >= TALL_TOP
        if tall:  # 12-09: lora_v2 는 장애물 상자를 carton 0.48 / nothing 0.48 로 봄(모름) -> 높으면 확실히 상자로
            label = 'box'
        if self.save:
            self.dump(image, box, request.target, reply, label)
        response.category = CATEGORY.get(label, '')
        response.confidence = 1.0 if response.category else 0.0
        ranked = ' '.join(f'{k} {v:.2f}' for k, v in sorted(reply['probs'].items(), key=lambda kv: -kv[1]))
        why = ('top is none (floor)' if max(reply['probs'], key=reply['probs'].get) == 'none'
               else f"margin {reply['margin']:.2f} < {self.margin:.2f}") if label == 'unknown' else f"margin {reply['margin']:.2f}"
        response.detail = f'{ranked}; {why} -> {label}' + (f' (top {top * 100:.0f} cm: box merged into carton)'
                                                            if reply.get('merged_box') else '') + (
            f' (top {top * 100:.0f} cm >= {TALL_TOP * 100:.0f}: a carton that tall is the obstacle box)' if tall else '')
        t = request.target.pose.position
        self.image_pub.publish(image)
        self.result_pub.publish(String(data=json.dumps(dict(
            stamp=image.header.stamp.sec + image.header.stamp.nanosec * 1e-9, target=[round(t.x, 3), round(t.y, 3)],
            frame=request.target.header.frame_id, box=box, label=label, category=response.category, **reply))))
        c = self.candidates
        if c and c.poses:
            t = request.target.pose.position
            near = min(c.poses, key=lambda q: math.hypot(q.position.x - t.x, q.position.y - t.y))
            if math.hypot(near.position.x - t.x, near.position.y - t.y) < 0.15:
                response.pose = PoseStamped(header=c.header, pose=near)
        said = f', said "{reply["answer"]}"' if 'answer' in reply else ''
        self.get_logger().info(f'inspect: {reply["probs"]} margin {reply["margin"]:.2f} -> {label} '
                               f'({reply["ms"]} ms, crop {box}{said})')
        return response

    def dump(self, image, box, target, reply, label):
        self.n += 1
        stem = Path(self.save) / f'inspect_{self.n:02d}'
        stem.parent.mkdir(parents=True, exist_ok=True)
        stem.with_suffix('.jpg').write_bytes(bytes(image.data))
        t = target.pose.position
        stem.with_suffix('.json').write_text(json.dumps(dict(box=box, target=[round(t.x, 3), round(t.y, 3)], label=label,
                                                             **reply)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--python', default=os.environ.get('VLM_PYTHON'), help='VLM venv python (default $VLM_PYTHON)')
    ap.add_argument('--ask', action='store_true', default=os.environ.get('VLM_ASK') == '1',
                    help='also log a free answer to "What is this object?" (not used to decide; $VLM_ASK=1)')
    ap.add_argument('--margin', type=float, default=float(os.environ.get('VLM_MARGIN', 0.2)),
                    help='1st - 2nd probability below this = unknown -> REINSPECT ($VLM_MARGIN)')
    ap.add_argument('--save', default=os.environ.get('VLM_SAVE'), help='save each inspected image + answer here')
    ap.add_argument('--adapter', default=os.environ.get('VLM_ADAPTER', ''),
                    help='LoRA folder for vlm_worker (label-score fine-tune, e.g. lora_v2/epoch_3; $VLM_ADAPTER)')
    args, _ = ap.parse_known_args()
    if not args.python:
        ap.error('--python (or VLM_PYTHON): the VLM venv Python, e.g. vla/.venv_vlm/bin/python')
    rclpy.init()
    worker = Worker(os.path.expanduser(args.python), os.path.expanduser(args.adapter) if args.adapter else '')
    if not worker.ready:
        raise SystemExit('vlm_worker did not start: the --python venv needs torch and transformers (+ peft for --adapter)')
    node = VlmNode(worker, args.ask, args.save, args.margin)
    node.get_logger().info(f"{worker.ready['model']} (adapter {worker.ready.get('adapter') or 'none'}) "
                           f"on {worker.ready['device']}, loaded in {worker.ready['load_s']} s")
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
