#!/usr/bin/env python3
"""vlm_node(플로우차트, PC GPU): 손목 카메라로 후보 위치의 물체를 판별하는 /perception/inspect 서버.

    ros2 run recycling_perception vlm_node.py --python <VLM venv python> [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/vlm_node.py.
요청 시 TF와 camera_info로 map 목표 위치를 투영하여 최신 손목 컬러 영상을 대상 주변으로 자른다.
대상이 시야 밖이면 전체 영상을 사용한다. vlm_worker.py 가 "What is this object?" → "The object is a ..." 뒤에 올
종류(can | bottle | carton | box | none) 점수를 낸다(판정 방식은 vlm_worker 설명). VLM 가상환경의 Python으로 실행하며 JSON 한 줄씩 주고받는다.
판정(팀 규칙, 12-08): 1 등이 none 이거나 1·2 등 차이가 --margin(기본 0.2) 미만이면 '모름' = category '' · confidence 0
  -> FSM 이 REINSPECT(두 번이면 UNKNOWN_OBJECT). 그 밖이면 category(can | pet | carton | box, bottle = pet, box = 장애물 상자) · confidence 1.
  12-09: LoRA(--adapter, 객관식)면 1 등 nothing 이 차이 --margin 이상일 때 present false(물체 없음, FSM ignored).
  주관식(어댑터 없음)은 빈 바닥을 못 가려(0 %) 예전처럼 present 항상 true.
pose는 localizer가 검출한 목표에서 0.15 m 이내 후보를 사용하고, 없으면 요청 목표를 그대로 사용한다.
모델이 무거워 매 프레임 실행하지 않고 요청이 있을 때만 추론한다(약 1.2 s).
--ask (또는 VLM_ASK=1): 기록용으로 자유 답도 생성해 로그에 남김(판정에는 안 씀, +0.3 s).
--save DIR (또는 VLM_SAVE): 판정에 쓴 영상과 점수를 DIR 에 저장(시험용).
디버그 토픽(bag): /perception/inspect_image(판정에 쓴 손목 컬러 그대로) · /perception/inspect_result(JSON: 점수 · 자른 영역 · 결과).
--list(12-11, v8 다중 물체 LoRA): 자르지 않은 사진 한 장에서 물체마다 종류 · 자세 · 픽셀 중심을 받음(vlm_worker --list).
  /perception/inspect: 목표(물체 중심 높이 OBJ_Z)를 화면에 투영해 LIST_NEAR px 안 가장 가까운 답의 종류 · 자세(detail 끝에
  'posture lying|standing'). 없거나 none 이면 '모름'(REINSPECT): v8 의 none 은 실제 빈 바닥에서 검증 전이라 present 는 늘 true.
  /perception/label(std_srvs/Trigger): 지금 사진 한 장으로 localizer 후보 전부에 종류 · 자세를 붙여 message 에 JSON
  [{"x", "y", "category", "posture"}] 로 답함. FSM 이 멈춰 볼 때마다 불러 INSPECT 없이 종류를 앎(12-11 사용자). 상자는 모름.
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
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
CATEGORY = {'can': 'can', 'bottle': 'pet', 'carton': 'carton', 'box': 'box'}  # vlm_worker 종류 -> FSM 분류(box = 장애물 상자)
CROP = 160  # 대상 중심으로 자를 정사각형 영역의 반쪽 길이(px)
OBJ_Z = 0.05  # m: 후보를 화면에 투영할 물체 중심 높이(12-11: localizer 가 높이를 안 줌. 누운 것 3 cm ~ 선 PET 10 cm 의 중간)
LIST_NEAR = 100.0  # px: v8 답과 투영한 후보가 이만큼 안이면 같은 물체(README 시작값 60: test 위치 오차 95 % 33 px). 12-12 bag
# 20261212_180203_real_nav: 누운 투명 PET 은 depth 가 뚜껑에만 잡혀 투영점이 뚜껑, VLM 은 몸통 가운데 -> 78 · 71 px 로 2 번 다 "모름". 물체끼리는 보통 150 px 넘게 떨어짐
TIMEOUT = 30.0  # 응답 한 번의 제한 시간(s)(동의어 15 개 점수 약 1.2 s + --ask 면 자유 답)


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Worker:
    def __init__(self, python, adapter='', list_mode=False):
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH')}
        cmd = [python, '-I', str(HERE / 'vlm_worker.py')] + (['--adapter', adapter] if adapter else []) + \
            (['--list'] if list_mode else [])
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
    def __init__(self, worker, ask=False, save=None, margin=0.2, adapter=''):
        super().__init__('vlm_node')
        self.worker, self.ask, self.save, self.n, self.margin = worker, ask, save, 0, margin
        self.adapter = adapter  # LoRA(객관식)면 nothing 을 '물체 없음'으로 믿음
        self.image = self.info = None
        self.candidates = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # color 는 요청 동안만 구독: 구독자가 없으면 Pi 가 Wi-Fi 로 보내지 않음(PATROL · SCAN · APPROACH 는 depth 만)
        self.create_subscription(CameraInfo, '/camera/wrist/color/camera_info', lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(PoseArray, '/perception/recycling_candidates',
                                 lambda m: setattr(self, 'candidates', m), 1)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=ReentrantCallbackGroup())
        self.list_mode = bool(getattr(worker, 'ready', None) and worker.ready.get('list'))
        if self.list_mode:
            self.create_service(Trigger, '/perception/label', self.label, callback_group=ReentrantCallbackGroup())
        # 디버그(bag): 판정에 쓴 영상 그대로와 판정 내용(점수 · 자른 영역 · 대상 · 결과)을 INSPECT 마다 한 번씩
        self.image_pub = self.create_publisher(CompressedImage, '/perception/inspect_image', 10)
        self.result_pub = self.create_publisher(String, '/perception/inspect_result', 10)

    def project(self, frame, x, y, z, image):
        """frame 의 (x, y, z) 를 손목 컬러 영상 픽셀 (u, v) 로. 화면 밖 · 투영 못 하면 None."""
        info = self.info
        if info is None:
            return None
        try:
            t = self.tf.lookup_transform(image.header.frame_id or info.header.frame_id, frame, Time())
        except Exception:
            return None
        c = quat_matrix(t.transform.rotation) @ [x, y, z] + [t.transform.translation.x,
                                                             t.transform.translation.y, t.transform.translation.z]
        if c[2] <= 0.05:
            return None
        u = info.k[0] * c[0] / c[2] + info.k[2]
        v = info.k[4] * c[1] / c[2] + info.k[5]
        return (u, v) if 0 <= u < info.width and 0 <= v < info.height else None

    def crop_box(self, target, image):
        """영상에서 대상 주변의 픽셀 영역을 반환. 투영할 수 없으면 None."""
        p = target.pose.position
        uv = self.project(target.header.frame_id, p.x, p.y, p.z, image)
        if uv is None:
            return None
        u, v = uv
        return [int(max(0, u - CROP)), int(max(0, v - CROP)), int(min(self.info.width, u + CROP)),
                int(min(self.info.height, v + CROP))]

    def ask_list(self, image):
        reply = self.worker.ask({'jpeg': base64.b64encode(bytes(image.data)).decode()})
        return reply if reply and 'objects' in reply else None

    @staticmethod
    def nearest(objs, uv):
        if uv is None:
            return None
        best = min(objs, key=lambda o: math.hypot(o['u'] - uv[0], o['v'] - uv[1]), default=None)
        return best if best and math.hypot(best['u'] - uv[0], best['v'] - uv[1]) <= LIST_NEAR else None

    def label(self, request, response):
        """/perception/label: 지금 사진 한 장으로 localizer 후보 전부에 종류 · 자세(--list 전용)."""
        image, c = self.fresh_image(), self.candidates
        response.success, response.message = False, '[]'
        if image is None or c is None:
            return response
        reply = self.ask_list(image)
        if reply is None:
            return response
        out = []
        for q in c.poses:  # 후보 z = 꼭대기(잘리면 0): 물체 중심 높이 = z / 2(모르면 3 cm)
            p = q.position
            o = self.nearest(reply['objects'], self.project(c.header.frame_id, p.x, p.y, OBJ_Z, image))
            if o:
                out.append(dict(x=round(p.x, 3), y=round(p.y, 3), category=o['category'], posture=o['posture']))
        response.success, response.message = True, json.dumps(out)
        self.image_pub.publish(image)
        self.result_pub.publish(String(data=json.dumps(dict(
            kind='label', stamp=image.header.stamp.sec + image.header.stamp.nanosec * 1e-9, raw=reply['raw'],
            objects=reply['objects'], labels=out, ms=reply['ms']))))
        self.get_logger().info(f'label: "{reply["raw"]}" -> {len(out)} of {len(c.poses)} candidates ({reply["ms"]} ms)')
        return response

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
        if self.list_mode:
            return self.inspect_list(request, response, image)
        box = self.crop_box(request.target, image)
        reply = self.worker.ask({'jpeg': base64.b64encode(bytes(image.data)).decode(), 'box': box, 'ask': self.ask})
        if not reply or 'probs' not in reply:
            self.get_logger().warning(f'no VLM answer: {reply}')
            return response
        label = max(reply['probs'], key=reply['probs'].get)
        if label == 'none' and reply['margin'] >= self.margin and self.adapter:
            # 12-09 사용자: localizer 는 '어디에 뭔가'만, 진짜 물체인지는 VLM. lora_v2 는 nothing(빈 바닥)을 학습해 확실하면 '없음'
            # -> FSM 이 ignored 로 기억 · 장애물에서 지움(REINSPECT 안 함). 주관식(어댑터 없음)은 빈 바닥 0 % 라 예전처럼 모름
            response.present = False
            label = 'nothing'
        elif label == 'none' or reply['margin'] < self.margin:
            label = 'unknown'
        if self.save:
            self.dump(image, box, request.target, reply, label)
        response.category = CATEGORY.get(label, '')
        response.confidence = 1.0 if response.category else 0.0
        ranked = ' '.join(f'{k} {v:.2f}' for k, v in sorted(reply['probs'].items(), key=lambda kv: -kv[1]))
        why = ('top is none (floor)' if max(reply['probs'], key=reply['probs'].get) == 'none'
               else f"margin {reply['margin']:.2f} < {self.margin:.2f}") if label == 'unknown' else f"margin {reply['margin']:.2f}"
        response.detail = f'{ranked}; {why} -> {label}'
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

    def inspect_list(self, request, response, image):
        """v8: 사진 전체 목록에서 목표(중심 높이 z / 2)에 가장 가까운 답. 없거나 none 이면 '모름'(present 는 true)."""
        p = request.target.pose.position
        uv = self.project(request.target.header.frame_id, p.x, p.y, OBJ_Z, image)
        reply = self.ask_list(image)
        o = self.nearest(reply['objects'], uv) if reply else None
        response.category = o['category'] if o else ''
        response.confidence = 1.0 if o else 0.0
        raw = reply['raw'] if reply else 'no answer'
        response.detail = (f'"{raw}" at {[round(x) for x in uv] if uv else "off-image"} -> '
                           + (f"{o['category']} posture {o['posture']}" if o else 'unknown'))
        self.image_pub.publish(image)
        self.result_pub.publish(String(data=json.dumps(dict(
            kind='inspect', stamp=image.header.stamp.sec + image.header.stamp.nanosec * 1e-9, target=[round(p.x, 3), round(p.y, 3)],
            uv=uv, raw=raw, objects=reply['objects'] if reply else [], label=o['category'] if o else 'unknown',
            posture=o['posture'] if o else '', category=response.category, ms=reply['ms'] if reply else 0))))
        self.get_logger().info(f'inspect: {response.detail}')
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
    ap.add_argument('--list', action='store_true', default=os.environ.get('VLM_LIST') == '1',
                    help='v8 multi-object LoRA: list every object in the full image ($VLM_LIST=1)')
    ap.add_argument('--adapter', default=os.environ.get('VLM_ADAPTER', ''),
                    help='LoRA folder for vlm_worker (label-score fine-tune, e.g. lora_v2/epoch_3; $VLM_ADAPTER)')
    args, _ = ap.parse_known_args()
    if not args.python:
        ap.error('--python (or VLM_PYTHON): the VLM venv Python, e.g. vla/.venv_vlm/bin/python')
    rclpy.init()
    worker = Worker(os.path.expanduser(args.python), os.path.expanduser(args.adapter) if args.adapter else '', args.list)
    if not worker.ready:
        raise SystemExit('vlm_worker did not start: the --python venv needs torch and transformers (+ peft for --adapter)')
    node = VlmNode(worker, args.ask, args.save, args.margin, worker.ready.get('adapter') or '')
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
