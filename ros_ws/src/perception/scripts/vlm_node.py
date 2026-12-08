#!/usr/bin/env python3
"""vlm_node(플로우차트, PC GPU): 손목 카메라로 후보 위치의 물체를 판별하는 /perception/inspect 서버.

    ros2 run recycling_perception vlm_node.py --python <VLM venv python> [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/vlm_node.py.
요청 시 TF와 camera_info로 map 목표 위치를 투영하여 최신 손목 컬러 영상을 대상 주변으로 자른다.
대상이 시야 밖이면 전체 영상을 사용한다. SmolVLM2가 can / plastic bottle / carton / nothing을 평가한다.
vlm_worker.py는 VLM 가상환경의 Python으로 실행하며 JSON 한 줄씩 주고받는다.
응답: present는 최상위 라벨이 "nothing"이 아닐 때 true, category는 can | pet | carton,
confidence는 해당 확률(FSM은 0.7 미만이면 판단을 보류하고 REINSPECT, SESSION_HANDOFF 3.4).
pose는 localizer가 검출한 목표에서 0.15 m 이내 후보를 사용하고, 없으면 요청 목표를 그대로 사용한다.
모델이 무거워 매 프레임 실행하지 않고 요청이 있을 때만 추론한다.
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
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
CATEGORY = {'can': 'can', 'plastic bottle': 'pet', 'carton': 'carton'}
CROP = 160  # 대상 중심으로 자를 정사각형 영역의 반쪽 길이(px)
TIMEOUT = 20.0  # 응답 한 번의 제한 시간(s)(라벨 4개를 각각 평가)


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Worker:
    def __init__(self, python):
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH')}
        self.proc = subprocess.Popen([python, '-I', str(HERE / 'vlm_worker.py')], stdin=subprocess.PIPE,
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
    def __init__(self, worker):
        super().__init__('vlm_node')
        self.worker = worker
        self.image = self.info = None
        self.candidates = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # color 는 요청 동안만 구독: 구독자가 없으면 Pi 가 Wi-Fi 로 보내지 않음(PATROL · SCAN · APPROACH 는 depth 만)
        self.create_subscription(CameraInfo, '/camera/wrist/color/camera_info', lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(PoseArray, '/perception/recycling_candidates',
                                 lambda m: setattr(self, 'candidates', m), 1)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=ReentrantCallbackGroup())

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
        if image is None:
            self.get_logger().warning('no wrist image')
            return response
        box = self.crop_box(request.target, image)
        reply = self.worker.ask({'jpeg': base64.b64encode(bytes(image.data)).decode(), 'box': box})
        if not reply or 'probs' not in reply:
            self.get_logger().warning(f'no VLM answer: {reply}')
            return response
        label, p = max(reply['probs'].items(), key=lambda kv: kv[1])
        response.present = label != 'nothing'
        response.category = CATEGORY.get(label, '')
        response.confidence = float(p)
        c = self.candidates
        if c and c.poses:
            t = request.target.pose.position
            near = min(c.poses, key=lambda q: math.hypot(q.position.x - t.x, q.position.y - t.y))
            if math.hypot(near.position.x - t.x, near.position.y - t.y) < 0.15:
                response.pose = PoseStamped(header=c.header, pose=near)
        self.get_logger().info(f'inspect: {reply["probs"]} -> {label} {p:.2f} ({reply["ms"]} ms, crop {box})')
        return response


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--python', default=os.environ.get('VLM_PYTHON'), help='VLM venv python (default $VLM_PYTHON)')
    args, _ = ap.parse_known_args()
    if not args.python:
        ap.error('--python (or VLM_PYTHON): the VLM venv Python, e.g. vla/.venv_vlm/bin/python')
    rclpy.init()
    worker = Worker(os.path.expanduser(args.python))
    if not worker.ready:
        raise SystemExit('vlm_worker did not start: the --python venv needs torch and transformers')
    node = VlmNode(worker)
    node.get_logger().info(f"{worker.ready['model']} on {worker.ready['device']}, loaded in {worker.ready['load_s']} s")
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
