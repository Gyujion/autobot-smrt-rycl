#!/usr/bin/env python3
"""vlm_node (flowchart, PC GPU): /perception/inspect, what is at a candidate, from the wrist camera.

    ros2 run recycling_perception vlm_node.py --python <VLM venv python> [--ros-args -p use_sim_time:=true]

Goes to autobot-smrt-rycl: ros_ws/src/perception/scripts/vlm_node.py. On a request the newest wrist colour image is
cropped around the target (map pose projected with the TF and camera_info; the whole image if it is not in view) and
SmolVLM2 (vlm_worker.py, in the VLM venv's Python, one JSON line each way) scores can / plastic bottle / carton /
nothing. Reply: present = the best label is not "nothing"; category can | pet | carton; confidence = its probability
(the FSM holds and REINSPECTs below 0.7, SESSION_HANDOFF 3.4); pose = the localizer's candidate within 0.15 m of the
target, else the target. Inference only on request (the model is too heavy to run on every frame).
"""
import argparse
import base64
import json
import math
import os
import subprocess
import threading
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
CROP = 160  # px half side of the crop around the target
TIMEOUT = 20.0  # s for one answer (four label passes)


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
                self.proc.kill()  # a late line would be read as the next answer
            return reply


class VlmNode(Node):
    def __init__(self, worker):
        super().__init__('vlm_node')
        self.worker = worker
        self.image = self.info = None
        self.candidates = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed',
                                 lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/wrist/color/camera_info', lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(PoseArray, '/perception/recycling_candidates',
                                 lambda m: setattr(self, 'candidates', m), 1)
        self.create_service(Inspect, '/perception/inspect', self.inspect, callback_group=ReentrantCallbackGroup())

    def crop_box(self, target, image):
        """Pixel box around the target in the image, None if it cannot be projected."""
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

    def inspect(self, request, response):
        image = self.image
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
