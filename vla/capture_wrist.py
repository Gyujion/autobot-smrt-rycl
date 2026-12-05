#!/usr/bin/env python3
"""capture_wrist.py : 로봇 손목 D435 영상 토픽에서 사진을 저장 (VLM 평가·학습용 이미지 수집).

실행 위치: 노트북, ROS 2 Lyrical source + 팀 DDS 설정을 한 창 (venv 아님, 시스템 python3)
  source /opt/ros/lyrical/setup.bash
  python3 capture_wrist.py --set eval_v1 --label "milk carton" --pose upright --note "초코에몽, 실습실 조명"
키: 엔터 = 1장 저장 / 숫자 N + 엔터 = 0.5초 간격 N장 / q + 엔터 = 종료
저장: ~/autobot_data/vlm_images/<set>/<label>/<세션>_<번호>.jpg + 같은 폴더 meta.jsonl
- 토픽 데이터(JPEG)를 그대로 저장(재압축 없음) → 로봇 실행 때와 같은 화질(JPEG 품질 60)
- best effort·최신 1장만 받음: 파이 녹화를 방해하지 않게. 그래도 로봇 녹화 중에는 실행하지 않는다
"""
import argparse
import datetime as dt
import json
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


class Cap(Node):
    def __init__(self, topic):
        super().__init__('vlm_capture_wrist')
        self.lock = threading.Lock()
        self.data, self.fmt, self.t = None, '', 0.0
        self.create_subscription(CompressedImage, topic, self.cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                            history=HistoryPolicy.KEEP_LAST))

    def cb(self, m):
        with self.lock:
            self.data, self.fmt, self.t = bytes(m.data), m.format, time.time()

    def latest(self):
        with self.lock:
            return self.data, self.fmt, self.t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--set', required=True, help='예: eval_v1 / train_v1 (평가와 학습은 다른 세트·다른 세션)')
    ap.add_argument('--label', required=True, help='can / plastic bottle / milk carton / none')
    ap.add_argument('--pose', default='upright', choices=['upright', 'lying', 'na'])
    ap.add_argument('--cond', default='normal', choices=['normal', 'crushed', 'na'])
    ap.add_argument('--note', default='', help='물품 이름·조명·거리 등')
    ap.add_argument('--topic', default='/camera/color/image_raw/compressed')
    ap.add_argument('--max-age', type=float, default=0.5, help='이보다 오래된 영상이면 저장 안 함(s)')
    ap.add_argument('--root', default=os.path.expanduser('~/autobot_data/vlm_images'))
    a = ap.parse_args()

    out = os.path.join(a.root, a.set, a.label)
    os.makedirs(out, exist_ok=True)
    sid = dt.datetime.now().strftime('%m%d_%H%M%S')
    rclpy.init()
    node = Cap(a.topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    t0 = time.time()
    while node.latest()[0] is None:
        if time.time() - t0 > 10:
            raise SystemExit(f'영상 수신 0회: {a.topic} (로봇 start.sh, 노트북 DDS 설정 확인)')
        time.sleep(0.1)
    print(f'[수신 OK] {a.topic} → {out}\n엔터 = 1장, 숫자 N = N장(0.5 s 간격), q = 종료')

    n = 0
    meta = open(os.path.join(out, 'meta.jsonl'), 'a')
    try:
        while True:
            k = input(f'[{a.label}/{a.pose}] {n}장 > ').strip().lower()
            if k == 'q':
                break
            count = int(k) if k.isdigit() else 1
            for _ in range(count):
                data, fmt, t = node.latest()
                age = time.time() - t
                if age > a.max_age:
                    print(f'  건너뜀: 영상 오래됨 {age:.2f} s')
                else:
                    fn = f'{sid}_{n:03d}.jpg'
                    with open(os.path.join(out, fn), 'wb') as f:
                        f.write(data)
                    meta.write(json.dumps(dict(file=fn, set=a.set, label=a.label, pose=a.pose, cond=a.cond,
                                               note=a.note, topic=a.topic, format=fmt, img_age_s=round(age, 3),
                                               time=dt.datetime.now().isoformat(timespec='seconds')),
                                          ensure_ascii=False) + '\n')
                    meta.flush()
                    n += 1
                if count > 1:
                    time.sleep(0.5)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        meta.close()
        print(f'저장 {n}장 → {out}')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
