#!/usr/bin/env python3
"""export_vlm_frames.py : LeRobot 시범 데이터셋 → 에피소드마다 앞부분 프레임을 라벨 폴더에 저장 (VLM 학습 후보용).
실행 환경: vla/.venv (lerobot 0.7.0), GPU 불필요.
예) python export_vlm_frames.py --root ~/autobot_data/lerobot/can_v3 --repo-id local/autobot_can_v3 --out ~/autobot_data/vlm_frames/can_v3
"""
import argparse, os
import numpy as np
from PIL import Image
from lerobot.datasets.lerobot_dataset import LeRobotDataset

LABEL = {'can': 'can', 'plastic bottle': 'plastic bottle', 'paper pack': 'milk carton'}   # VLA item_name → VLM 라벨

ap = argparse.ArgumentParser()
ap.add_argument('--root', required=True)
ap.add_argument('--repo-id', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--frames', type=int, nargs='+', default=[0, 10], help='에피소드 안 프레임 번호(0 = ready 시점)')
a = ap.parse_args()

ds = LeRobotDataset(a.repo_id, root=os.path.expanduser(a.root))
ep = np.array([int(x) for x in ds.hf_dataset['episode_index']])
n = 0
for e in np.unique(ep):
    start = int(np.flatnonzero(ep == e)[0])
    for fr in a.frames:
        item = ds[start + fr]
        task = item['task']                                   # 예: 'pick up the lying can'
        name = next((k for k in LABEL if task.endswith(k)), None)
        if name is None:
            continue
        pose = 'lying' if ' lying ' in task else 'upright'
        img = (item['observation.images.camera1'].permute(1, 2, 0).numpy() * 255).clip(0, 255).astype('uint8')
        d = os.path.join(os.path.expanduser(a.out), LABEL[name]); os.makedirs(d, exist_ok=True)
        Image.fromarray(img).save(os.path.join(d, f'ep{int(e):03d}_f{fr:03d}_{pose}.jpg'), quality=95)
        n += 1
print(f'{n}장 저장 → {a.out}')
