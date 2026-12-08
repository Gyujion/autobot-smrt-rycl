#!/usr/bin/env python3
"""별도 가상환경에서 ROS 없이 SmolVLA 실행. vla_node.py가 시작하고 표준 입출력으로 JSON 한 줄씩 주고받음.

    <VLA venv>/bin/python -I vla_worker.py <policy dir>

저장 위치: autobot-smrt-rycl/ros_ws/src/manipulation/scripts/vla_worker.py.
VLA 가상환경은 vla/.venv(vla/setup_env.sh, lerobot 0.7과 smolvla)이다.
<policy dir>는 미세조정 체크포인트의 pretrained_model 디렉터리(설정, 가중치, 전처리·후처리기)이다.
입력은 vla/robot/bag2lerobot.py의 데이터셋과 정확히 맞춘다(학습과 배포의 입력이 같아야 함).
observation.images.camera1 = 손목 컬러 영상, observation.state = joint1..4 + gripper_left_joint(rad, m),
task = 작업 문장. action은 다음 joint1..4 + gripper_left_joint의 절대 목표값이다.
select_action이 청크 큐를 직접 관리하여 한 번에 50스텝을 추론하고 호출마다 하나씩 반환한다.
출력: 최초 한 번 {"ready": true, ...}. 이후 {"reset": true} -> {"ok": true},
{"jpeg": base64, "state": [5], "task": str} -> {"action": [5], "ms": n}. 오류 시 {"error": ...}.
"""
import base64
import io
import json
import sys
import time

import numpy as np
import torch
from PIL import Image

IMAGE_KEY = 'observation.images.camera1'


def main():
    path = sys.argv[1]
    t0 = time.time()
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(path).to(device).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=path)
    print(json.dumps({'ready': True, 'policy': path, 'device': device, 'load_s': round(time.time() - t0, 1)}), flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            if req.get('reset'):
                policy.reset()
                print(json.dumps({'ok': True}), flush=True)
                continue
            t = time.time()
            img = np.asarray(Image.open(io.BytesIO(base64.b64decode(req['jpeg']))).convert('RGB'), np.float32) / 255.0
            obs = {IMAGE_KEY: torch.from_numpy(img).permute(2, 0, 1)[None],
                   'observation.state': torch.tensor(req['state'], dtype=torch.float32)[None],
                   'task': req['task']}
            with torch.inference_mode():
                action = post(policy.select_action(pre(obs)))
            reply = {'action': [float(v) for v in action.reshape(-1)[:5]], 'ms': round((time.time() - t) * 1000)}
        except Exception as e:  # 잘못된 요청 하나 때문에 worker가 종료되면 안 됨
            reply = {'error': f'{type(e).__name__}: {e}'}
        print(json.dumps(reply), flush=True)


if __name__ == '__main__':
    main()
