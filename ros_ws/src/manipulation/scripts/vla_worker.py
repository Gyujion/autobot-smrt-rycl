#!/usr/bin/env python3
"""SmolVLA in its own venv, no ROS: vla_node.py starts it and talks one JSON line each way over stdin/stdout.

    <VLA venv>/bin/python -I vla_worker.py <policy dir>

Goes to autobot-smrt-rycl: ros_ws/src/manipulation/scripts/vla_worker.py. The VLA venv is vla/.venv (vla/setup_env.sh,
lerobot 0.7 with smolvla). <policy dir> = a fine-tuned checkpoint's pretrained_model (config, weights, processors).
The inputs follow the dataset of vla/robot/bag2lerobot.py exactly (training and deployment must match):
observation.images.camera1 = wrist colour, observation.state = joint1..4 + gripper_left_joint (rad, m), task = text;
the action is the next joint1..4 + gripper_left_joint target (absolute). select_action keeps the chunk queue itself:
it infers 50 steps at once and hands them out one per call.
Out: {"ready": true, ...} once; then {"reset": true} -> {"ok": true}; {"jpeg": base64, "state": [5], "task": str}
-> {"action": [5], "ms": n}; or {"error": ...}.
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
        except Exception as e:  # a bad request must not end the worker
            reply = {'error': f'{type(e).__name__}: {e}'}
        print(json.dumps(reply), flush=True)


if __name__ == '__main__':
    main()
