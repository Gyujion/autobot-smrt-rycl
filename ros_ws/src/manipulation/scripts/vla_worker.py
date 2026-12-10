#!/usr/bin/env python3
"""별도 가상환경에서 ROS 없이 SmolVLA 실행. vla_node.py가 시작하고 표준 입출력으로 JSON 한 줄씩 주고받음.

    <VLA venv>/bin/python -I vla_worker.py <policy dir>

저장 위치: autobot-smrt-rycl/ros_ws/src/manipulation/scripts/vla_worker.py.
VLA 가상환경은 vla/.venv(vla/setup_env.sh, lerobot 0.7과 smolvla)이다.
<policy dir>는 미세조정 체크포인트의 pretrained_model 디렉터리(설정, 가중치, 전처리·후처리기)이다.
입력 이름과 크기는 체크포인트 설정(config.json input_features)에서 읽는다: 학습과 배포의 입력이 같아야 하므로
이미지 키(예: observation.images.camera1)와 observation.state 크기를 추측하지 않는다.
12-08 기준 데이터셋 = 팀 시연 v3(vla/robot/teleop2lerobot.py): observation.images.camera1, state = joint1..4 (rad),
action = 다음 joint1..4 절대 목표값(그리퍼 없음, 그리퍼는 FSM 이 닫음). 예전 5개(+그리퍼) 체크포인트도 그대로 읽힌다.
select_action이 청크 큐를 직접 관리하여 한 번에 50스텝을 추론하고 호출마다 하나씩 반환한다.
출력: 최초 한 번 {"ready": true, "image_key": ..., "state_dim": n, "action_dim": n, ...}. 이후 {"reset": true} -> {"ok": true},
{"jpeg": base64, "state": [n], "task": str} -> {"action": [n], "ms": n}. 오류 시 {"error": ...}.
"debug": true 이면 새 청크를 추론한 스텝에만 {"chunk": [[n] x n_action_steps](이번 action 포함, rad), "tokens": 모델에 들어간 지시문,
"seen": 모델이 보는 영상(512x512 패딩 리사이즈) jpeg base64} 를 더 붙임(vla_node --dump).
12-10 v4(teleop_v4_0, vla_node 기본): {"jpeg", "state", "task", "whole": true, "seed": n} -> {"chunk": [[n] x 50], "ms": n}.
매번 정책 초기화 + 시드 고정 후 predict_action_chunk 로 청크 하나를 통째로 돌려줌(수용님 vla_run_v4.py infer() 와 같음).
"""
import base64
import io
import json
import sys
import time

import numpy as np
import torch
from PIL import Image


def main():
    path = sys.argv[1]
    t0 = time.time()
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy, resize_with_pad
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(path).to(device).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=path)
    feats = policy.config.input_features
    image_key = next(k for k in feats if k.startswith('observation.images.'))  # 손목 카메라 하나로 학습
    state_dim = feats['observation.state'].shape[0]
    action_dim = policy.config.output_features['action'].shape[0]
    print(json.dumps({'ready': True, 'policy': path, 'device': device, 'image_key': image_key, 'state_dim': state_dim,
                      'action_dim': action_dim, 'load_s': round(time.time() - t0, 1)}), flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            if req.get('reset'):
                policy.reset()
                print(json.dumps({'ok': True}), flush=True)
                continue
            t = time.time()
            img = np.asarray(Image.open(io.BytesIO(base64.b64decode(req['jpeg']))).convert('RGB'), np.float32) / 255.0
            obs = {image_key: torch.from_numpy(img).permute(2, 0, 1)[None],
                   'observation.state': torch.tensor(req['state'][:state_dim], dtype=torch.float32)[None],
                   'task': req['task']}
            if req.get('whole'):  # v4: 청크 통째로(평활화 · 검사는 vla_node 의 adapter_v4)
                torch.manual_seed(int(req.get('seed', 1000)))
                policy.reset()
                with torch.inference_mode():
                    out = post(policy.predict_action_chunk(pre(obs)))
                if isinstance(out, dict):
                    out = out['action']
                out = out.reshape(-1, out.shape[-1]).float().cpu().numpy()
                print(json.dumps({'chunk': [[float(v) for v in row[:action_dim]] for row in out],
                                  'ms': round((time.time() - t) * 1000)}), flush=True)
                continue
            new_chunk =len(policy._queues['action']) == 0  # 큐가 비었으면 이번 호출이 청크 50 스텝을 새로 추론
            with torch.inference_mode():
                batch = pre(obs)
                raw = policy.select_action(batch)
                action = post(raw)
            reply = {'action': [float(v) for v in action.reshape(-1)[:action_dim]], 'ms': round((time.time() - t) * 1000)}
            if req.get('debug') and new_chunk:
                with torch.inference_mode():
                    chunk = post(torch.cat([raw] + list(policy._queues['action']), 0))
                reply['chunk'] = [[round(float(v), 4) for v in row[:action_dim]] for row in chunk.reshape(len(chunk), -1)]
                ids, mask = batch['observation.language.tokens'][0], batch['observation.language.attention_mask'][0].bool()
                reply['tokens'] = policy.model.vlm_with_expert.processor.tokenizer.decode(ids[mask])
                w, h = policy.config.resize_imgs_with_padding
                seen = resize_with_pad(obs[image_key], h, w, pad_value=0)[0].permute(1, 2, 0).clamp(0, 1).numpy()
                buf = io.BytesIO()
                Image.fromarray((seen * 255).astype(np.uint8)).save(buf, 'JPEG', quality=90)
                reply['seen'] = base64.b64encode(buf.getvalue()).decode()
        except Exception as e:  # 잘못된 요청 하나 때문에 worker가 종료되면 안 됨
            reply = {'error': f'{type(e).__name__}: {e}'}
        print(json.dumps(reply), flush=True)


if __name__ == '__main__':
    main()
