#!/usr/bin/env python3
"""별도 가상환경에서 ROS 없이 SmolVLM2 실행. vlm_node.py가 시작하고 표준 입출력으로 JSON 한 줄씩 주고받음.

    <VLM venv>/bin/python -I vlm_worker.py

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/vlm_worker.py.
VLM 가상환경은 vla/.venv_vlm(vla/setup_vlm_env.sh: torch + transformers, ROS Python과 분리).
torch와 transformers >= 5가 있는 다른 가상환경도 사용할 수 있다.

판정 방식(12-08, 실물 시연 첫 프레임 150 장으로 고름: handoff_tools/vlm_demo_eval):
  "What is this object?" 라고 묻고 답이 "The object is a" 로 시작한다고 정한 뒤, 그 뒤에 각 종류의 동의어(SYNONYMS)가
  올 점수(토큰 평균 log 확률)를 종류별로 log-sum-exp 해 softmax. 종류 이름 = VLA 지시문 단어(can | bottle | carton).
  모델 말버릇대로 답하게 해서 자유 답만큼 맞고(150 장 top1 0.91), 답은 항상 정해진 종류 중 하나.
  예전 "Answer with exactly one of: ..." 라벨 점수는 같은 150 장을 전부 can 으로 답했음(0.33).
  none(바닥) 점수도 같이 내지만 물체 유무는 깊이(localizer)로 정한다(팀 결정): vlm_node 는 none 1 등을 '모름' 으로 다룸.
출력: 최초 한 번 {"ready": true, ...}. 이후 요청마다
{"jpeg": base64, "box": [x0, y0, x1, y1] 또는 null, "ask": bool} ->
{"probs": {"can": p, "bottle": p, "carton": p, "box": p, "none": p}, "margin": 1등-2등, "ms": n}
(+ "ask" 면 기록용 자유 답 "answer"). 오류 시 {"error": ...}.
"""
import base64
import io
import json
import sys
import time

import torch
from PIL import Image
from transformers import AutoModelForImageTextToText, AutoProcessor

MODEL = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct'
QUESTION = 'What is this object?'
PREFIX = 'The object is a'
# 종류 이름 = VLA 지시문 단어("approach the {can|bottle|carton}"). 동의어는 실물 첫 프레임 자유 답에서 자주 나온 표현
# box(12-09 bag): 경기장 장애물 상자(갈색 골판지 205 x 205 x 70 mm)가 carton 으로 잡혀 수거함 앞을 막음 -> 따로 둠.
# 그래서 carton 에서 그냥 'box' 는 뺌(juice box · box of milk 는 종이팩 표현이라 남김)
SYNONYMS = {'can': ['can', 'soda can', 'can of soda', 'Coca-Cola can'],
            'bottle': ['bottle', 'plastic bottle', 'water bottle', 'bottle of water'],
            'carton': ['carton', 'milk carton', 'juice box', 'box of milk', 'juice carton'],
            'box': ['cardboard box', 'brown box', 'shipping box', 'brown cardboard box'],
            'none': ['floor', 'carpet']}


def main():
    t0 = time.time()
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    dtype = torch.bfloat16 if device == 'cuda' else torch.float32
    proc = AutoProcessor.from_pretrained(MODEL)
    proc.image_processor.do_image_splitting = False  # 타일 하나만 사용: 잘라낸 영상이 작으므로 더 빠름
    model = AutoModelForImageTextToText.from_pretrained(MODEL, dtype=dtype).to(device).eval()
    msgs = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': QUESTION}]}]
    question = proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)
    prefixed = question + ' ' + PREFIX
    enc = lambda text, img: proc(text=[text], images=[[img]], return_tensors='pt').to(device, dtype=dtype)
    print(json.dumps({'ready': True, 'model': MODEL, 'device': device, 'load_s': round(time.time() - t0, 1)}), flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            t = time.time()
            img = Image.open(io.BytesIO(base64.b64decode(req['jpeg']))).convert('RGB')
            if req.get('box'):
                img = img.crop(tuple(req['box']))
            scores = {}
            with torch.inference_mode():
                n0 = enc(prefixed, img)['input_ids'].shape[1]
                for cls, words in SYNONYMS.items():
                    s = []
                    for w in words:
                        e = enc(prefixed + ' ' + w, img)
                        logp = torch.log_softmax(model(**e).logits[0, :-1].float(), -1)
                        tok = logp.gather(-1, e['input_ids'][0, 1:][:, None])[:, 0][n0 - 1:]
                        s.append(float(tok.mean()))
                    scores[cls] = float(torch.logsumexp(torch.tensor(s), 0))
            p = dict(zip(scores, torch.softmax(torch.tensor(list(scores.values())), 0).tolist()))
            top = sorted(p.values(), reverse=True)
            reply = {'probs': {k: round(v, 4) for k, v in p.items()}, 'margin': round(top[0] - top[1], 4)}
            if req.get('ask'):  # 기록용 자유 답(판정에는 안 씀)
                with torch.inference_mode():
                    e = enc(question, img)
                    out = model.generate(**e, max_new_tokens=24, do_sample=False)
                reply['answer'] = proc.batch_decode(out[:, e['input_ids'].shape[1]:], skip_special_tokens=True)[0].strip()
            reply['ms'] = round((time.time() - t) * 1000)
        except Exception as e:  # 잘못된 요청 하나 때문에 worker가 종료되면 안 됨
            reply = {'error': f'{type(e).__name__}: {e}'}
        print(json.dumps(reply), flush=True)


if __name__ == '__main__':
    main()
