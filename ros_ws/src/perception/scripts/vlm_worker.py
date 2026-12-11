#!/usr/bin/env python3
"""별도 가상환경에서 ROS 없이 SmolVLM2 실행. vlm_node.py가 시작하고 표준 입출력으로 JSON 한 줄씩 주고받음.

    <VLM venv>/bin/python -I vlm_worker.py [--adapter <LoRA 폴더>]

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/vlm_worker.py.
VLM 가상환경은 vla/.venv_vlm(vla/setup_vlm_env.sh: torch + transformers, ROS Python과 분리).
torch와 transformers >= 5가 있는 다른 가상환경도 사용할 수 있다.

판정 방식(12-08, 실물 시연 첫 프레임 150 장으로 고름: handoff_tools/vlm_demo_eval):
  "What is this object?" 라고 묻고 답이 "The object is a" 로 시작한다고 정한 뒤, 그 뒤에 각 종류의 동의어(SYNONYMS)가
  올 점수(토큰 평균 log 확률)를 종류별로 log-sum-exp 해 softmax. 종류 이름 = VLA 지시문 단어(can | bottle | carton).
  모델 말버릇대로 답하게 해서 자유 답만큼 맞고(150 장 top1 0.91), 답은 항상 정해진 종류 중 하나.
  예전 "Answer with exactly one of: ..." 라벨 점수는 같은 150 장을 전부 can 으로 답했음(0.33).
  none(바닥) 점수도 같이 내지만 물체 유무는 깊이(localizer)로 정한다(팀 결정): vlm_node 는 none 1 등을 '모름' 으로 다룸.
--adapter <LoRA 폴더>(12-09, 김혜민 · mission.launch 의 기본): 객관식 라벨 점수로 미세조정한 LoRA(예: lora_v2/epoch_3)를 불러와
  학습 때와 같은 방식으로 판정. "... Answer with exactly one of: can, plastic bottle, carton, nothing." 질문 뒤에
  각 라벨이 올 점수(토큰 log 확률 합)를 softmax, 이미지 분할 켬(vla/vlm_label_score.py 기본값과 같음).
  eval_v2(observe 128 장, 전체 영상) 0.984. 주관식(위 방식)에 같은 LoRA 를 쓰면 0.62 라 질문을 바꿈.
  출력 키는 위와 같음(can | bottle | carton | none). 어댑터에는 VLM 가상환경의 peft 가 필요.
--list(12-11, v8 다중 물체 LoRA, autobot_vlm_v8 README): 자르지 않은 손목 사진 한 장에 LIST_QUESTION 을 물어 보이는 물체를
  모두 '종류 자세 x y' (x, y 0~99 = 사진 속 중심)로 생성. 분할 끔 + 긴 변 512(학습 조건, 둘 다 필요). 약 0.5 s.
  요청 {"jpeg": ...} -> {"objects": [{"category": can|pet|carton, "posture": standing|lying, "u": px, "v": px}], "ok", "raw", "ms"}.
  상자는 모름(세 종류 중 하나로 답할 수 있음), 실제 빈 바닥 'none' 은 검증 전.
출력: 최초 한 번 {"ready": true, ...}. 이후 요청마다
{"jpeg": base64, "box": [x0, y0, x1, y1] 또는 null, "ask": bool} ->
{"probs": {"can": p, "bottle": p, "carton": p, "box": p, "none": p}, "margin": 1등-2등, "ms": n}
(+ "ask" 면 기록용 자유 답 "answer"). 오류 시 {"error": ...}.
"""
import argparse
import base64
import io
import json
import re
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
# --adapter: 종류 -> LoRA 학습 라벨, 질문(vla/vlm_label_score.py PROMPT_TMPL 과 같음)
LABELS = {'can': 'can', 'bottle': 'plastic bottle', 'carton': 'carton', 'none': 'nothing'}
LABEL_QUESTION = 'What is the main object in this image? Answer with exactly one of: ' + ', '.join(LABELS.values()) + '.'
# --list(v8): 학습 문장 그대로(한 글자라도 바꾸면 학습 조건과 달라짐)
LIST_QUESTION = ('List every object in this image from left to right. For each one give its type (can, plastic bottle, carton), '
                 'its pose (standing, lying) and its position x y from 0 to 99.')
ITEM = re.compile(r'^(can|plastic bottle|carton) (standing|lying) (\d{1,2}) (\d{1,2})$')
LIST_CATEGORY = {'can': 'can', 'plastic bottle': 'pet', 'carton': 'carton'}


def parse_list(text, w=640, h=480):
    """v8 답 -> (물체 목록, 모든 항목이 형식에 맞는지). 'none' = 빈 목록."""
    out, ok = [], True
    if text.strip() == 'none':
        return out, ok
    for item in text.strip().split(';'):
        m = ITEM.match(item.strip())
        if not m:
            ok = False
            continue
        out.append(dict(category=LIST_CATEGORY[m[1]], posture=m[2], u=(int(m[3]) + .5) * w / 100, v=(int(m[4]) + .5) * h / 100))
    return out, ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--adapter', default='', help='LoRA folder (label-score fine-tune); empty = synonyms scoring')
    ap.add_argument('--list', action='store_true', help='v8 multi-object LoRA: list every object in the full image')
    args = ap.parse_args()
    t0 = time.time()
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    dtype = torch.bfloat16 if device == 'cuda' else torch.float32
    proc = AutoProcessor.from_pretrained(MODEL)
    if not args.adapter or args.list:
        proc.image_processor.do_image_splitting = False  # 타일 하나만 사용: 잘라낸 영상이 작으므로 더 빠름(v8 은 학습 조건)
    if args.list:
        proc.image_processor.size = {'longest_edge': 512}  # v8 학습 조건
    model = AutoModelForImageTextToText.from_pretrained(MODEL, dtype=dtype).to(device).eval()
    if args.adapter:
        from peft import PeftModel
        model = PeftModel.from_pretrained(model, args.adapter).eval()
    msgs = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': QUESTION}]}]
    question = proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)
    prefixed = question + ' ' + PREFIX
    msgs = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': LABEL_QUESTION}]}]
    label_question = proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)
    enc = lambda text, img: proc(text=[text], images=[[img]], return_tensors='pt').to(device, dtype=dtype)

    def tokens(prompt, n0, word, img):  # prompt 뒤 word 토큰들의 log 확률
        e = enc(prompt + ' ' + word, img)
        logp = torch.log_softmax(model(**e).logits[0, :-1].float(), -1)
        return logp.gather(-1, e['input_ids'][0, 1:][:, None])[:, 0][n0 - 1:]

    msgs = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': LIST_QUESTION}]}]
    list_question = proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)
    eos = proc.tokenizer.convert_tokens_to_ids('<end_of_utterance>')
    print(json.dumps({'ready': True, 'model': MODEL, 'adapter': args.adapter, 'list': args.list, 'device': device,
                      'load_s': round(time.time() - t0, 1)}), flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            t = time.time()
            img = Image.open(io.BytesIO(base64.b64decode(req['jpeg']))).convert('RGB')
            if args.list:  # v8: 자르지 않은 전체 사진, 생성
                with torch.inference_mode():
                    e = enc(list_question, img)
                    out = model.generate(**e, max_new_tokens=70, do_sample=False, eos_token_id=eos)
                raw = proc.batch_decode(out[:, e['input_ids'].shape[1]:], skip_special_tokens=True)[0].strip()
                objs, ok = parse_list(raw, *img.size)
                print(json.dumps({'objects': objs, 'ok': ok, 'raw': raw, 'ms': round((time.time() - t) * 1000)}), flush=True)
                continue
            if req.get('box'):
                img = img.crop(tuple(req['box']))
            scores = {}
            with torch.inference_mode():
                if args.adapter:
                    n0 = enc(label_question, img)['input_ids'].shape[1]
                    for cls, lab in LABELS.items():
                        scores[cls] = float(tokens(label_question, n0, lab, img).sum())
                else:
                    n0 = enc(prefixed, img)['input_ids'].shape[1]
                    for cls, words in SYNONYMS.items():
                        s = [float(tokens(prefixed, n0, w, img).mean()) for w in words]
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
