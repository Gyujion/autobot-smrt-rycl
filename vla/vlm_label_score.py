#!/usr/bin/env python3
"""vlm_label_score.py : 이미지 폴더를 SmolVLM2 고정 라벨 점수 방식으로 분류 (오프라인, 카메라 불필요).

자유 답 대신 라벨마다 '프롬프트 + 라벨' 이어쓰기 log-prob를 계산해 가장 높은 라벨을 고른다.
→ "box of milk", "candy bar" 같은 답은 나올 수 없음. 점수 계산 방식은 vlm_check_d435.py 와 같음.

폴더 구조(하위 폴더 이름 = 정답 라벨):  DATA/can/*.jpg  DATA/plastic bottle/*.jpg  DATA/milk carton/*.jpg  DATA/none/*.jpg
실행 예:
  python vlm_label_score.py --data ~/autobot_data/vlm_images/eval_v1
  python vlm_label_score.py --data ~/autobot_data/vlm_images/eval_v1 --labels can "plastic bottle" "paper carton" none --norm mean
결과: results/vlm_label/<시각>/ (trials.jsonl = 이미지별 점수, summary.json = 정확도·혼동행렬·설정)

환경: vla/.venv_vlm (Python 3.12, torch 2.11.0+cu128, transformers 5.24.1). VRAM 약 1.0~1.3 GiB(bf16).
속도: 이미지 1장당 라벨 수만큼 forward(라벨 4개면 약 0.5 s, 추정).
"""
import argparse
import datetime as dt
import glob
import json
import os
import time
from collections import Counter
from pathlib import Path

import torch
from PIL import Image
from transformers import AutoModelForImageTextToText, AutoProcessor

MODEL_ID = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct'
DEFAULT_LABELS = ['can', 'plastic bottle', 'milk carton', 'none']
PROMPT_TMPL = 'What is the main object in this image? Answer with exactly one of: {choices}.'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True, help='라벨별 하위 폴더가 있는 이미지 폴더')
    ap.add_argument('--labels', nargs='+', default=DEFAULT_LABELS, help='후보 라벨(순서대로 프롬프트에 들어감)')
    ap.add_argument('--norm', choices=['sum', 'mean'], default='sum',
                    help='sum = vlm_check_d435.py 와 같음(짧은 라벨이 유리할 수 있음), mean = 토큰 평균')
    ap.add_argument('--margin', type=float, default=0.2, help='1·2위 확률 차 < margin → unknown (가안, 평가 전 v1 고정)')
    ap.add_argument('--no-split', action='store_true', help='이미지 분할 끄기(빠름, 정확도 비교 필요)')
    ap.add_argument('--folder-map', nargs='*', default=[], help='폴더명=라벨 대응, 예: "paper=milk carton" nothing=none')
    ap.add_argument('--out', default='results/vlm_label')
    a = ap.parse_args()

    fmap = dict(x.split('=', 1) for x in a.folder_map)
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    dtype = torch.bfloat16 if dev == 'cuda' else torch.float32
    t0 = time.time()
    proc = AutoProcessor.from_pretrained(MODEL_ID)
    if a.no_split:
        proc.image_processor.do_image_splitting = False
    model = AutoModelForImageTextToText.from_pretrained(MODEL_ID, dtype=dtype).to(dev).eval()
    prompt_text = PROMPT_TMPL.format(choices=', '.join(a.labels))
    msgs = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': prompt_text}]}]
    prompt = proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)
    print(f'[load] {MODEL_ID} {dev} {time.time() - t0:.1f} s'
          + (f', VRAM {torch.cuda.memory_allocated() / 2**30:.2f} GiB' if dev == 'cuda' else ''))

    def enc(text, img):
        return proc(text=[text], images=[[img]], return_tensors='pt').to(dev, dtype=dtype)

    @torch.inference_mode()
    def classify(img):
        n_prompt = enc(prompt, img)['input_ids'].shape[1]
        scores = []
        for lab in a.labels:
            e = enc(prompt + ' ' + lab, img)
            logp = torch.log_softmax(model(**e).logits[0, :-1].float(), -1)
            tgt = e['input_ids'][0, 1:]
            tok = logp.gather(-1, tgt[:, None])[:, 0][n_prompt - 1:]
            scores.append(float(tok.sum() if a.norm == 'sum' else tok.mean()))
        p = torch.softmax(torch.tensor(scores), 0).tolist()
        return dict(zip(a.labels, p))

    paths = sorted(glob.glob(os.path.join(os.path.expanduser(a.data), '*', '*.jpg'))
                   + glob.glob(os.path.join(os.path.expanduser(a.data), '*', '*.png')))
    if not paths:
        raise SystemExit(f'이미지 없음: {a.data}/<라벨>/*.jpg')
    sid = dt.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = Path(a.out) / sid
    out.mkdir(parents=True, exist_ok=True)
    rows, conf = [], Counter()
    with open(out / 'trials.jsonl', 'w') as f:
        for i, path in enumerate(paths):
            folder = os.path.basename(os.path.dirname(path))
            gt = fmap.get(folder, folder)
            t1 = time.perf_counter()
            p = classify(Image.open(path).convert('RGB'))
            ms = (time.perf_counter() - t1) * 1000
            top = sorted(p.items(), key=lambda kv: -kv[1])
            margin = top[0][1] - top[1][1]
            pred = top[0][0] if margin >= a.margin else 'unknown'
            conf[(gt, pred)] += 1
            r = dict(image=path, gt=gt, pred=pred, top1=top[0][0], margin=round(margin, 4),
                     probs={k: round(v, 4) for k, v in p.items()}, latency_ms=round(ms, 1))
            rows.append(r)
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
            print(f'[{i + 1}/{len(paths)}] {gt:15s} → {pred:15s} margin {margin:.2f}  {ms:.0f} ms  {os.path.basename(path)}')

    cols = a.labels + ['unknown']
    gts = sorted({r['gt'] for r in rows})
    per = {g: dict(n=sum(conf[(g, c)] for c in cols), correct=conf[(g, g)]) for g in gts}
    for g in per:
        per[g]['acc'] = round(per[g]['correct'] / per[g]['n'], 3) if per[g]['n'] else None
    summary = dict(time=sid, model=MODEL_ID, data=a.data, prompt=prompt_text, labels=a.labels, norm=a.norm,
                   margin_thr=a.margin, no_split=a.no_split, n=len(rows),
                   accuracy=round(sum(r['gt'] == r['pred'] for r in rows) / len(rows), 3),
                   top1_accuracy=round(sum(r['gt'] == r['top1'] for r in rows) / len(rows), 3),
                   unknown=sum(r['pred'] == 'unknown' for r in rows), per_class=per,
                   confusion={g: {c: conf[(g, c)] for c in cols} for g in gts},
                   latency_ms_mean=round(sum(r['latency_ms'] for r in rows) / len(rows), 1))
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False))
    w = 15
    print('\nGT \\ pred'.ljust(w + 1) + ''.join(c[:13].ljust(w) for c in cols) + 'acc')
    for g in gts:
        print(g[:14].ljust(w) + ''.join(str(conf[(g, c)]).ljust(w) for c in cols) + str(per[g]['acc']))
    print(f"정확도 {summary['accuracy']} (top1 {summary['top1_accuracy']}, unknown {summary['unknown']}/{len(rows)})"
          f"  평균 {summary['latency_ms_mean']} ms  → {out}")


if __name__ == '__main__':
    main()
