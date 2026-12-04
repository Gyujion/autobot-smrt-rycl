#!/usr/bin/env python3
"""SmolVLM2 in its own venv, no ROS: vlm_node.py starts it and talks one JSON line each way over stdin/stdout.

    <VLM venv>/bin/python -I vlm_worker.py

Goes to autobot-smrt-rycl: ros_ws/src/perception/scripts/vlm_worker.py. The VLM venv is vla/.venv_vlm
(vla/setup_vlm_env.sh: torch + transformers, kept apart from ROS's Python); any venv with torch and transformers >= 5.
Out: {"ready": true, ...} once, then per request {"jpeg": base64, "box": [x0, y0, x1, y1] or null} ->
{"probs": {"can": p, "plastic bottle": p, "carton": p, "nothing": p}, "ms": n}, or {"error": ...}.
Classification as vla/vlm_check_d435.py: softmax over the summed log-probabilities of each label after the prompt.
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
LABELS = ['can', 'plastic bottle', 'carton', 'nothing']
PROMPT = ('What is the main object on the floor in this image? '
          'Answer with exactly one of: can, plastic bottle, carton, nothing.')


def main():
    t0 = time.time()
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    dtype = torch.bfloat16 if device == 'cuda' else torch.float32
    proc = AutoProcessor.from_pretrained(MODEL)
    proc.image_processor.do_image_splitting = False  # one tile: faster, the crop is small anyway
    model = AutoModelForImageTextToText.from_pretrained(MODEL, dtype=dtype).to(device).eval()
    msgs = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': PROMPT}]}]
    prompt = proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)
    enc = lambda text, img: proc(text=[text], images=[[img]], return_tensors='pt').to(device, dtype=dtype)
    print(json.dumps({'ready': True, 'model': MODEL, 'device': device, 'load_s': round(time.time() - t0, 1)}), flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            t = time.time()
            img = Image.open(io.BytesIO(base64.b64decode(req['jpeg']))).convert('RGB')
            if req.get('box'):
                img = img.crop(tuple(req['box']))
            with torch.inference_mode():
                n_prompt = enc(prompt, img)['input_ids'].shape[1]
                scores = []
                for lab in LABELS:
                    e = enc(prompt + ' ' + lab, img)
                    logp = torch.log_softmax(model(**e).logits[0, :-1].float(), -1)
                    tgt = e['input_ids'][0, 1:]
                    scores.append(float(logp.gather(-1, tgt[:, None])[:, 0][n_prompt - 1:].sum()))
            p = torch.softmax(torch.tensor(scores), 0).tolist()
            reply = {'probs': {lab: round(v, 4) for lab, v in zip(LABELS, p)}, 'ms': round((time.time() - t) * 1000)}
        except Exception as e:  # a bad request must not end the worker
            reply = {'error': f'{type(e).__name__}: {e}'}
        print(json.dumps(reply), flush=True)


if __name__ == '__main__':
    main()
