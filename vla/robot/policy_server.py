#!/usr/bin/env python3
"""policy_server.py : SmolVLA inference over a local socket, for Isaac scripts whose python has no lerobot.

Runs in vla/.venv (lerobot 0.7.0). One request = dict(jpg=<JPEG bytes>, state=<float32 (4,)>, task=str, seed=int)
-> reply dict(action=<float32 (50, 4)>, ms=latency). Same input path as vla_run.py: JPEG -> RGB [3,H,W] 0..1 as
observation.images.camera1. Started by sim_vla_collect.py --ckpt (prints SERVER READY when the model is loaded).

  .venv/bin/python robot/policy_server.py --ckpt <.../pretrained_model> --port 7788
"""
import argparse, io, time
from multiprocessing.connection import Listener
import numpy as np
import torch
from PIL import Image
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--port', type=int, default=7788)
    a = ap.parse_args()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(a.ckpt); policy.to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    with Listener(('127.0.0.1', a.port), authkey=b'autobot') as lst:
        print('SERVER READY', flush=True)
        with lst.accept() as conn:
            while True:
                try:
                    req = conn.recv()
                except EOFError:
                    break
                x = torch.from_numpy(np.asarray(Image.open(io.BytesIO(req['jpg'])).convert('RGB')).copy()).permute(2, 0, 1).float() / 255.0
                torch.manual_seed(req.get('seed', 0)); policy.reset()
                batch = pre({'observation.state': torch.from_numpy(np.asarray(req['state'], np.float32)),
                             'observation.images.camera1': x, 'task': req['task']})
                t0 = time.perf_counter()
                with torch.inference_mode():
                    out = policy.predict_action_chunk(batch)
                out = post(out)
                if isinstance(out, dict):
                    out = out['action']
                conn.send(dict(action=out.squeeze(0).float().cpu().numpy(), ms=(time.perf_counter() - t0) * 1000))


if __name__ == '__main__':
    main()
