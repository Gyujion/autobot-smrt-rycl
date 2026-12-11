#!/usr/bin/env python3
"""Offline (teacher-forced) eval of a sim-trained SmolVLA on recorded real episodes.

Same metrics as the team's eval_offline.py (mean |error| over joints, rad):
  h1  = chunk[0] vs action[t];  h10 = mean of chunk[k] vs action[t+k], k<10
  end0 / endj2 = chunk[49] vs action[min(49, T-1)] from frame 0 (all joints / joint2 only)
Real data is in follower encoder angles; our sim model works in true angles, so state and
action are converted with the measured sag model (sim_vla_v2 README section 5).
Extra: end0_mm = fingertip distance of the frame-0 chunk end (planner FK).
"""
import argparse, glob, io, json, os
import numpy as np, torch
from PIL import Image
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
import sim_vla_plan as P

G = 9.81
M3, C3X, C3Z = 0.1116, 0.00958, 0.11128
L3X, L3Z = 0.024, 0.128
M4, C4X, C4Z = 0.1043, 0.09924, 0.0
L4X, L4Z = 0.124, 0.0
M5, C5X, C5Z = 0.3044, 0.03937, 0.02306
SAG = (0.0548, 0.0513)


def sag(q):
    q = np.asarray(q, float)
    x = lambda px, pz, a: px * np.cos(a) + pz * np.sin(a)
    q2, q3, q4 = q[..., 1], q[..., 2], q[..., 3]
    a3, a4 = q2 + q3, q2 + q3 + q4
    j3x = x(L3X, L3Z, q2)
    x4 = j3x + x(C4X, C4Z, a3)
    x5 = j3x + x(L4X, L4Z, a3) + x(C5X, C5Z, a4)
    t2 = G * (M3 * x(C3X, C3Z, q2) + M4 * x4 + M5 * x5)
    t3 = G * (M4 * (x4 - j3x) + M5 * (x5 - j3x))
    out = np.zeros_like(q)
    out[..., 1], out[..., 2] = SAG[0] * t2, SAG[1] * t3
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--episodes', nargs='+', required=True, help='scenario folders (each with episodes/ep_*)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--every', type=int, default=10)
    ap.add_argument('--jpeg', type=int, default=60, help='re-encode quality (robot topic is q60); 0 = as stored')
    ap.add_argument('--no-sag', action='store_true')
    a = ap.parse_args()

    policy = SmolVLAPolicy.from_pretrained(a.ckpt).to('cuda').eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    fk = P.Planner().arm.fk
    tip = lambda q: fk(np.asarray(q, float))[:3, 3]
    conv = (lambda q: q) if a.no_sag else (lambda q: q + sag(q))

    rows = []
    for sc in a.episodes:
        for d in sorted(glob.glob(os.path.join(sc, 'episodes', 'ep_*'))):
            z = np.load(d + '/data.npz'); task = json.load(open(d + '/meta.json'))['task']
            S, A = conv(z['state']), conv(z['action']); T = len(A)
            for t in range(0, T, a.every):
                im = Image.open(f'{d}/rgb/{t:05d}.jpg').convert('RGB')
                if a.jpeg:
                    b = io.BytesIO(); im.save(b, 'JPEG', quality=a.jpeg); im = Image.open(b).convert('RGB')
                x = torch.from_numpy(np.asarray(im).copy()).permute(2, 0, 1).float() / 255.0
                torch.manual_seed(1000); policy.reset()
                batch = pre({'observation.state': torch.from_numpy(S[t].astype(np.float32)),
                             'observation.images.camera1': x, 'task': task})
                with torch.inference_mode():
                    out = post(policy.predict_action_chunk(batch))
                if isinstance(out, dict): out = out['action']
                c = out.squeeze(0).float().cpu().numpy()
                k = min(10, T - t)
                r = dict(scenario=os.path.basename(sc.rstrip('/')), episode=os.path.basename(d), t=t,
                         h1=float(np.abs(c[0] - A[t]).mean()),
                         h10=float(np.abs(c[:k] - A[t:t + k]).mean()))
                if t == 0:
                    e = min(49, T - 1)
                    r.update(end0=float(np.abs(c[49] - A[e]).mean()), endj2=float(abs(c[49, 1] - A[e, 1])),
                             end0_mm=float(np.linalg.norm(tip(c[49]) - tip(A[e])) * 1000),
                             end_pred=c[49].round(3).tolist(), end_true=A[e].round(3).tolist())
                rows.append(r)
            print(d, f"h10 {np.mean([r['h10'] for r in rows if r['episode'] == os.path.basename(d) and r['scenario'] == os.path.basename(sc.rstrip('/'))]):.3f}", flush=True)

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'rows.jsonl'), 'w') as f:
        for r in rows: f.write(json.dumps(r) + '\n')
    m = lambda k: np.mean([r[k] for r in rows if k in r])
    s = f"{a.ckpt}\nh1 {m('h1'):.3f}  h10 {m('h10'):.3f}  end0 {m('end0'):.3f}  endj2 {m('endj2'):.3f}  end0_mm median {np.median([r['end0_mm'] for r in rows if 'end0_mm' in r]):.0f}"
    open(os.path.join(a.out, 'summary.txt'), 'w').write(s + '\n'); print(s)


if __name__ == '__main__':
    main()
