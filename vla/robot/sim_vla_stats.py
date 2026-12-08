#!/usr/bin/env python3
"""sim_vla_stats.py : the distribution table of the sim dataset plan (autobot, 시뮬 데이터셋 계획), same code for the real
teleop recordings and the sim ones, so the two can be compared number for number.

  python3 sim_vla_stats.py ~/autobot_data/grid_20261208_1133/grid --save real_base.json     # freeze the real baseline
  python3 sim_vla_stats.py ~/autobot_data/sim_vla_v4/1_raw --ref real_base.json              # sim vs real, pass / FAIL
  python3 sim_vla_stats.py --plan ~/autobot_data/sim_vla_v4/plan.json --ref real_base.json   # teacher only (no Isaac)
  python3 sim_vla_stats.py ~/autobot_data/sim_vla_v4/1_raw --labels                          # + end pose at the named object

Input: any folder holding <...>/episodes/ep_*/{meta.json, data.npz, rgb/}. Real episodes with a frame gap (dt_max
> 0.2 s) are left out. Each metric is a distribution: median, p5, p95. Pass (with --ref): median within 15 % of the
real one (or within an absolute slack for values near 0) and the p5-p95 width at least 70 % of the real one.
Image metrics use frame 0 (the arm at the start pose, the scene as the policy first sees it) and the last frame.
"""
import argparse, glob, json, os
import numpy as np

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
STILL = 0.01             # rad per frame: below this a frame counts as still (start / end still frames)


def still_head(S):
    d = np.abs(np.diff(S, axis=0)).max(1)
    return int(np.argmax(d >= STILL)) if (d >= STILL).any() else len(d)


def lag(S, A):
    """frames k (0-3) that best map action[t] onto state[t + k]"""
    errs = [np.abs(S[k:, 1:3] - A[:len(A) - k, 1:3]).mean() for k in range(4)]
    return int(np.argmin(errs))


def image_stats(path):
    import cv2
    bgr = cv2.imread(path)
    if bgr is None:
        return None
    rgb = bgr[..., ::-1].astype(np.float32)
    top = rgb[:240]                                     # upper half: floor and objects, no gripper
    grey = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    hsv = cv2.cvtColor(bgr[:240], cv2.COLOR_BGR2HSV).astype(np.float32)
    # noise: residual against a 3x3 median on the flat-ish floor (upper half), robust std
    g = grey[:240]; res = g - cv2.medianBlur(g.astype(np.uint8), 3).astype(np.float32)
    return dict(R=float(top[..., 0].mean()), G=float(top[..., 1].mean()), B=float(top[..., 2].mean()),
                luma=float(grey.mean()), luma_std=float(g.std()), sat=float(hsv[..., 1].mean()),
                sharp=float(cv2.Laplacian(g, cv2.CV_32F).var()), noise=float(1.4826 * np.median(np.abs(res))),
                bottom=float(grey[400:].mean()))


def episode_rows(root):
    rows = []
    for m in sorted(glob.glob(os.path.join(os.path.expanduser(root), '**', 'episodes', 'ep_*', 'meta.json'), recursive=True)):
        d = os.path.dirname(m); meta = json.load(open(m))
        if not meta.get('success', True):
            continue
        z = np.load(f'{d}/data.npz'); S, A, ts = z['state'].astype(float), z['action'].astype(float), z['timestamp'].astype(float)
        if len(S) < 10 or np.diff(ts).max() > 0.2:
            continue
        r = dict(path=d, task=meta['task'], lying='lying' in meta['task'], S0=S[0], n=len(S), lag=lag(S, A),
                 head=still_head(S), tail=still_head(S[::-1]), speed=np.abs(np.diff(S, axis=0)) / np.diff(ts)[:, None])
        if 'cam_t' in z:
            r['age'] = ts - z['cam_t'].astype(float)
        imgs = sorted(glob.glob(f'{d}/rgb/*.jpg'))
        r['img0'], r['img1'] = image_stats(imgs[0]), image_stats(imgs[-1])
        rows.append(r)
    return rows


def plan_rows(path):
    """teacher plan only: 10 Hz samples of the command in the encoder frame (no images, ages or lags)"""
    import sim_vla_plan as P
    rows = []
    for e in json.load(open(os.path.expanduser(path)))['episodes']:
        sp = P.spline(e); t = np.arange(0, e['T'] + 0.45, 0.1)
        A = P.to_encoder(sp(np.minimum(t, e['T'])))
        rows.append(dict(task=e['task'], lying='lying' in e['task'], S0=A[0], n=len(A), head=still_head(A), tail=still_head(A[::-1]),
                         speed=np.abs(np.diff(A, axis=0)) * 10))
    return rows


def dist(x):
    x = np.asarray(x, float)
    return dict(med=float(np.median(x)), p5=float(np.percentile(x, 5)), p95=float(np.percentile(x, 95)), n=int(len(x)))


def table(rows):
    T = {}
    S0 = np.array([r['S0'] for r in rows])
    for j in range(4):
        T[f'start_{JOINTS[j]}'] = dist(S0[:, j])
    T['start_still'] = dist([r['head'] for r in rows])
    T['end_still'] = dist([r['tail'] for r in rows])
    for lying in (False, True):
        T['length_' + ('lying' if lying else 'standing')] = dist([r['n'] / 10 for r in rows if r['lying'] == lying])
    sp = np.vstack([r['speed'] for r in rows])
    for j in range(4):
        T[f'speed_{JOINTS[j]}'] = dist(sp[:, j])
    if all('lag' in r for r in rows):
        lags = np.array([r['lag'] for r in rows])
        T['lag'] = dict(med=float(np.median(lags)), **{f'share{k}': float((lags == k).mean()) for k in range(4)}, n=len(lags))
    if any('age' in r for r in rows):              # the oldest real recordings have no cam_t
        T['image_age'] = dist(np.concatenate([r['age'] for r in rows if 'age' in r]))
    for which in ('img0', 'img1'):
        if all(r.get(which) for r in rows):
            for k in rows[0][which]:
                T[f'{which}_{k}'] = dist([r[which][k] for r in rows])
    return T


SLACK = {'start_still': 1.0, 'end_still': 1.0, 'image_age': 0.01, 'lag': 0.5}   # absolute, where the value is near 0


def compare(T, R):
    print(f'{"metric":22s} {"sim med":>9s} {"real med":>9s} {"sim p5-p95":>17s} {"real p5-p95":>17s}  verdict')
    bad = 0
    for k, r in R.items():
        if k not in T or 'p5' not in r:
            continue
        s = T[k]
        if k.startswith('speed_'):                 # median = still frames and hand tremor (not copied): judge p95
            ok_med = abs(s['p95'] - r['p95']) <= 0.15 * r['p95']
        elif k.startswith('start_joint'):           # start pose: the spread is the point (about 1.5 x real), med absolute
            ok_med = abs(s['med'] - r['med']) <= max(0.01, 0.5 * (r['p95'] - r['p5']))
        else:
            ok_med = abs(s['med'] - r['med']) <= max(0.15 * abs(r['med']), SLACK.get(k, 0.0))
        ok_w = (s['p95'] - s['p5']) >= 0.7 * (r['p95'] - r['p5'])
        bad += not (ok_med and ok_w)
        print(f'{k:22s} {s["med"]:9.3f} {r["med"]:9.3f} {s["p5"]:8.3f}-{s["p95"]:<8.3f} {r["p5"]:8.3f}-{r["p95"]:<8.3f}  '
              f'{"ok" if ok_med and ok_w else "FAIL " + ("med" if not ok_med else "") + (" width" if not ok_w else "")}')
    if 'lag' in R and 'lag' in T:
        print('lag share 0/1/2/3  sim', [round(T['lag'][f'share{k}'], 2) for k in range(4)],
              ' real', [round(R['lag'][f'share{k}'], 2) for k in range(4)])
    print(f'{bad} metric(s) off')
    return bad


def check_labels(root, near=0.04):
    """two-object scenes: the end-pose fingertip (FK of state_true) must sit at the object the task names (within
    near, in the floor plane) and nearer to it than to any other scene object. Returns the failures."""
    import sim_vla_plan as P
    arm, bad, n = P.FastArm(open(P.URDF).read()), [], 0
    for m in sorted(glob.glob(os.path.join(os.path.expanduser(root), '**', 'episodes', 'ep_*', 'meta.json'), recursive=True)):
        meta = json.load(open(m)); sim = meta.get('sim') or {}
        if not meta.get('success') or not sim.get('others'):
            continue
        n += 1
        q = np.load(os.path.join(os.path.dirname(m), 'data.npz'))['state_true'][-1].astype(float)
        tip = arm.fk(q)[:3, 3][:2]
        d_t = float(np.linalg.norm(tip - np.array(sim['target_robot'][:2])))
        d_o = min(float(np.linalg.norm(tip - np.array(o['robot'][:2]))) for o in sim['others'])
        word = meta['task'].split()[-1]
        if not (d_t < near and d_t < d_o and word == sim['cls']):
            bad.append((m, round(d_t, 3), round(d_o, 3), meta['task'], sim['cls']))
    print(f'labels: {n - len(bad)}/{n} two-object episodes end at the named object')
    for b in bad[:20]:
        print('  BAD', *b)
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root', nargs='?', help='folder with episodes/ep_* somewhere below')
    ap.add_argument('--plan', help='teacher plan json instead of recorded episodes')
    ap.add_argument('--save', help='write the table (json) here')
    ap.add_argument('--ref', help='compare against this saved table')
    ap.add_argument('--labels', action='store_true', help='also check the end pose against the named object (sim)')
    a = ap.parse_args()
    if a.labels:
        check_labels(a.root)
    rows = plan_rows(a.plan) if a.plan else episode_rows(a.root)
    print(f'{len(rows)} episodes')
    T = table(rows)
    if a.save:
        json.dump(T, open(os.path.expanduser(a.save), 'w'), indent=1)
        print('saved', a.save)
    if a.ref:
        compare(T, json.load(open(os.path.expanduser(a.ref))))
    elif not a.save:
        for k, v in T.items():
            print(k, {kk: round(vv, 3) for kk, vv in v.items()})


if __name__ == '__main__':
    assert still_head(np.r_[np.zeros((3, 4)), np.ones((2, 4))]) == 2
    assert lag(np.r_[np.zeros((1, 4)), np.arange(20)[:, None] * np.ones(4) * 0.1], np.arange(21)[:, None] * np.ones(4) * 0.1) == 1
    main()
