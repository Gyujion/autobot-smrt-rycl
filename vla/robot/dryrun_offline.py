#!/usr/bin/env python3
"""SmolVLA 오프라인 드라이런 (로봇 전송 없음, 노트북만).

LeRobot 데이터셋 프레임 → 전처리 → predict_action_chunk → 후처리(원출력) → 어댑터 검사 → JSONL 기록.
목적: ① 5차원 state + camera1 1대 입력이 그대로 들어가는지(input_features 문제) ② 출력 차원·단위
③ 어댑터 거부 사유 ④ 지연시간·VRAM. 성능 평가가 아님(smoke 체크포인트).

실행 환경: ~/git/team_project/autobot/.venv (Python 3.12, lerobot 0.7.0, CUDA). 예상 VRAM 약 1.5~2.5 GB.
"""
import argparse
import datetime
import json
import time
import traceback

import numpy as np
import torch

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
# 어댑터 v0 한계(rad / m). ⚠ 12/1 URDF 기준값. 팀 URDF(model/waffle.urdf)·controllers.yaml 한계와 대조 필요(확인 필요)
LIMITS = {'joint1': (-2.827, 2.827), 'joint2': (-1.791, 1.571), 'joint3': (-0.942, 1.382),
          'joint4': (-1.791, 2.042), 'gripper_left_joint': (-0.0063, 0.019)}
MARGIN = 0.03    # 관절 한계 안쪽 여유(rad). 그리퍼는 여유 없음
MAX_STEP = 0.1   # 1스텝(1/15 s) 최대 이동량(rad), 관절만. 첫 스텝은 현재 측정값 기준


def check(chunk, state):
    """chunk [T,5], state [5] → (ok, reasons). 하나라도 걸리면 그 chunk는 전송하지 않음."""
    reasons, prev = [], state
    for t, a in enumerate(chunk):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN/inf')
            break
        for i, n in enumerate(NAMES):
            lo, hi = LIMITS[n]
            m = 0.0 if n.startswith('gripper') else MARGIN
            if not (lo + m <= a[i] <= hi - m):
                reasons.append(f't{t} {n}={a[i]:.4f} 범위 밖 [{lo + m:.4f}, {hi - m:.4f}]')
            if i < 4 and abs(a[i] - prev[i]) > MAX_STEP:
                reasons.append(f't{t} {n} 이동 {abs(a[i] - prev[i]):.3f} > {MAX_STEP}')
        prev = a
    return len(reasons) == 0, reasons


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True, help='.../checkpoints/000300/pretrained_model')
    ap.add_argument('--repo-id', default='local/autobot_can_v1')
    ap.add_argument('--root', required=True, help='LeRobot 데이터셋 폴더')
    ap.add_argument('--frames', type=int, nargs='+', default=[0, 30, 60, 90, 120], help='에피소드 안 프레임 번호')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--task', default=None, help='명령문 덮어쓰기(기본: 데이터셋 task)')
    ap.add_argument('--out', default='dryrun_offline.jsonl')
    a = ap.parse_args()

    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    run_id = 'dry_' + datetime.datetime.now().strftime('%m%d_%H%M%S')
    policy = SmolVLAPolicy.from_pretrained(a.ckpt)
    policy.to(dev).eval()
    cfg = policy.config
    print('[config] input_features :', {k: list(v.shape) for k, v in cfg.input_features.items()})
    print('[config] output_features:', {k: list(v.shape) for k, v in cfg.output_features.items()})
    print('[config] chunk_size', cfg.chunk_size, '/ n_action_steps', cfg.n_action_steps,
          '/ empty_cameras', getattr(cfg, 'empty_cameras', None))
    pre, post = make_pre_post_processors(cfg, pretrained_path=a.ckpt)

    ds = LeRobotDataset(a.repo_id, root=a.root)
    print('[dataset] features:', [k for k in ds.features if k.startswith(('observation', 'action'))])
    ep = np.array([int(x) for x in ds.hf_dataset['episode_index']])
    act = np.array([np.asarray(x, dtype=np.float32) for x in ds.hf_dataset['action']])

    if dev == 'cuda':
        torch.cuda.reset_peak_memory_stats()
    n_ok = n_all = 0
    with open(a.out, 'a') as f:
        for e in np.unique(ep):
            idx = np.flatnonzero(ep == e)
            start, end = int(idx[0]), int(idx[-1]) + 1
            for fr in a.frames:
                gi = start + fr
                if gi >= end:
                    continue
                item = ds[gi]
                state = item['observation.state'].numpy().astype(np.float32)
                obs = {k: v for k, v in item.items() if k.startswith('observation.')}
                obs['task'] = a.task or item['task']
                rec = dict(run_id=run_id, time=datetime.datetime.now().isoformat(timespec='seconds'),
                           mode='dryrun_offline', sent=False, env='offline_dataset',
                           input_source=f'{a.repo_id} ep{int(e)} frame{fr}', model=a.ckpt, seed=a.seed,
                           task=obs['task'], state=state.round(5).tolist(),
                           input_shapes={k: list(v.shape) for k, v in obs.items() if torch.is_tensor(v)})
                try:
                    torch.manual_seed(a.seed)
                    policy.reset()
                    batch = pre(obs)
                    t0 = time.perf_counter()
                    with torch.inference_mode():
                        out = policy.predict_action_chunk(batch)
                    if dev == 'cuda':
                        torch.cuda.synchronize()
                    lat = (time.perf_counter() - t0) * 1000
                    out = post(out)
                    if isinstance(out, dict):
                        out = out['action']
                    chunk = out.squeeze(0).float().cpu().numpy()          # [T, 5] 원출력(역정규화 후)
                    ok, reasons = check(chunk, state)
                    gt = act[gi:min(gi + len(chunk), end)]                  # 같은 에피소드의 녹화 action
                    mae = np.abs(chunk[:len(gt)] - gt).mean(0)
                    rec.update(raw_shape=list(chunk.shape), raw_chunk=chunk.round(5).tolist(),
                               command_t0=dict(zip(NAMES, chunk[0].round(5).tolist())),  # 변환값(첫 스텝)
                               ok=ok, n_reasons=len(reasons), reasons=reasons[:10],
                               latency_ms=round(lat, 1), mae_vs_recorded=mae.round(4).tolist())
                    n_ok += ok
                    print(f'ep{int(e)} f{fr:3d}  out {chunk.shape}  ok={ok}  거부사유 {len(reasons):3d}  '
                          f'MAE {np.round(mae, 3).tolist()}  {lat:.0f} ms'
                          + (f'  첫 사유: {reasons[0]}' if reasons else ''))
                except Exception as ex:   # 입력 형식 문제를 그대로 보이게
                    rec.update(ok=False, error=repr(ex))
                    print(f'ep{int(e)} f{fr:3d}  오류: {ex!r}')
                    traceback.print_exc()
                n_all += 1
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')

    vram = torch.cuda.max_memory_allocated() / 2**30 if dev == 'cuda' else 0
    print(f'\n[{run_id}] 통과 {n_ok}/{n_all}  (전송 안 함)  최대 VRAM {vram:.2f} GB  기록 → {a.out}')


if __name__ == '__main__':
    main()
