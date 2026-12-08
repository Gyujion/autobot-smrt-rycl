#!/usr/bin/env python3
"""dryrun_offline_v3.py : SmolVLA 4차원 오프라인 드라이런 (로봇 전송 없음, 노트북만).

v3 teleop 데이터셋 프레임 → 전처리 → predict_action_chunk → 후처리(원출력 [50,4]) → 어댑터 v1.0-4d → JSONL.
체크포인트 여러 개(2k/4k/6k)를 같은 입력·같은 시드로 비교한다.

확인 항목
  ① 입력: state 4 + camera1 1대가 그대로 들어가는지(config input_features는 베이스 state[6]·camera1~3)
  ② 출력 모양 (50,4), 단위(rad)
  ③ 녹화 action 대비 관절 오차: 앞 10스텝(1 s)·30스텝(3 s)·50스텝 MAE
  ④ 끝점 오차: chunk 마지막 vs 녹화 회차 마지막 action(잡기 직전 자세). 회차가 50보다 짧으면 마지막 값으로 채움
     → FK 끝점 거리(cm)도 함께(FK 기준 확인 필요, adapter_v3 머리말)
  ⑤ 어댑터 v1.0-4d 통과율, 지연시간, 최대 VRAM
❗ 학습에 쓴 회차로 보는 것이므로 "맞춤 정도·파이프라인 확인"이지 일반화 성능이 아님(분리 평가 세트 없음).
   일반화는 초코 데이터(미학습 물체)·실물 단위 시험으로 본다.

실행 환경: 노트북 ~/git/team_project/autobot-smrt-rycl/vla/.venv (Python 3.12, lerobot 0.7.0, CUDA 12.8).
예상 VRAM 약 1.5~2.5 GB(체크포인트 1개씩 올림). 학습이 돌고 있으면 함께 약 6 GB → 학습 끝난 뒤 실행 권장.

예)
  python robot/dryrun_offline_v3.py --ckpts ~/autobot_data/train/teleop_v3_2_s6k/checkpoints/{002000,004000,006000}/pretrained_model
"""
import argparse
import datetime
import gc
import json
import os
import time
import traceback

import numpy as np
import torch

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

from adapter_v3 import ADAPTER, adapt, fk


def ckpt_name(p):
    parts = os.path.normpath(p).split(os.sep)
    return '/'.join(parts[-4:-1]) if len(parts) >= 4 else p   # 예: teleop_v3_2_s6k/checkpoints/002000


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ckpts', nargs='+', required=True, help='.../checkpoints/NNNNNN/pretrained_model (여러 개)')
    ap.add_argument('--repo-id', default='local/autobot_teleop_v3_2')
    ap.add_argument('--root', default=os.path.expanduser('~/autobot_data/lerobot/teleop_v3_2'))
    ap.add_argument('--n-episodes', type=int, default=24, help='전체에서 고르게 고를 회차 수')
    ap.add_argument('--episodes', type=int, nargs='*', help='회차 번호 직접 지정(주면 --n-episodes 무시)')
    ap.add_argument('--frames', type=int, nargs='+', default=[0, 10, 20], help='회차 안 프레임 번호(10 fps)')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/dryrun'))
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    run_id = 'dry4_' + datetime.datetime.now().strftime('%m%d_%H%M%S')
    log_path = os.path.join(a.out, f'{run_id}.jsonl')
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'

    # 1) 입력을 한 번만 읽어 둔다(영상 디코딩이 느림). 모든 체크포인트가 같은 입력을 본다.
    ds = LeRobotDataset(a.repo_id, root=a.root)
    ep = np.array([int(x) for x in ds.hf_dataset['episode_index']])
    act = np.array([np.asarray(x, dtype=np.float32) for x in ds.hf_dataset['action']])
    eps_all = np.unique(ep)
    eps = a.episodes if a.episodes else sorted({int(eps_all[i]) for i in np.linspace(0, len(eps_all) - 1, a.n_episodes).round().astype(int)})
    samples = []
    t0 = time.time()
    for e in eps:
        idx = np.flatnonzero(ep == e)
        start, end = int(idx[0]), int(idx[-1]) + 1
        for fr in a.frames:
            gi = start + fr
            if gi >= end:
                continue
            item = ds[gi]
            obs = {k: v for k, v in item.items() if k.startswith('observation.')}
            obs['task'] = item['task']
            gt = act[gi:end]
            samples.append(dict(ep=int(e), frame=fr, gi=gi, obs=obs, gt=gt, final=act[end - 1],
                                state=item['observation.state'].numpy().astype(np.float32)))
    print(f'[{run_id}] 입력 {len(samples)}개 (회차 {len(eps)} × 프레임 {a.frames}) 읽기 {time.time() - t0:.0f} s')
    print('[dataset] features:', {k: list(ds.features[k]['shape']) for k in ds.features if k.startswith(('observation', 'action'))})

    summary = {}
    f = open(log_path, 'a')
    for ck in a.ckpts:
        ck = os.path.expanduser(ck)
        name = ckpt_name(ck)
        policy = SmolVLAPolicy.from_pretrained(ck)
        policy.to(dev).eval()
        cfg = policy.config
        print(f'\n=== {name}')
        print('[config] input_features :', {k: list(v.shape) for k, v in cfg.input_features.items()})
        print('[config] output_features:', {k: list(v.shape) for k, v in cfg.output_features.items()})
        print('[config] chunk_size', cfg.chunk_size, '/ n_action_steps', cfg.n_action_steps,
              '/ empty_cameras', getattr(cfg, 'empty_cameras', None))
        pre, post = make_pre_post_processors(cfg, pretrained_path=ck)
        if dev == 'cuda':
            torch.cuda.reset_peak_memory_stats()

        rows = []
        for s in samples:
            rec = dict(run_id=run_id, time=datetime.datetime.now().isoformat(timespec='seconds'),
                       mode='dryrun_offline', sent=False, env='offline_dataset',
                       input_source=f"{a.repo_id} ep{s['ep']} frame{s['frame']}", model=ck, adapter=ADAPTER,
                       seed=a.seed, task=s['obs']['task'], state=s['state'].round(5).tolist(),
                       input_shapes={k: list(v.shape) for k, v in s['obs'].items() if torch.is_tensor(v)})
            try:
                torch.manual_seed(a.seed)
                policy.reset()
                batch = pre(dict(s['obs']))
                t1 = time.perf_counter()
                with torch.inference_mode():
                    out = policy.predict_action_chunk(batch)
                if dev == 'cuda':
                    torch.cuda.synchronize()
                lat = (time.perf_counter() - t1) * 1000
                out = post(out)
                if isinstance(out, dict):
                    out = out['action']
                chunk = out.squeeze(0).float().cpu().numpy()                 # [T,4] 원출력
                T = len(chunk)
                gt = s['gt'][:T]
                gt_pad = np.concatenate([gt, np.repeat(s['final'][None], T - len(gt), 0)]) if len(gt) < T else gt
                err = np.abs(chunk[:, :4] - gt_pad)
                mae10, mae30, mae50 = (err[:k].mean(0) for k in (10, 30, T))
                end_err = np.abs(chunk[-1, :4] - s['final'])
                end_cm = float(np.linalg.norm(fk(chunk[-1, :4]) - fk(s['final'])) * 100)
                _, ok, reasons, notes = adapt(chunk, s['state'])
                rec.update(raw_shape=list(chunk.shape), raw_chunk=chunk.round(5).tolist(), ok=ok,
                           n_reasons=len(reasons), reasons=reasons[:10], notes=notes, latency_ms=round(lat, 1),
                           mae10=mae10.round(4).tolist(), mae30=mae30.round(4).tolist(), mae50=mae50.round(4).tolist(),
                           end_err=end_err.round(4).tolist(), end_cm=round(end_cm, 2))
                rows.append(rec)
                print(f"ep{s['ep']:3d} f{s['frame']:2d} {chunk.shape} ok={int(ok)} MAE10 {mae10.mean():.3f} "
                      f"MAE50 {mae50.mean():.3f} 끝 {end_err.mean():.3f} rad/{end_cm:4.1f} cm {lat:4.0f} ms"
                      + (f'  거부: {reasons[0]}' if reasons else ''))
            except Exception as ex:
                rec.update(ok=False, error=repr(ex))
                print(f"ep{s['ep']} f{s['frame']} 오류: {ex!r}")
                traceback.print_exc()
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            f.flush()

        vram = torch.cuda.max_memory_allocated() / 2**30 if dev == 'cuda' else 0
        good = [r for r in rows if 'error' not in r]
        f0 = [r for r in good if r['input_source'].endswith('frame0')]
        mean = lambda key, rs: round(float(np.mean([np.mean(r[key]) for r in rs])), 4) if rs else None
        summary[name] = dict(n=len(samples), n_error=len(samples) - len(good),
                             adapter_pass=f"{sum(r['ok'] for r in good)}/{len(samples)}",
                             mae10=mean('mae10', good), mae30=mean('mae30', good), mae50=mean('mae50', good),
                             mae10_joint=np.mean([r['mae10'] for r in good], 0).round(4).tolist() if good else None,
                             end_rad_f0=mean('end_err', f0),
                             end_cm_f0_med=round(float(np.median([r['end_cm'] for r in f0])), 2) if f0 else None,
                             latency_ms_med=round(float(np.median([r['latency_ms'] for r in good])), 1) if good else None,
                             vram_gb=round(vram, 2))
        del policy, pre, post
        gc.collect()
        if dev == 'cuda':
            torch.cuda.empty_cache()
    f.close()

    print(f'\n[{run_id}] 요약 (전송 안 함, 학습 회차 기준)  기록 → {log_path}')
    print(f"{'체크포인트':<38}{'통과':>8}{'MAE10':>8}{'MAE30':>8}{'MAE50':>8}{'끝rad':>8}{'끝cm':>7}{'ms':>6}{'GB':>6}")
    for k, v in summary.items():
        print(f"{k:<38}{v['adapter_pass']:>8}{v['mae10']!s:>8}{v['mae30']!s:>8}{v['mae50']!s:>8}"
              f"{v['end_rad_f0']!s:>8}{v['end_cm_f0_med']!s:>7}{v['latency_ms_med']!s:>6}{v['vram_gb']!s:>6}")
    with open(os.path.join(a.out, f'{run_id}_summary.json'), 'w') as sf:
        json.dump(dict(run_id=run_id, args=vars(a), adapter=ADAPTER, episodes=eps, summary=summary),
                  sf, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
