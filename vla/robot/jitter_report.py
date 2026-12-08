#!/usr/bin/env python3
"""jitter_report.py : vla_run 회차별 좌우 흔들림 비교 (joint1 위주, 로봇 불필요).

<out>/<run_id>.jsonl 의 cmd_exec(보낸 명령)와 state(chunk 시작 측정값)를 이어 붙여 계산.
- j1_range : 보낸 joint1 명령의 최대-최소(rad)
- drift    : chunk별 joint1 명령 평균의 최대-최소(rad). 계획을 다시 세우며 천천히 밀려간 정도
- hf_std   : joint1 명령 - 5스텝 이동평균 의 표준편차(rad). 한 chunk 안의 잔떨림
  (12/4: j1_rev(방향 전환 횟수)는 잔떨림까지 세어 비교에 쓸모없어 뺌)
- j1_out   : 학습 데이터 범위(-0.0153~0.2651) 밖 명령 스텝 수
- jump     : chunk 경계에서 명령이 튄 최대 크기(이전 chunk 마지막 → 다음 chunk 첫 스텝, rad)
실행: python jitter_report.py vla_1204_152220 vla_1204_xxxxxx ...
"""
import json
import os
import sys

import numpy as np

OUT = os.path.expanduser('~/autobot_data/vla_runs')
J1_DATA = (-0.0153, 0.2651)   # can_v1 데이터의 joint1 범위(12/4 확인)


def report(run_id):
    recs = [json.loads(l) for l in open(os.path.join(OUT, f'{run_id}.jsonl'))]
    recs = [r for r in recs if r.get('sent')]
    if not recs:
        return f'{run_id}: 전송된 chunk 없음'
    cmd = np.concatenate([np.array(r['cmd_exec']) for r in recs])
    j1 = cmd[:, 0]
    means = [float(np.mean(np.array(r['cmd_exec'])[:, 0])) for r in recs]
    drift = max(means) - min(means)
    hf = float(np.std((j1 - np.convolve(j1, np.ones(5) / 5, mode='same'))[2:-2]))
    jumps = [np.abs(np.array(recs[i + 1]['cmd_exec'][0][:4]) - np.array(recs[i]['cmd_exec'][-1][:4])).max()
             for i in range(len(recs) - 1)]
    lat = [r['latency_ms'] for r in recs]
    run = {}
    rp = os.path.join(OUT, 'runs.jsonl')
    for l in open(rp):
        x = json.loads(l)
        if x.get('run_id') == run_id: run = x
    return (f"{run_id}  exec {run.get('exec_steps')}  fixed_noise {run.get('fixed_noise', False)}  "
            f"chunks {len(recs)}  steps {len(j1)}  j1_range {j1.max() - j1.min():.3f}  drift {drift:.3f}  hf_std {hf:.4f}  "
            f"j1_out {int(np.sum((j1 < J1_DATA[0]) | (j1 > J1_DATA[1])))}  jump {max(jumps, default=0):.3f}  "
            f"lat_med {np.median(lat):.0f} ms  result {run.get('result')}  dur {run.get('duration_s')} s")


if __name__ == '__main__':
    for rid in sys.argv[1:]:
        print(report(rid))
