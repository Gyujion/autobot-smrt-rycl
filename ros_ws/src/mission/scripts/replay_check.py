#!/usr/bin/env python3
"""replay_check.py <bag> [--out report.md]: 제출 bag 재현(발제 ⑪). bag 에 저장된 모델 출력 · 관측을 미션이 쓴 것과 같은 검사 코드에
다시 넣어 판정을 다시 계산하고, 그 회차에 기록된 판정과 대조한다(모델 재추론 없음).

  ② 대상 선택 · 보류 : /perception/inspect_result(kind=inspect: VLM 원답 raw · 물체 목록 · 투영점 uv)
                       -> vlm_node.VlmNode.nearest(LIST_NEAR) 로 다시 고름 -> 기록된 category 와 대조(빈 값 = 보류)
  ③ 명령 전송 · 거부 : /autobot/vla_log(kind=step: 원출력 raw · 전송값 cmd · clipped · sent)
                       -> vla_node.LIMITS 로 다시 자름 -> 기록된 cmd · clipped 와, 실제 /arm_controller/joint_trajectory 와 대조
                       (vla_pick_server 단독 시험 bag 의 chunk 기록은 개수 · 거부 수만 셈)
  ④ 배치 완료       : /mission/verify(놓은 뒤 그리퍼 위치 · 전류, VLM 답) -> mission_fsm.place_verdict -> 기록된 verdict 와 대조

    source ros_ws/install/setup.bash && python3 ros_ws/src/mission/scripts/replay_check.py ~/autobot_data/bags/<bag>
"""
import argparse
import json
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

SRC = Path(__file__).resolve().parents[2]
for sub in ('perception/scripts', 'manipulation/scripts', 'mission/scripts'):
    sys.path.insert(0, str(SRC / sub))
from mission_fsm import cell_hits, place_verdict  # noqa: E402  미션과 같은 판정 코드
from vla_node import JOINTS, LIMITS  # noqa: E402
from vlm_node import VlmNode  # noqa: E402

TOPICS = ['/perception/inspect_result', '/autobot/vla_log', '/arm_controller/joint_trajectory', '/mission/verify',
          '/mission/state']


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    t0, out = None, {t: [] for t in TOPICS}
    while r.has_next():
        topic, data, t = r.read_next()
        t0 = t0 or t
        if topic in out:
            out[topic].append(((t - t0) / 1e9, deserialize_message(data, get_message(types[topic]))))
    return out


def vlm_rows(msgs):
    rows = []
    for s, m in msgs:
        d = json.loads(m.data)
        if d.get('kind') != 'inspect':
            continue
        o = VlmNode.nearest(d.get('objects', []), d.get('uv'))
        again = o['category'] if o else ''
        rows.append((s, d.get('target'), d.get('raw'), d.get('category', ''), again))
    return rows


def vla_rows(log_msgs, traj_msgs):
    sent = [(s, list(m.points[0].positions)) for s, m in traj_msgs if m.points and list(m.joint_names) == JOINTS]
    steps, summaries, chunks = [], [], 0
    for s, m in log_msgs:
        d = json.loads(m.data)
        kind = d.get('kind', 'chunk')
        if kind == 'step':
            cmd = [min(max(v, lo), hi) for v, (lo, hi) in zip(d['raw'], LIMITS)]
            clipped = [j for j, a, b in zip(JOINTS, d['raw'], cmd) if a != b]
            near = min(sent, key=lambda p: abs(p[0] - s), default=None)  # 같은 시각에 실제로 나간 명령
            on_wire = near is not None and abs(near[0] - s) < 0.2 and max(abs(a - b) for a, b in zip(near[1], d['cmd'])) < 1e-3
            steps.append(dict(trial=d['trial_id'], step=d['step'], cmd_ok=max(abs(a - b) for a, b in zip(cmd, d['cmd'])) < 1e-3,
                              clip_ok=clipped == d['clipped'], sent=d['sent'], on_wire=on_wire, clipped=bool(clipped)))
        elif kind == 'run_summary':
            summaries.append(d)
        elif kind != 'run_start':  # vla_pick_server 단독 시험 형식(chunk)
            chunks += 1
    return steps, summaries, chunks


def verify_rows(msgs):
    rows = []
    for s, m in msgs:
        d = json.loads(m.data)
        cat = d['vlm_category']
        if d.get('cam'):  # 명세 v2 기록: VLM 원답 + 카메라 자세로 칸 판정(cell_hits)을 다시 계산
            hits = cell_hits(d.get('vlm_detail', ''), d['cam'], d.get('camera_k'), d['slot'])
            cat = d['category'] if d['category'] in hits else d.get('vlm_near_category', '')
        again = place_verdict(d['grip_pos'], d['grip_cur'], cat, d['category'])
        rows.append((s, d['category'], d['slot'], d['verdict'], again, d.get('vlm_detail', '')))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('--out', help='markdown report file')
    a = ap.parse_args()
    data = read(a.bag)
    lines = [f'# 재현 결과: `{Path(a.bag).name}`', '',
             '재계산 = bag 에 저장된 출력을 미션과 같은 검사 코드에 다시 넣음(모델 재추론 아님). 단순 재생 = 기록값을 그대로 읽음.', '']
    vlm = vlm_rows(data['/perception/inspect_result'])
    lines += ['## ② 대상 선택 · 보류 (VLM)', '', '| t (s) | 목표 (map) | VLM 원답 | 기록 | 재계산 | 일치 |', '|---|---|---|---|---|---|']
    lines += [f'| {s:.1f} | {t} | {raw} | {rec or "보류"} | {again or "보류"} | {"O" if rec == again else "X"} |'
              for s, t, raw, rec, again in vlm]
    lines += ['', f'일치 {sum(r[3] == r[4] for r in vlm)} / {len(vlm)}', '']
    steps, summaries, chunks = vla_rows(data['/autobot/vla_log'], data['/arm_controller/joint_trajectory'])
    lines += ['## ③ VLA 명령 전송 · 거부', '', '| 회차 | 스텝 | 전송값 재계산 일치 | clipped 일치 | 잘린 스텝 | 실제 전송 확인 | 결과 | 끝난 이유 |',
              '|---|---|---|---|---|---|---|---|']
    for d in summaries:
        ss = [x for x in steps if x['trial'] == d['trial_id']]
        lines.append(f'| {d["trial_id"]} | {len(ss)} | {sum(x["cmd_ok"] for x in ss)}/{len(ss)} | {sum(x["clip_ok"] for x in ss)}/{len(ss)} '
                     f'| {sum(x["clipped"] for x in ss)} | {sum(x["on_wire"] for x in ss)}/{len(ss)} | '
                     f'{"성공" if d["success"] else "실패"} | {d["reason"]} |')
    if chunks:
        lines.append(f'\nvla_pick_server chunk 기록 {chunks} 개(단독 시험 형식: vla/robot/vla_log_report.py 로 봄)')
    lines.append('')
    ver = verify_rows(data['/mission/verify'])
    lines += ['## ④ 배치 · 그리퍼 분리 판정', '', '| t (s) | 종류 | 칸 | 기록 | 재계산 | 일치 | VLM |', '|---|---|---|---|---|---|---|']
    lines += [f'| {s:.1f} | {c} | {slot} | {rec} | {again} | {"O" if rec == again else "X"} | {det} |'
              for s, c, slot, rec, again, det in ver]
    lines += ['', f'일치 {sum(r[3] == r[4] for r in ver)} / {len(ver)}', '']
    states = [(round(s, 1), m.data) for s, m in data['/mission/state']]
    lines += ['## 상태 전이(단순 재생)', '', ' -> '.join(f'{st}@{s}' for s, st in states) or '(없음)', '']
    text = '\n'.join(lines)
    print(text)
    if a.out:
        Path(a.out).write_text(text)


if __name__ == '__main__':
    main()
