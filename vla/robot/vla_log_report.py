#!/usr/bin/env python3
"""vla_log_report: bag 하나에서 VLA 회차 기록(/autobot/vla_log)을 꺼내 회차별로 정리(12/11, 발제 재현 기록).

    python3 vla_log_report.py <bag 폴더> [--storage mcap] [--chunks] [--json 출력.jsonl]

ROS 환경(source /opt/ros/lyrical/setup.bash)에서 실행. VLA venv 없이 시스템 Python으로 됨(모델을 올리지 않음).
/autobot/vla_log(std_msgs/String JSON)는 vla_pick_server.py 가 발행:
  - chunk 기록: trial_id, chunk, task, model, adapter, input_source, raw_chunk(원출력), cmd_exec(변환값),
    ok · reasons(거부 사유), sent(전송 여부), latency_ms
  - 회차 요약(kind=run_summary, PR #62부터): result, approach_end, n_chunks, n_sent, approach_s, model_path, data, seed, env
출력: 회차마다 한 줄(명령문 · 결과 · chunk 수 · 전송 수 · 거부 사유 · 모델) + 빠진 것 경고.
--chunks: chunk마다 한 줄 더(전송 여부, 거부 사유 첫 개, 추론 ms, 손끝 이동 cm).
--json: 회차 요약을 jsonl 로 저장(runs.jsonl 과 비교용).
주의: bag_report.py 와 같이 토픽 필터 없이 읽고 이름으로 거름(5 분마다 나뉜 파일에서 필터가 풀릴 수 있음, 12-09).
"""
import argparse
import collections
import datetime
import json

import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

TOPIC = '/autobot/vla_log'


def read(uri, storage):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage), rosbag2_py.ConverterOptions('', ''))
    topics = {t.name for t in r.get_all_topics_and_types()}
    recs = []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic != TOPIC:
            continue
        try:
            rec = json.loads(deserialize_message(data, String).data)
        except json.JSONDecodeError as e:
            print(f'  ! JSON 아님({e}) at {t * 1e-9:.3f}')
            continue
        rec['_bag_t'] = t * 1e-9
        recs.append(rec)
    return recs, TOPIC in topics


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--storage', default='mcap', help='bag 저장 형식(mcap | sqlite3)')
    ap.add_argument('--chunks', action='store_true', help='chunk마다 한 줄씩도 출력')
    ap.add_argument('--json', help='회차 요약을 이 jsonl 파일로 저장')
    a = ap.parse_args()

    recs, has_topic = read(a.bag, a.storage)
    print(f'bag {a.bag}')
    if not has_topic:
        print(f'  {TOPIC} 토픽이 bag에 없음 → 녹화 토픽에 {TOPIC}를 넣었는지 확인')
        return
    chunks, summary = collections.defaultdict(list), {}
    for r in recs:
        tid = r.get('trial_id', '?')
        if r.get('kind') == 'run_summary':
            summary[tid] = r
        else:
            chunks[tid].append(r)
    trials = sorted(set(chunks) | set(summary), key=lambda t: min(
        [c['_bag_t'] for c in chunks.get(t, [])] + ([summary[t]['_bag_t']] if t in summary else [])))
    print(f'  기록 {len(recs)}개, VLA 회차 {len(trials)}개 (회차 요약 있음 {len(summary)}개)\n')
    out = []
    for tid in trials:
        cs = sorted(chunks.get(tid, []), key=lambda c: c.get('chunk', 0))
        s = summary.get(tid, {})
        task = s.get('task') or (cs[0].get('task') if cs else '?')
        model = s.get('model') or (cs[0].get('model') if cs else '?')
        rejected = [c for c in cs if not c.get('ok', True)]
        n_sent = sum(bool(c.get('sent')) for c in cs)
        when = datetime.datetime.fromtimestamp(min([c['_bag_t'] for c in cs] + ([s['_bag_t']] if s else [])))
        line = (f'[{tid}] {when:%H:%M:%S} "{task}" | 결과 {s.get("result", "요약 없음")} '
                f'(끝 {s.get("approach_end", "?")}, {s.get("approach_s", "?")} s) | chunk {len(cs)} · 전송 {n_sent}')
        if rejected:
            line += f' | 거부: {rejected[0].get("reasons", ["?"])[:1]}'
        if s.get('message') and s.get('result') != 'approach_done':
            line += f' | {s["message"]}'
        line += f' | 모델 {model}, 어댑터 {s.get("adapter") or (cs[0].get("adapter") if cs else "?")}'
        print(line)
        if not s:
            print('    ! 회차 요약(run_summary) 없음: PR #62 전 서버이거나 회차 도중 녹화가 끝남')
        if s and s.get('n_chunks') is not None and s['n_chunks'] != len(cs):
            print(f'    ! 요약 chunk {s["n_chunks"]}개 ≠ bag chunk {len(cs)}개(녹화 시작 전 chunk가 있었을 수 있음)')
        if a.chunks:
            for c in cs:
                rs = c.get('reasons') or []
                print(f'    chunk {c.get("chunk")}: 전송 {c.get("sent")} ok {c.get("ok")} '
                      f'추론 {c.get("latency_ms")} ms 손끝 {c.get("ee_move_cm")} cm'
                      + (f' 거부 {rs[0]}' if rs else ''))
        out.append(dict(trial_id=tid, task=task, model=model, result=s.get('result'), approach_end=s.get('approach_end'),
                        approach_s=s.get('approach_s'), n_chunks_bag=len(cs), n_sent_bag=n_sent,
                        rejected=[c.get('reasons', [])[:1] for c in rejected], has_summary=bool(s)))
    if a.json:
        with open(a.json, 'w') as f:
            for o in out:
                f.write(json.dumps(o, ensure_ascii=False) + '\n')
        print(f'\n저장: {a.json}')


if __name__ == '__main__':
    main()
