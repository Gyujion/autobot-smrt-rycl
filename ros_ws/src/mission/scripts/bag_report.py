#!/usr/bin/env python3
"""bag_report: bagall 로 찍은 미션 bag 하나를 시간순으로 풀어 보는 분석기(12-09).

    python3 bag_report.py <bag 폴더> [--frames DIR] [--from S] [--to S]

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/bag_report.py. ROS 환경(source install/setup.bash)에서 실행.
출력(시각은 첫 /mission/state 기준 s):
  1. 타임라인: 상태 전이 · /mission/fault · /mission/event(판단) · /perception/inspect_result(VLM 점수 · 결과),
     상태마다 로봇 위치(/amcl_pose)
  2. 상태별 주행: Nav2 명령(/cmd_vel_nav) 개수, 전진 · 후진 · 제자리 회전 비율, 전진 <-> 후진 뒤집힘
  3. localizer 판정(/perception/candidates_debug): 상태별 후보 · 뺀 이유(box · box_memory · bin_zone · wall) 개수,
     기억한 상자 자리
  4. 마지막 기억(/mission/memory)
--frames DIR: INSPECT 마다 판정에 쓴 영상(/perception/inspect_image)을 DIR/inspect_<시각>.jpg 로 저장.
주의: rosbag2_py 의 토픽 필터는 5 분마다 나뉜 다음 파일에서 풀릴 수 있어서(12-09) 필터 없이 읽고 이름으로 거름.
옛 bag(새 디버그 토픽 없음)도 있는 것만 보여 줌.
"""
import argparse
import bisect
import collections
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ('/mission/state', '/mission/fault', '/mission/event', '/mission/memory', '/perception/inspect_result',
          '/perception/inspect_image', '/perception/candidates_debug', '/cmd_vel_nav', '/amcl_pose')


def read(uri, frames):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in TOPICS if t in types and (frames or t != '/perception/inspect_image')]
    cls = {t: get_message(types[t]) for t in want}
    out = collections.defaultdict(list)
    while r.has_next():
        topic, data, t = r.read_next()
        if topic in cls:
            out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out, sorted(set(TOPICS) - set(types))


def drive_stats(cmds):
    if not cmds:
        return ''
    v = [c.twist.linear.x if hasattr(c, 'twist') else c.linear.x for c in cmds]
    w = [c.twist.angular.z if hasattr(c, 'twist') else c.angular.z for c in cmds]
    fwd = sum(x > 0.005 for x in v)
    back = sum(x < -0.005 for x in v)
    turn = sum(abs(x) <= 0.005 and abs(y) > 0.1 for x, y in zip(v, w))
    signs = [1 if x > 0.005 else -1 for x in v if abs(x) > 0.005]
    flips = sum(a != b for a, b in zip(signs, signs[1:]))
    idle = len(v) - fwd - back - turn  # 거의 0: MPPI 가 못 고르고 기어가는 중(12-09 vx_min 0)이면 많음
    return f'{len(v)} cmds: fwd {fwd}, back {back}, turn-in-place {turn}, ~zero {idle}, fwd<->back flips {flips}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('--frames', help='save each INSPECT image here')
    ap.add_argument('--from', dest='t0', type=float, default=-1e9)
    ap.add_argument('--to', dest='t1', type=float, default=1e9)
    a = ap.parse_args()
    d, missing = read(a.bag, a.frames)
    if not d['/mission/state']:
        raise SystemExit('no /mission/state in this bag')
    T0 = d['/mission/state'][0][0]
    rel = lambda t: t - T0
    print(f'bag {a.bag}\n  missing topics (older bag or node not running): {missing or "none"}')

    amcl = d['/amcl_pose']
    at = [t for t, _ in amcl]

    def where(t):
        if not amcl:
            return ''
        i = min(max(bisect.bisect_right(at, t) - 1, 0), len(amcl) - 1)
        p = amcl[i][1].pose.pose
        yaw = math.degrees(math.atan2(2 * p.orientation.w * p.orientation.z, 1 - 2 * p.orientation.z ** 2))
        return f' @({p.position.x:.2f}, {p.position.y:.2f}, {yaw:.0f}°)'

    # 1. 타임라인
    rows = [(t, 'STATE', m.data + where(t)) for t, m in d['/mission/state']]
    rows += [(t, 'FAULT', m.data) for t, m in d['/mission/fault']]
    rows += [(t, 'event', m.data) for t, m in d['/mission/event']]
    for t, m in d['/perception/inspect_result']:
        r = json.loads(m.data)
        probs = ' '.join(f'{k} {v:.2f}' for k, v in sorted(r.get('probs', {}).items(), key=lambda kv: -kv[1]))
        rows.append((t, 'VLM', f"target {r.get('target')} -> {r.get('label')} ({probs}; margin {r.get('margin')})"))
    print('\n== 1. timeline ==')
    for t, kind, text in sorted(rows):
        if a.t0 <= rel(t) <= a.t1:
            print(f'{rel(t):7.1f}  {kind:5s}  {text}')

    # 2. 상태별 주행
    states = d['/mission/state']
    spans = []  # 같은 상태가 1 s 안에 이어지면(빈 반복) 한 줄로 묶음
    for i, (t, m) in enumerate(states):
        end = states[i + 1][0] if i + 1 < len(states) else math.inf
        if spans and spans[-1][2].split(' x')[0] == m.data and t - spans[-1][1] < 1.0 and end - t < 1.0:
            n = int(spans[-1][2].split(' x')[1]) + 1 if ' x' in spans[-1][2] else 2
            spans[-1] = (spans[-1][0], end, f'{m.data} x{n}')
        else:
            spans.append((t, end, m.data))
    cmd = d['/cmd_vel_nav']
    ct = [t for t, _ in cmd]
    print('\n== 2. Nav2 driving per state ==')
    for t0, t1, name in spans:
        c = [m for _, m in cmd[bisect.bisect_left(ct, t0):bisect.bisect_left(ct, t1)]]
        if c:
            print(f'{rel(t0):7.1f}  {name:12s} {min(t1, ct[-1]) - t0:6.1f} s  {drive_stats(c)}')

    # 3. localizer 판정
    dbg = d['/perception/candidates_debug']
    if dbg:
        print('\n== 3. localizer clusters per state (verdict counts) ==')
        dt = [t for t, _ in dbg]
        for t0, t1, name in spans:
            n = collections.Counter()
            for _, m in dbg[bisect.bisect_left(dt, t0):bisect.bisect_left(dt, t1)]:
                n.update(c['verdict'] + ('(edge)' if c['edge'] else '') for c in json.loads(m.data)['clusters'])
            if n:
                print(f'{rel(t0):7.1f}  {name:12s} {dict(n)}')
        boxes = json.loads(dbg[-1][1].data).get('boxes')  # 12-09 저녁 localizer 에서 상자 기억을 뺌(옛 bag 만 있음)
        if boxes is not None:
            print(f'  remembered boxes at the end: {boxes}')

    # 4. 마지막 기억
    if d['/mission/memory']:
        print('\n== 4. last memory ==')
        for o in json.loads(d['/mission/memory'][-1][1].data):
            print(f"  ({o['x']:.2f}, {o['y']:.2f}) {o['category'] or '?':7s} {o['status']}")

    if a.frames:
        Path(a.frames).mkdir(parents=True, exist_ok=True)
        for t, m in d['/perception/inspect_image']:
            (Path(a.frames) / f'inspect_{rel(t):07.1f}.jpg').write_bytes(bytes(m.data))
        print(f"\n{len(d['/perception/inspect_image'])} INSPECT images -> {a.frames}")


if __name__ == '__main__':
    main()
