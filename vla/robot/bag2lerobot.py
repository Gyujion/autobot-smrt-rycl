#!/usr/bin/env python3
"""bag2lerobot.py : demo_pick 녹화(bag, mcap) → LeRobot v3 데이터셋 (lerobot 0.7.0)

입력 : <demos>/meta.jsonl + <demos>/<episode>/*.mcap   (ROS 설치 없이 mcap 라이브러리로 읽음)
출력 : <out>/ (LeRobot 데이터셋) + <out>/autobot_convert_report.json (회차별 품질 검사·제외 사유)

- 시간 기준: /autobot/episode 수신 시각 ~ bag 끝. 15 Hz 격자로 다시 샘플링
- 영상: 손목 컬러 compressed → observation.images.camera1 (격자 시각 직전 프레임 사용)
- state 5 = joint1~4 + gripper_left_joint 측정값 (이름 기준 재정렬, 선형 보간)
- action 5 (--action):
    next = 다음 격자(1/15초 뒤) 측정값   (기본, 실행 시 매 스텝 절대 목표로 보내기 쉬움)
    cmd  = 그 시각까지 보낸 마지막 명령(/autobot/cmd) 목표값 (계단형)
- 품질 검사(에피소드 구간 기준): 컬러 평균 ≥ --min-hz, 프레임 간 최대 간격 ≤ --max-gap
- 명령문: --task-template, 사용 가능 필드 {task} {item} {item_name} {pose} {cond}

예)
  # 1) 품질 검사만 (lerobot 불필요)
  python bag2lerobot.py --demos ~/autobot_data/demos --check-only
  # 2) 변환
  python bag2lerobot.py --demos ~/autobot_data/demos --out ~/autobot_data/lerobot/can_v0 \
      --repo-id local/autobot_can_v0 --overwrite
"""
import argparse, json, os, sys, glob, shutil, io
import numpy as np

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
COLOR_TOPICS = ['/camera/color/image_raw/compressed', '/camera/wrist/color/image_raw/compressed']
ITEM_NAME = {'can': 'can', 'pet': 'plastic bottle', 'paper': 'paper pack', 'carton': 'carton'}


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def read_bag(ep_dir):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    files = sorted(glob.glob(os.path.join(ep_dir, '*.mcap')))
    if not files:
        raise FileNotFoundError('mcap 없음')
    color, js, cmd, ep_t, end_t, color_topic = [], [], [], None, 0, None
    for fn in files:
        with open(fn, 'rb') as f:
            r = make_reader(f, decoder_factories=[DecoderFactory()])
            for schema, ch, m, msg in r.iter_decoded_messages(
                    topics=COLOR_TOPICS + ['/joint_states', '/autobot/cmd', '/autobot/episode']):
                end_t = max(end_t, m.log_time)
                t = ch.topic
                if t in COLOR_TOPICS:
                    color_topic = t
                    color.append((stamp_ns(msg), bytes(msg.data)))
                elif t == '/joint_states':
                    js.append((stamp_ns(msg), dict(zip(msg.name, msg.position))))
                elif t == '/autobot/cmd':
                    cmd.append((stamp_ns(msg), dict(zip(msg.name, msg.position))))
                elif t == '/autobot/episode' and ep_t is None:
                    ep_t = m.log_time
    color.sort(key=lambda x: x[0]); js.sort(key=lambda x: x[0]); cmd.sort(key=lambda x: x[0])
    return dict(color=color, js=js, cmd=cmd, ep_t=ep_t, end_t=end_t, color_topic=color_topic)


def interp_state(js, t_grid):
    """이름 기준 재정렬 + 관절별 선형 보간. 구간 밖은 끝값 유지"""
    out = np.zeros((len(t_grid), len(JOINTS)), np.float64)
    for k, name in enumerate(JOINTS):
        pts = [(t, d[name]) for t, d in js if name in d]
        if len(pts) < 2:
            raise ValueError(f'/joint_states에 {name} 부족({len(pts)})')
        ts = np.array([p[0] for p in pts], np.float64); vs = np.array([p[1] for p in pts])
        out[:, k] = np.interp(t_grid, ts, vs)
    return out


def cmd_targets(cmd, t_grid, init):
    """각 격자 시각까지 받은 마지막 명령(관절별). init = 녹화 시작 전 목표(ready·열림)"""
    cur = dict(init); out = np.zeros((len(t_grid), len(JOINTS))); i = 0
    for g, t in enumerate(t_grid):
        while i < len(cmd) and cmd[i][0] <= t:
            cur.update(cmd[i][1]); i += 1
        out[g] = [cur[j] for j in JOINTS]
    return out


def build_episode(meta, bag, fps, action_mode, min_hz, max_gap):
    """품질 검사 + 격자 생성. 반환: (qc dict, frames 또는 None)"""
    qc = dict(episode=meta['episode'], color_topic=bag['color_topic'])
    if bag['ep_t'] is None:
        qc['reject'] = '/autobot/episode 없음'; return qc, None
    t0, t1 = bag['ep_t'], bag['end_t']
    col = [c for c in bag['color'] if t0 <= c[0] <= t1]
    dur = (t1 - t0) / 1e9
    qc.update(duration_s=round(dur, 2), n_color=len(col), n_js=len([j for j in bag['js'] if t0 <= j[0] <= t1]),
              n_cmd=len(bag['cmd']))
    if len(col) < 2:
        qc['reject'] = f'컬러 프레임 부족({len(col)})'; return qc, None
    ts = np.array([c[0] for c in col], np.float64)
    gaps = np.diff(np.concatenate([[t0], ts, [t1]])) / 1e9
    qc['color_hz'] = round(len(col) / dur, 2); qc['max_gap_s'] = round(float(gaps.max()), 3)
    qc['js_hz'] = round(qc['n_js'] / dur, 1)
    if qc['color_hz'] < min_hz:
        qc['reject'] = f"컬러 {qc['color_hz']} Hz < {min_hz}"
    elif qc['max_gap_s'] > max_gap:
        qc['reject'] = f"프레임 간격 {qc['max_gap_s']} s > {max_gap}"
    elif qc['js_hz'] < 2 * fps:
        qc['reject'] = f"/joint_states {qc['js_hz']} Hz < {2 * fps}"
    if 'reject' in qc:
        return qc, None

    # 15 Hz 격자: 첫 컬러 프레임부터
    n = int((t1 - ts[0]) / 1e9 * fps)
    t_grid = ts[0] + np.arange(n) * (1e9 / fps)
    idx = np.searchsorted(ts, t_grid, side='right') - 1          # 격자 시각 직전 프레임
    state = interp_state(bag['js'], t_grid)
    if action_mode == 'next':
        action = interp_state(bag['js'], t_grid + 1e9 / fps)
    else:
        init = dict(zip(JOINTS[:4], meta['cmd_ready'])); init['gripper_left_joint'] = meta['grip_open']
        action = cmd_targets(bag['cmd'], t_grid, init)
    qc.update(n_frames=n, dup_frames=int(n - len(np.unique(idx))))
    return qc, dict(idx=idx, col=col, state=state.astype(np.float32), action=action.astype(np.float32))


def task_text(meta, tmpl):
    return tmpl.format(task=meta['task'], item=meta['item'], item_name=ITEM_NAME.get(meta['item'], meta['item']),
                       pose=meta.get('pose', 'upright'), cond=meta['cond'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--demos', nargs='+', required=True, help='녹화 폴더 여러 개 가능(예: 시뮬 시범 + 실물 teleop)')
    ap.add_argument('--out', help='LeRobot 데이터셋 저장 폴더')
    ap.add_argument('--repo-id', default='local/autobot_can_v0')
    ap.add_argument('--fps', type=int, default=15)
    ap.add_argument('--action', choices=['next', 'cmd'], default='next')
    ap.add_argument('--since', default='1203', help='이 날짜(MMDD) 이후 회차만. 12/1 이전은 카메라 위치가 달라 제외')
    ap.add_argument('--modes', nargs='+', default=['train'])
    ap.add_argument('--results', nargs='+', default=['success'])
    ap.add_argument('--items', nargs='+', default=None, help='예: can pet paper (기본 전부)')
    ap.add_argument('--min-hz', type=float, default=12.0)
    ap.add_argument('--max-gap', type=float, default=0.3)
    ap.add_argument('--task-template', default='{task}')
    ap.add_argument('--check-only', action='store_true', help='품질 검사만, 데이터셋 만들지 않음')
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args()

    metas = []
    for d in map(os.path.expanduser, a.demos):
        metas += [dict(json.loads(l), _dir=d) for l in open(os.path.join(d, 'meta.jsonl')) if l.strip()]
    report, picked = [], []
    for m in metas:
        ep = m['episode']; why = None
        if ep[:4] < a.since: why = f'날짜 {ep[:4]} < {a.since}'
        elif m.get('mode') not in a.modes: why = f"mode={m.get('mode')}"
        elif m.get('result') not in a.results: why = f"result={m.get('result')}"
        elif a.items and m.get('item') not in a.items: why = f"item={m.get('item')}"
        elif not os.path.isdir(os.path.join(m['_dir'], ep)): why = 'bag 폴더 없음'
        if why:
            report.append(dict(episode=ep, skip=why)); continue
        picked.append(m)

    print(f'후보 {len(picked)}회 / meta {len(metas)}회')
    built = []
    for m in picked:
        try:
            bag = read_bag(os.path.join(m['_dir'], m['episode']))
            qc, fr = build_episode(m, bag, a.fps, a.action, a.min_hz, a.max_gap)
        except Exception as e:
            qc, fr = dict(episode=m['episode'], reject=f'읽기 오류: {e}'), None
        qc['task'] = task_text(m, a.task_template)
        report.append(qc)
        flag = '제외 ' + qc['reject'] if 'reject' in qc else '사용'
        print(f"{m['episode']}  color {qc.get('color_hz')} Hz  gap {qc.get('max_gap_s')} s  "
              f"js {qc.get('js_hz')} Hz  cmd {qc.get('n_cmd')}  frames {qc.get('n_frames')}  → {flag}")
        if fr is not None:
            built.append((m, qc, fr))

    n_ok = len(built)
    print(f'\n사용 {n_ok}회 / 후보 {len(picked)}회  (action={a.action}, fps={a.fps})')
    if a.check_only or not a.out:
        if not a.out: print('--out 없음: 검사만 함')
        return
    if n_ok == 0:
        sys.exit('사용할 회차 없음')

    from PIL import Image
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    out = os.path.expanduser(a.out)
    if os.path.exists(out):
        if not a.overwrite: sys.exit(f'{out} 이미 있음 (--overwrite)')
        shutil.rmtree(out)
    h, w = np.array(Image.open(io.BytesIO(built[0][2]['col'][0][1]))).shape[:2]
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (5,), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (5,), 'names': JOINTS},
        'observation.images.camera1': {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channel']},
    }
    ds = LeRobotDataset.create(repo_id=a.repo_id, fps=a.fps, features=features, root=out,
                               robot_type='tb3_omx_4dof', use_videos=True)
    for k, (m, qc, fr) in enumerate(built):
        cache = {}
        for g in range(len(fr['idx'])):
            i = int(fr['idx'][g])
            if i not in cache:
                cache = {i: np.array(Image.open(io.BytesIO(fr['col'][i][1])).convert('RGB'))}
            ds.add_frame({'observation.state': fr['state'][g], 'action': fr['action'][g],
                          'observation.images.camera1': cache[i], 'task': qc['task']})
        ds.save_episode()
        qc['lerobot_episode_index'] = k
        print(f"저장 {k}: {m['episode']} ({len(fr['idx'])} frames)")
    ds.finalize()
    rep = dict(args=vars(a), joints=JOINTS, n_used=n_ok, episodes=report)
    with open(os.path.join(out, 'autobot_convert_report.json'), 'w') as f:
        json.dump(rep, f, ensure_ascii=False, indent=1)
    print(f'\n완료: {out}  (회차 대응·제외 사유: autobot_convert_report.json)')


if __name__ == '__main__':
    main()
