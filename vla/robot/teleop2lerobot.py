#!/usr/bin/env python3
"""teleop2lerobot.py : 리더-팔로워(logicat-teleop armdash) 녹화 → LeRobot v3 데이터셋 (lerobot 0.7.0)

입력 : <run>/episodes/ep_NNNNN/{rgb/00000.jpg..., data.npz, meta.json}   (여러 run 폴더 가능)
출력 : <out>/ (LeRobot 데이터셋) + <out>/autobot_convert_report.json (회차별 검사 결과·제외 사유·대응표)

- 명세 v1.0(v2 데이터): state 4 = 팔로워 joint1~4 측정값, action 4 = 그 시점 팔로워 목표 joint1~4 (rad, URDF), 10 fps(12/7 변경)
- 영상: rgb/*.jpg(640×480) → observation.images.camera1. 녹화 격자(1/fps)를 그대로 사용(재샘플링 없음)
- 명령문: meta.json의 task (armdash --task). 허용 6개 밖이면 제외
- 제외 기준(armcheck와 같은 기준 + 명세 검사):
    success=False(실패) / meta fps ≠ --fps / joints ≠ joint1~4 / 프레임 수 불일치·--min-frames 미만
    프레임 간격 > 1.5T 비율 > 5% / 간격 < 0.2T 비율 > 5% / 영상 나이 중앙값 > 1T
    영상-관절 지연 |lag| ≥ 1 이고 상관 > 0.6 (armcheck lag)
    첫 프레임 state가 v2 시작 자세에서 --max-start-dev rad 이상 벗어남
    영상 크기가 첫 회차와 다름

예)
  # 1) 검사만 (lerobot 불필요, numpy·pillow만)
  python teleop2lerobot.py --runs ~/autobot_data/teleop_data/v2_paper_upright --check-only
  # 2) 변환 (여러 run 합치기)
  python teleop2lerobot.py --runs ~/autobot_data/teleop_data/v2_* \
      --out ~/autobot_data/lerobot/teleop_v2_0 --repo-id local/autobot_teleop_v2_0 --overwrite
"""
import argparse, glob, json, os, re, shutil, sys
import numpy as np

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
START_POSE = np.array([0.0, -0.446, -1.072, 1.985])
TASK_RE = re.compile(r'^pick up the (standing|lying) (can|bottle|carton)$')   # 명세 v1.2(12/8): 공동 데이터 표현으로 통일
# 12/8: 4개 조 공동 데이터(grid·combo) 표현으로 통일. 우리 v3 녹화(upright·paper pack)를 바꿈(원문은 보고서 task_raw)
WORD_MAP = {'upright': 'standing', 'paper pack': 'carton', 'plastic bottle': 'bottle', 'pet': 'bottle'}


def normalize_task(t):
    m = re.match(r'^pick up the (\w+) (.+)$', str(t or '').strip().lower())
    if not m:
        return t
    pose, obj = m.group(1), m.group(2)
    pose = WORD_MAP.get(pose, pose)
    obj = obj if obj in ('can', 'bottle', 'carton') else WORD_MAP.get(obj, obj)
    return f'pick up the {pose} {obj}'


def list_episodes(run):
    root = os.path.join(run, 'episodes') if os.path.isdir(os.path.join(run, 'episodes')) else run
    return sorted(e for e in glob.glob(os.path.join(root, 'ep_*')) if os.path.isfile(os.path.join(e, 'meta.json')))


def frame_paths(ep, n):
    return [os.path.join(ep, 'rgb', f'{k:05d}.jpg') for k in range(n)]


def image_motion(paths):
    """armcheck와 같은 방식: 160×120 흑백 평균 절대 변화량"""
    from PIL import Image
    prev, out = None, []
    for p in paths:
        img = np.asarray(Image.open(p).convert('L').resize((160, 120)), np.float32)
        out.append(0.0 if prev is None else float(np.mean(np.abs(img - prev))))
        prev = img
    return np.array(out)


def best_lag(a, b, max_lag=5):
    a = (a - a.mean()) / (a.std() + 1e-9)
    b = (b - b.mean()) / (b.std() + 1e-9)
    best, best_c = 0, -np.inf
    for lag in range(-max_lag, max_lag + 1):
        x, y = (a[:len(a) - lag], b[lag:]) if lag >= 0 else (a[-lag:], b[:len(b) + lag])
        if len(x) < 5:
            continue
        c = float(np.mean(x * y))
        if c > best_c:
            best, best_c = lag, c
    return best, best_c


def check_episode(ep, a, ref_shape):
    """반환: (qc dict, data 또는 None)"""
    from PIL import Image
    meta = json.load(open(os.path.join(ep, 'meta.json')))
    qc = dict(run=os.path.basename(os.path.dirname(os.path.dirname(ep))) if os.path.basename(os.path.dirname(ep)) == 'episodes'
              else os.path.basename(os.path.dirname(ep)),
              ep=os.path.basename(ep), path=ep, task=meta.get('task'), success=meta.get('success'),
              follower_robot=meta.get('follower_robot'), fps=meta.get('fps'))

    def rej(why):
        qc['reject'] = why
        return qc, None

    qc['task_raw'] = meta.get('task')
    qc['task'] = normalize_task(meta.get('task'))
    if meta.get('restored_from') and not a.include_restored:
        return rej('영상에서 복원한 사본(restored_from) — 원본 회차를 사용')
    if not meta.get('success') and not a.include_failed:
        return rej('success=False')
    if not TASK_RE.match(str(qc['task'])):
        return rej(f"명령문 허용 목록 밖: {meta.get('task')!r}")
    if meta.get('fps') is None or abs(float(meta['fps']) - a.fps) > 1e-6:
        return rej(f"fps {meta.get('fps')} ≠ {a.fps}")
    if list(meta.get('joints', JOINTS)) != JOINTS:
        return rej(f"joints {meta.get('joints')}")
    d = np.load(os.path.join(ep, 'data.npz'))
    state, action, ts = d['state'].astype(np.float64), d['action'].astype(np.float64), d['timestamp'].astype(np.float64)
    n = len(ts)
    qc['frames'] = n
    if state.shape != (n, 4) or action.shape != (n, 4):
        return rej(f'state {state.shape} / action {action.shape}')
    paths = frame_paths(ep, n)
    missing = [p for p in paths if not os.path.isfile(p)]
    if missing:
        return rej(f'jpg 누락 {len(missing)}개 (첫 {os.path.basename(missing[0])})')
    if n < a.min_frames:
        return rej(f'프레임 {n} < {a.min_frames}')
    if not (np.isfinite(state).all() and np.isfinite(action).all()):
        return rej('state/action에 NaN·inf')

    period = 1.0 / a.fps
    dt = np.diff(ts)
    qc['dt_long'] = round(float(np.mean(dt > 1.5 * period)), 4)
    qc['dt_short'] = round(float(np.mean(dt < 0.2 * period)), 4)
    if 'cam_t' in d:
        cam = d['cam_t'].astype(np.float64)
        age = ts - cam
        qc['same_img'] = round(float(np.mean(np.diff(cam) == 0)), 4)
        qc['age_med'] = round(float(np.median(age)), 4)
        qc['age_max'] = round(float(age.max()), 4)
    else:
        qc['age_med'] = None
    qc['duration_s'] = round(float(ts[-1] - ts[0]), 2)
    dev = np.abs(state[0] - START_POSE)
    qc['start_dev'] = round(float(dev.max()), 3)
    qc['skipped'] = meta.get('skipped')

    if qc['dt_long'] > 0.05:
        return rej(f"간격>1.5T {qc['dt_long']:.1%} > 5%")
    if qc['dt_short'] > 0.05:
        return rej(f"간격<0.2T {qc['dt_short']:.1%} > 5%")
    if qc['age_med'] is not None and qc['age_med'] > period:
        return rej(f"영상 나이 중앙값 {qc['age_med']} s > {period:.3f}")
    if dev.max() > a.max_start_dev:
        return rej(f"시작 자세 벗어남 joint{int(dev.argmax()) + 1} {dev.max():.3f} rad > {a.max_start_dev}")

    shape = np.asarray(Image.open(paths[0])).shape
    qc['image_shape'] = list(shape)
    if ref_shape is not None and tuple(shape) != tuple(ref_shape):
        return rej(f'영상 크기 {shape} ≠ {ref_shape}')

    if not a.no_lag_check:
        motion = image_motion(paths)
        jmove = np.concatenate([[0.0], np.max(np.abs(np.diff(state, axis=0)), axis=1)])
        lag, corr = best_lag(jmove, motion)
        qc['lag'], qc['lag_corr'] = int(lag), round(corr, 2)
        if abs(lag) >= 1 and corr > 0.6:
            return rej(f'영상-관절 지연 lag {lag} (corr {corr:.2f})')

    return qc, dict(paths=paths, state=state.astype(np.float32), action=action.astype(np.float32), shape=shape)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', nargs='+', required=True, help='armdash --out 폴더(들) 또는 그 episodes/ 폴더')
    ap.add_argument('--out', help='LeRobot 데이터셋 저장 폴더')
    ap.add_argument('--repo-id', default='local/autobot_teleop_v2_0')
    ap.add_argument('--fps', type=float, default=10, help='녹화 fps (12/7 두 조 10 fps로 통일)')
    ap.add_argument('--min-frames', type=int, default=10, help='1초 미만 회차 제외')
    ap.add_argument('--max-start-dev', type=float, default=0.15, help='첫 state와 v2 시작 자세 차이 한계 [rad]')
    ap.add_argument('--include-failed', action='store_true', help='실패 회차도 포함(기본 제외)')
    ap.add_argument('--include-restored', action='store_true', help='영상에서 복원한 사본(meta.restored_from)도 포함(기본 제외: 원본과 중복)')
    ap.add_argument('--no-lag-check', action='store_true', help='영상-관절 지연 검사 생략(빠름)')
    ap.add_argument('--check-only', action='store_true', help='검사만, 데이터셋 만들지 않음')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--quiet', action='store_true', help='회차별 줄을 찍지 않고 요약만(폴더가 많을 때)')
    a = ap.parse_args()

    eps = []
    for r in a.runs:
        r = os.path.expanduser(r)
        found = list_episodes(r)
        if not a.quiet:
            print(f'{r}: {len(found)}회')
        eps += found
    if not eps:
        sys.exit('회차 없음 (--runs 경로 확인)')

    report, built, ref_shape = [], [], None
    print(f"\n{'run/ep':<34}{'frames':>7}{'dur':>6}{'>1.5T':>7}{'<0.2T':>7}{'age':>7}{'start':>7}{'lag':>9}  결과")
    for ep in eps:
        try:
            qc, fr = check_episode(ep, a, ref_shape)
        except Exception as e:
            qc, fr = dict(ep=os.path.basename(ep), path=ep, reject=f'읽기 오류: {e}'), None
        report.append(qc)
        if fr is not None:
            ref_shape = ref_shape or fr['shape']
            built.append((qc, fr))
        name = f"{qc.get('run', '')}/{qc['ep']}"
        lag = f"{qc['lag']}({qc['lag_corr']:.2f})" if 'lag' in qc else '-'
        fmt = lambda k, f: (f % qc[k]) if qc.get(k) is not None else '-'
        if a.quiet:
            continue
        print(f"{name:<34}{fmt('frames', '%d'):>7}{fmt('duration_s', '%.1f'):>6}{fmt('dt_long', '%.2f'):>7}"
              f"{fmt('dt_short', '%.2f'):>7}{fmt('age_med', '%.3f'):>7}{fmt('start_dev', '%.3f'):>7}{lag:>9}  "
              f"{'제외 ' + qc['reject'] if 'reject' in qc else '사용'}")

    tasks = {}
    for qc, _ in built:
        tasks[qc['task']] = tasks.get(qc['task'], 0) + 1
    robots = sorted({str(qc.get('follower_robot')) for qc, _ in built})
    by_run = {}
    for qc in report:
        key = re.sub(r'_\d+$', '', str(qc.get('run', '')))        # grid_can_standing_03 → grid_can_standing
        u, n = by_run.get(key, (0, 0))
        by_run[key] = (u + ('reject' not in qc), n + 1)
    reasons = {}
    for qc in report:
        if 'reject' in qc:
            r = re.sub(r'[\d.]+', '#', qc['reject'])[:40]
            reasons[r] = reasons.get(r, 0) + 1
    print(f'\n사용 {len(built)}회 / 전체 {len(eps)}회  (fps={a.fps})')
    for t, c in sorted(tasks.items()):
        print(f'  {c:3d}  {t}')
    print('\n폴더 묶음별 사용/전체:')
    for k, (u, n) in sorted(by_run.items()):
        print(f'  {u:4d}/{n:<4d} {k}')
    print('제외 사유:')
    for r, c in sorted(reasons.items(), key=lambda x: -x[1]):
        print(f'  {c:4d}  {r}')
    if len(robots) > 1:
        print(f'  ❗ 팔로워 로봇이 섞여 있음: {robots} (카메라 장착·영점이 다르면 학습 조건 불일치)')

    if a.check_only or not a.out:
        if not a.out:
            print('--out 없음: 검사만 함')
        return
    if not built:
        sys.exit('사용할 회차 없음')

    from PIL import Image
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    out = os.path.expanduser(a.out)
    if os.path.exists(out):
        if not a.overwrite:
            sys.exit(f'{out} 이미 있음 (--overwrite)')
        shutil.rmtree(out)
    h, w = built[0][1]['shape'][:2]
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (4,), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (4,), 'names': JOINTS},
        'observation.images.camera1': {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channel']},
    }
    ds = LeRobotDataset.create(repo_id=a.repo_id, fps=int(round(a.fps)), features=features, root=out,
                               robot_type='tb3_omx_4dof', use_videos=True)
    for k, (qc, fr) in enumerate(built):
        for g, p in enumerate(fr['paths']):
            ds.add_frame({'observation.state': fr['state'][g], 'action': fr['action'][g],
                          'observation.images.camera1': np.asarray(Image.open(p).convert('RGB')),
                          'task': qc['task']})
        ds.save_episode()
        qc['lerobot_episode_index'] = k
        print(f"저장 {k}: {qc.get('run')}/{qc['ep']} ({len(fr['paths'])} frames) {qc['task']}")
    ds.finalize()
    rep = dict(args=vars(a), spec='SmolVLA I/O v1.2 (명령문 pick up the {standing|lying} {can|bottle|carton})', joints=JOINTS, start_pose=START_POSE.tolist(),
               n_used=len(built), tasks=tasks, follower_robots=robots, episodes=report)
    with open(os.path.join(out, 'autobot_convert_report.json'), 'w') as f:
        json.dump(rep, f, ensure_ascii=False, indent=1)
    print(f'\n완료: {out}  (회차 대응·제외 사유: autobot_convert_report.json)')


if __name__ == '__main__':
    main()
