#!/usr/bin/env python3
"""to_lerobot.py : logicat-teleop 녹화 형식(1_raw) → LeRobot v3 데이터셋 (lerobot 0.7.0)

팀 규약(teleop_example, LogiCat learning/smolvla/to_lerobot.py --arm-only 결과)과 같은 데이터셋을 만든다.
실물 teleop(logicat-teleop armdash)과 시뮬 교사가 같은 1_raw 형식으로 저장하면 이 스크립트 하나로 변환한다.

입력 : <run>/episodes/ep_NNNNN/{rgb/NNNNN.jpg, data.npz, meta.json}   (run 폴더 여러 개 가능)
       data.npz  state (N,4), action (N,4) [rad], timestamp (N,)
       meta.json success, task, fps, ...
출력 : <root>/ LeRobot 데이터셋 + logicat_sources.json (데이터셋 회차 ↔ 원본 폴더)

- observation.images.wrist (video), observation.state (4), action (4) = joint1~4. 그리퍼 없음(접근만 학습)
- timestamp 는 frame_index / fps 로 다시 매김(원본 녹화 시각의 흔들림은 버림)
- 기본은 success 회차만. --all 이면 실패 회차도 넣음
- 학습 때 observation.images.wrist → camera1 로 이름을 바꿔 쓴다(rename_map)

예)
  python to_lerobot.py ~/teleop_data/can_center ~/teleop_data/can_left --root ~/teleop_data/approach-lerobot
"""
import argparse, json, os, shutil, sys
from pathlib import Path
import numpy as np

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
IMAGE_KEY = 'observation.images.wrist'
ROBOT_TYPE = 'turtlebot3_manipulation_wrist_d435'


def episodes(run):
    for ep in sorted((run / 'episodes').glob('ep_*')):
        if (ep / 'data.npz').exists() and (ep / 'meta.json').exists():
            yield ep, json.load(open(ep / 'meta.json'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+', type=Path, help='1_raw 폴더(안에 episodes/)')
    ap.add_argument('--root', required=True, type=Path, help='LeRobot 데이터셋 저장 폴더')
    ap.add_argument('--repo-id', default='local/autobot_approach')
    ap.add_argument('--all', action='store_true', help='실패 회차도 포함')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--hold', type=float, default=0.0,
                    help='끝 프레임을 이 시간(s)만큼 반복해 붙임: 끝 근처 action chunk도 끝까지 정답(정지)을 받게')
    ap.add_argument('--stream', action='store_true',
                    help='frame을 PNG 임시 파일 없이 바로 AV1 인코더로(lerobot streaming_encoding). 순차 기본보다 여러 배 빠름')
    a = ap.parse_args()

    picked = [(run, ep, m) for run in a.runs for ep, m in episodes(run.expanduser()) if a.all or m.get('success')]
    if not picked:
        sys.exit('변환할 회차 없음')
    fps = {int(round(m['fps'])) for _, _, m in picked}
    if len(fps) != 1:
        sys.exit(f'fps 가 섞여 있음: {fps}')
    fps = fps.pop()

    import cv2
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    root = a.root.expanduser()
    if root.exists():
        if not a.overwrite:
            sys.exit(f'{root} 이미 있음 (--overwrite)')
        shutil.rmtree(root)
    h, w = cv2.imread(str(sorted((picked[0][1] / 'rgb').glob('*.jpg'))[0])).shape[:2]
    features = {
        IMAGE_KEY: {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channels']},
        'observation.state': {'dtype': 'float32', 'shape': (4,), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (4,), 'names': JOINTS},
    }
    ds = LeRobotDataset.create(repo_id=a.repo_id, fps=fps, features=features, root=root,
                               robot_type=ROBOT_TYPE, use_videos=True,
                               **(dict(streaming_encoding=True) if a.stream else {}))
    sources = []
    for k, (run, ep, m) in enumerate(picked):
        d = np.load(ep / 'data.npz')
        state, action = d['state'][:, :4].astype(np.float32), d['action'][:, :4].astype(np.float32)
        imgs = sorted((ep / 'rgb').glob('*.jpg'))
        if not len(imgs) == len(state) == len(action):
            sys.exit(f'{ep}: 영상 {len(imgs)} / state {len(state)} / action {len(action)} 개수 다름')
        for i, f in enumerate(imgs):
            rgb = cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)
            ds.add_frame({IMAGE_KEY: rgb, 'observation.state': state[i], 'action': action[i], 'task': m['task']})
        for _ in range(round(a.hold * fps)):                   # 로봇은 끝 자세에 정지: 같은 프레임 반복
            ds.add_frame({IMAGE_KEY: rgb, 'observation.state': state[-1], 'action': action[-1], 'task': m['task']})
        ds.save_episode()
        sources.append(dict(dataset_episode=k, source=os.path.relpath(ep, run.parent), frames=len(imgs),
                            success=bool(m.get('success')), can_start=m.get('can_start'), label=m.get('label')))
        print(f'{k}: {ep} ({len(imgs)} frames, {m["task"]})')
    ds.finalize()
    with open(root / 'logicat_sources.json', 'w') as f:
        json.dump(dict(runs=[r.name for r in a.runs], episodes=sources), f, ensure_ascii=False, indent=1)
    print(f'완료: {root}  ({len(picked)}회, {fps} fps)')


if __name__ == '__main__':
    main()
