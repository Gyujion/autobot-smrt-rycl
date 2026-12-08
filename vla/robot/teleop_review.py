#!/usr/bin/env python3
"""teleop_review.py : 리더-팔로워 녹화(armdash) 눈으로 확인하기

run 폴더마다 <out>/<run>/ 에 아래를 만든다(원본은 건드리지 않음).
  sheet.jpg   회차별 [첫 프레임 | 마지막 프레임] 한 줄씩. 왼쪽 위에 ep 번호와 사용/제외(사유), 테두리 초록=사용 빨강=제외
              -> 시작할 때 물체가 보이는지, 끝에 손가락이 물체 양옆인지, 이상한 물체(케이블 등)가 없는지 확인
  joints.png  모든 회차의 joint1~4 궤적(시간 축). 초록=사용, 빨강=제외 -> 혼자 튀는 회차 찾기
  ep_NNNNN.mp4 (--video N 지정 시) 그 회차 영상 + state/action 값 표시

판정 기준은 teleop2lerobot.py --check-only와 같음(같은 함수 사용).

예)
  python robot/teleop_review.py --runs ~/autobot_data/teleop_data/v3_paper_upright
  python robot/teleop_review.py --runs ~/autobot_data/teleop_data/v3_paper_upright --video 14 20
  xdg-open ~/autobot_data/review/v3_paper_upright/sheet.jpg
"""
import argparse, os, sys
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import teleop2lerobot as t2l

W, H = 320, 240          # 썸네일 크기
COLORS = [(230, 25, 75), (60, 180, 75), (0, 130, 200), (245, 130, 48)]


def check_args(a):
    return argparse.Namespace(fps=a.fps, min_frames=10, max_start_dev=0.15, include_failed=False,
                              no_lag_check=a.no_lag_check)


def short_reason(why):
    """기본 글꼴은 한글이 안 나와서 영문 약어로 표시"""
    for key, code in [('success=False', 'failed'), ('시작 자세', 'start pose'), ('지연', 'img lag'),
                      ('간격', 'frame gap'), ('나이', 'img age'), ('fps', 'fps'), ('명령문', 'task'), ('프레임', 'short')]:
        if key in why:
            return code
    return 'other'


def thumb(path, label, ok):
    img = Image.open(path).convert('RGB').resize((W, H))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, W - 1, H - 1], outline=(0, 200, 0) if ok else (230, 0, 0), width=4)
    d.rectangle([4, 4, 4 + 7 * len(label), 20], fill=(0, 0, 0))
    d.text((7, 6), label, fill=(255, 255, 255))
    return img


def sheet(rows, out_path):
    canvas = Image.new('RGB', (W * 2 + 10, max(1, len(rows)) * (H + 6)), (40, 40, 40))
    for k, (first, last) in enumerate(rows):
        canvas.paste(first, (0, k * (H + 6)))
        canvas.paste(last, (W + 10, k * (H + 6)))
    canvas.save(out_path, quality=85)


def joint_plot(series, out_path):
    """series: [(t, state(N,4), ok)]. joint마다 한 칸, PIL로 그림"""
    pw, ph, pad = 900, 180, 40
    img = Image.new('RGB', (pw + 2 * pad, 4 * (ph + pad) + pad), (255, 255, 255))
    d = ImageDraw.Draw(img)
    tmax = max((s[0][-1] for s in series), default=1.0) or 1.0
    for j in range(4):
        vals = np.concatenate([s[1][:, j] for s in series]) if series else np.zeros(1)
        lo, hi = float(vals.min()), float(vals.max())
        if hi - lo < 1e-6:
            hi = lo + 1e-3
        y0 = pad + j * (ph + pad)
        d.rectangle([pad, y0, pad + pw, y0 + ph], outline=(0, 0, 0))
        d.text((pad, y0 - 14), f'joint{j + 1}  [{lo:.2f} ~ {hi:.2f}] rad   (x: 0 ~ {tmax:.1f} s)', fill=(0, 0, 0))
        for ok in (True, False):          # 제외(빨강)를 위에 그림
            for t, s, good in series:
                if good != ok:
                    continue
                xs = pad + t / tmax * pw
                ys = y0 + ph - (s[:, j] - lo) / (hi - lo) * ph
                d.line(list(zip(xs.tolist(), ys.tolist())), fill=(60, 170, 60) if ok else (230, 0, 0), width=1 if ok else 2)
    img.save(out_path)


def video(ep, out_path, fps):
    import cv2
    d = np.load(os.path.join(ep, 'data.npz'))
    st, ac, ts = d['state'], d['action'], d['timestamp']
    vw = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*'mp4v'), fps, (640, 480))
    for k in range(len(ts)):
        img = cv2.imread(os.path.join(ep, 'rgb', f'{k:05d}.jpg'))
        cv2.rectangle(img, (0, 0), (640, 58), (0, 0, 0), -1)
        cv2.putText(img, f'{os.path.basename(ep)} f{k:03d} t={ts[k]:.1f}s', (6, 16), 0, 0.5, (255, 255, 255), 1)
        cv2.putText(img, 'state  ' + ' '.join(f'{v:+.2f}' for v in st[k]), (6, 34), 0, 0.5, (120, 255, 120), 1)
        cv2.putText(img, 'action ' + ' '.join(f'{v:+.2f}' for v in ac[k]), (6, 52), 0, 0.5, (120, 200, 255), 1)
        vw.write(img)
    vw.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', nargs='+', required=True)
    ap.add_argument('--out', default='~/autobot_data/review')
    ap.add_argument('--fps', type=float, default=10)
    ap.add_argument('--video', type=int, nargs='*', default=[], help='영상으로 만들 회차 번호(예: 14 20)')
    ap.add_argument('--no-lag-check', action='store_true', help='지연 검사 생략(빠름)')
    a = ap.parse_args()
    ca = check_args(a)

    for r in a.runs:
        r = os.path.expanduser(r).rstrip('/')
        eps = t2l.list_episodes(r)
        if not eps:
            print(f'{r}: 회차 없음, 건너뜀')
            continue
        od = os.path.join(os.path.expanduser(a.out), os.path.basename(r))
        os.makedirs(od, exist_ok=True)
        rows, series, ref, n_ok = [], [], None, 0
        for ep in eps:
            try:
                qc, fr = t2l.check_episode(ep, ca, ref)
            except Exception as e:
                qc, fr = dict(reject=f'읽기 오류: {e}'), None
            ok = fr is not None
            n_ok += ok
            if ok:
                ref = ref or fr['shape']
            name = os.path.basename(ep)
            label = f"{name} " + ('OK' if ok else 'X ' + short_reason(qc.get('reject', '')))
            n = len(np.load(os.path.join(ep, 'data.npz'))['timestamp'])
            jpgs = t2l.frame_paths(ep, n)
            if os.path.isfile(jpgs[0]) and os.path.isfile(jpgs[-1]):
                rows.append((thumb(jpgs[0], label + ' start', ok), thumb(jpgs[-1], name + ' end', ok)))
            dd = np.load(os.path.join(ep, 'data.npz'))
            series.append((dd['timestamp'].astype(float), dd['state'].astype(float), ok))
            print(f"{name}  {'사용' if ok else '제외 ' + qc.get('reject', '')}")
        sheet(rows, os.path.join(od, 'sheet.jpg'))
        joint_plot(series, os.path.join(od, 'joints.png'))
        for n in a.video:
            ep = os.path.join(r, 'episodes', f'ep_{n:05d}')
            if os.path.isdir(ep):
                video(ep, os.path.join(od, f'ep_{n:05d}.mp4'), a.fps)
            else:
                print(f'ep_{n:05d} 없음')
        print(f'\n{os.path.basename(r)}: 사용 {n_ok} / 전체 {len(eps)}  ->  {od}/sheet.jpg, joints.png'
              + (f', 영상 {len(a.video)}개' if a.video else ''))


if __name__ == '__main__':
    main()
