#!/usr/bin/env python3
"""vla_run_v4.py : SmolVLA 4차원(팔 접근 전용) 실물 실행 1회 — 노트북 GPU 추론 → 어댑터 v1.1-4d → pa24 팔.

기본은 미전송(온라인 드라이런: 실제 영상·관절로 추론·검사·기록만). --send 를 줄 때만 로봇이 움직임.
흐름
  (--send) 그리퍼 열기 → 시작 자세 [0, −0.46, −1.05, 2.04] → [엔터]
  → 반복{ 최신 영상·관절 → 추론 chunk[50×4] → 앞 --exec-steps 스텝 어댑터 검사
          → 통과: 궤적 전송·완료 대기 / 거부: 미전송·중단(사유 기록) }
     접근 끝 = 실행 구간 이동량 < --still rad (2번째 chunk부터) 또는 --max-chunks
  → (--send, 확인 후) 스크립트 집기: 닫기 → 시작 자세로 들기 → 2 s 유지 → held 판정(그리퍼 위치 ≥ --held-min)
  → 사람 판정 y/n/u → (선택) 그리퍼 열기
기록 (<out>/<trial_id>/)
  chunks.jsonl : chunk마다 원출력·변환값·거부 사유·전송 여부·환경·입력 출처·모델·어댑터
  cNN.jpg      : 그 chunk에 넣은 입력 영상(받은 JPEG 그대로)
  <out>/runs.jsonl : 회차 요약 1줄(실패·중단·미확인 포함 = 분모)
  + /autobot/vla_log(String JSON), /autobot/cmd(JointState) 발행 → Pi에서 bag 녹화 시 함께 남음

실행 환경: 노트북 Ubuntu 24.04, ROS 2 Lyrical source + ~/git/team_project/autobot-smrt-rycl/vla/.venv
  (Python 3.12, lerobot 0.7.0, PyTorch CUDA 12.8). 예상 VRAM 약 1 GB, 추론 약 90 ms/chunk(드라이런 88 ms)
  DDS: .bashrc의 FASTDDS_DEFAULT_PROFILES_FILE 끄고 FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA (12/9)
"""
import argparse
import datetime
import io
import json
import os
import threading
import time
import traceback

import numpy as np
import torch
from PIL import Image

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

from adapter_v4 import (ARM, DATA_REF, SMOOTH, START_POSE_ROS, TASK_RE, adapt, adapter_name, fk, make_limits,
                        smooth_chunk, to_model_state, urdf_limits)

FPS = 10                       # 학습 데이터 fps
GRIP = 'gripper_left_joint'
GRIP_OPEN, GRIP_CLOSE = 0.0189, -0.001     # adapter.py v0.2와 같은 값
IMG_SIZE = (640, 480)
DEFAULT_CKPT = '~/autobot_data/train/teleop_v4_0_s20k/checkpoints/020000/pretrained_model'


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


def ckpt_name(p):
    parts = os.path.normpath(p).split(os.sep)
    return '/'.join(parts[-4:-1]) if len(parts) >= 4 else p    # 예: teleop_v4_0_s20k/checkpoints/020000


class Runner(Node):
    def __init__(self, img_topic):
        super().__init__('vla_run_v4')
        self.lock = threading.Lock()
        self.meas, self.t_js, self.img, self.t_img, self.urdf = {}, 0.0, None, 0.0, None
        self.active = []
        self.create_subscription(JointState, '/joint_states', self.cb_js, 10)
        # best effort, 최신 1장: 느린 Wi-Fi 수신자가 Pi 발행을 붙잡지 않게
        self.img_topic, self.n_resub = img_topic, 0
        self.sub_img = self._sub_img()
        self.create_subscription(String, '/robot_description', self.cb_urdf,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        tl = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(JointState, '/autobot/cmd', tl)
        self.pub_log = self.create_publisher(String, '/autobot/vla_log', tl)

    def _sub_img(self):
        return self.create_subscription(CompressedImage, self.img_topic, self.cb_img,
                                        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                                   history=HistoryPolicy.KEEP_LAST))

    def resub_img(self):
        """영상만 안 들어올 때 구독을 다시 만들어 매칭을 다시 시도(12/9 Wi-Fi에서 관절·URDF는 오고 영상만 안 오는 경우)"""
        self.destroy_subscription(self.sub_img)
        self.sub_img = self._sub_img()
        self.n_resub += 1

    def cb_js(self, m):
        with self.lock:
            for n, p in zip(m.name, m.position):
                self.meas[n] = p
            self.t_js = time.time()

    def cb_img(self, m):
        with self.lock:
            self.img, self.t_img = bytes(m.data), time.time()

    def cb_urdf(self, m):
        with self.lock:
            self.urdf = m.data

    def joint(self, name):
        with self.lock:
            return self.meas.get(name)

    def obs(self, max_age):
        with self.lock:
            img, t_img, meas, t_js = self.img, self.t_img, dict(self.meas), self.t_js
        now = time.time()
        if img is None:
            raise RuntimeError('영상 수신 0회(토픽·DDS 설정 확인)')
        if now - t_img > max_age:
            raise RuntimeError(f'영상 오래됨(age {now - t_img:.2f} s > {max_age})')
        if now - t_js > 0.5 or any(n not in meas for n in ARM):
            raise RuntimeError('관절값 없음/오래됨')
        pil = Image.open(io.BytesIO(img)).convert('RGB')
        if pil.size != IMG_SIZE:
            raise RuntimeError(f'영상 크기 {pil.size} ≠ 학습 {IMG_SIZE}')
        x = torch.from_numpy(np.asarray(pil).copy()).permute(2, 0, 1).float() / 255.0   # [3,480,640], 0~1
        state = np.array([meas[n] for n in ARM], dtype=np.float64)
        return x, state, img, dict(img_age_s=round(now - t_img, 3), js_age_s=round(now - t_js, 3),
                                   img_size=list(pil.size), img_bytes=len(img))

    def send(self, client, names, pts, dt):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        for k, p in enumerate(pts, 1):
            pt = JointTrajectoryPoint(); pt.positions = [float(v) for v in p]; pt.time_from_start = dur(k * dt)
            g.trajectory.points.append(pt)
        js = JointState(); js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(names); js.position = [float(v) for v in pts[-1]]
        self.pub_cmd.publish(js)                                  # 보낸 명령(마지막 점)을 bag에 남김
        f = client.send_goal_async(g)
        t0 = time.time()
        while not f.done():
            if time.time() - t0 > 5: raise RuntimeError('goal 응답 없음')
            time.sleep(0.01)
        gh = f.result()
        if not gh.accepted: raise RuntimeError('goal 거부됨(컨트롤러)')
        self.active.append(gh)
        return gh

    def wait(self, gh, timeout):
        rf = gh.get_result_async(); t0 = time.time()
        while not rf.done():
            if time.time() - t0 > timeout: raise RuntimeError('goal 시간 초과')
            time.sleep(0.01)
        self.active = [h for h in self.active if h is not gh]
        r = rf.result().result
        return r.error_code, r.error_string

    def cancel_all(self):
        for gh in self.active:
            try: gh.cancel_goal_async()
            except Exception: pass
        self.active = []


def ask(prompt, choices):
    try:
        import sys, termios; termios.tcflush(sys.stdin, termios.TCIFLUSH)
    except Exception:
        pass
    v = ''
    while v not in choices:
        v = input(prompt).strip().lower()
    return v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ckpt', default=DEFAULT_CKPT)
    ap.add_argument('--task', required=True, help='명세 v1.2: pick up the {standing|lying} {can|bottle|carton}')
    ap.add_argument('--trial-id', default=None, help='회차 ID(없으면 v4_MMDD_HHMMSS)')
    ap.add_argument('--mode', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--cond', default='', help='시험 조건 메모(물체·위치·각도 등). 예: "lying bottle 0deg center"')
    ap.add_argument('--img-topic', default='/camera/wrist/color/image_raw/compressed')
    ap.add_argument('--send', action='store_true', help='없으면 VLA 출력 미전송(계산·기록만)')
    ap.add_argument('--goto-start', action='store_true',
                    help='미전송이어도 그리퍼 열기→시작 자세 이동(저장 자세, VLA 출력 아님). --send면 항상 이동')
    ap.add_argument('--speed', type=float, default=0.5, help='1.0=녹화 속도, 0.5=두 배 느리게')
    ap.add_argument('--exec-steps', type=int, default=20, help='chunk 50 중 실행할 앞 스텝 수(20 = 녹화 2 s 분량)')
    ap.add_argument('--max-chunks', type=int, default=6, help='6×20 스텝 = 녹화 12 s 분량(v4 회차 평균 6.5 s)')
    ap.add_argument('--still-cm', type=float, default=1.5,
                    help='실행 구간 그리퍼 끝(FK) 이동 < 이 값(cm)이면 접근 끝(2번째 chunk부터). 12/9 연습 p01·p05 근거')
    ap.add_argument('--still', type=float, default=None,
                    help='(구 기준, 비교용) 실행 구간 최대 관절 이동 < 이 값(rad)이면 접근 끝. 주면 still-cm 대신 사용')
    ap.add_argument('--grasp', action='store_true', help='접근 끝나면 묻지 않고 집기 진행')
    ap.add_argument('--held-min', type=float, default=0.0003,
                    help='들고 2 s 뒤 그리퍼 위치 ≥ 이 값이면 held. 12/9 빈 집기 −0.0010(p04·p10), 가장 작은 물체값 누운 캔 0.0016(p12)의 중간')
    ap.add_argument('--wait', type=float, default=40, help='첫 입력(영상·관절·URDF) 대기 한계(s)')
    ap.add_argument('--max-age', type=float, default=0.5, help='영상 최대 나이(s, 노트북 수신 시각 기준)')
    ap.add_argument('--smooth', type=int, default=SMOOTH, help='원출력 이동평균 창(1 = 끔 = 어댑터 v1.1-4d)')
    ap.add_argument('--no-offset', action='store_true', help='team→ROS 각도 보정 끄기(비교용)')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs'))
    a = ap.parse_args()

    if not TASK_RE.match(a.task):
        raise SystemExit(f'명령문이 명세 v1.2 밖: {a.task!r}')
    ckpt = os.path.expanduser(a.ckpt)
    trial = a.trial_id or f"v4_{datetime.datetime.now():%m%d_%H%M%S}"
    tdir = os.path.join(a.out, trial)
    if os.path.exists(tdir):
        raise SystemExit(f'회차 ID 중복: {tdir}')
    os.makedirs(tdir)
    dt = 1.0 / FPS / a.speed
    offset = not a.no_offset
    ADAPTER = adapter_name(a.smooth)

    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(ckpt); policy.to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=ckpt)

    def infer(x, state_model, seed):
        torch.manual_seed(seed); policy.reset()
        batch = pre({'observation.state': torch.from_numpy(state_model.astype(np.float32)),
                     'observation.images.camera1': x, 'task': a.task})
        t0 = time.perf_counter()
        with torch.inference_mode():
            out = policy.predict_action_chunk(batch)
        if dev == 'cuda': torch.cuda.synchronize()
        lat = (time.perf_counter() - t0) * 1000
        out = post(out)
        if isinstance(out, dict): out = out['action']
        return out.squeeze(0).float().cpu().numpy(), lat

    rclpy.init(); node = Runner(a.img_topic)
    ex = MultiThreadedExecutor(); ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    run = dict(trial_id=trial, mode=a.mode, cond=a.cond, env='real', robot='pa24', send=a.send, goto_start=a.goto_start,
               model=ckpt_name(ckpt), model_path=ckpt, data=DATA_REF, adapter=ADAPTER, smooth=a.smooth, offset=offset, task=a.task,
               speed=a.speed, dt_exec=round(dt, 3), exec_steps=a.exec_steps, max_chunks=a.max_chunks,
               still=a.still, still_cm=a.still_cm, held_min=a.held_min, seed=a.seed, img_topic=a.img_topic,
               start=datetime.datetime.now().isoformat(timespec='seconds'))
    f = open(os.path.join(tdir, 'chunks.jsonl'), 'a')

    def log(rec):
        f.write(json.dumps(rec, ensure_ascii=False) + '\n'); f.flush()
        node.pub_log.publish(String(data=json.dumps(rec, ensure_ascii=False)))

    approach_end = None
    try:
        # 1) 입력·URDF 대기(최대 --wait s, Wi-Fi discovery가 늦을 때가 있음). 3 s마다 무엇이 없는지 출력
        t0, t_print = time.time(), 0.0
        while True:
            try:
                node.obs(a.max_age)
                if node.urdf is None: raise RuntimeError('/robot_description 없음')
                break
            except RuntimeError as e:
                el = time.time() - t0
                if el > a.wait: raise RuntimeError(f'입력 대기 실패({a.wait:.0f} s): {e}')
                if node.img is None and node.meas and el > 8 * (node.n_resub + 1):
                    node.resub_img(); print(f'  영상 구독 다시 만듦({node.n_resub}회)')
                if el - t_print >= 3:
                    t_print = el
                    print(f'  대기 {el:4.1f} s: 영상 {"O" if node.img else "X"}  관절 {"O" if node.meas else "X"}  '
                          f'URDF {"O" if node.urdf else "X"}  ({e})')
                time.sleep(0.2)
        run['wait_s'] = round(time.time() - t0, 1); run['img_resub'] = node.n_resub
        lim = make_limits(urdf_limits(node.urdf))
        run['limits'] = {k: [round(v[0], 3), round(v[1], 3)] for k, v in lim.items()}
        print('[한계 ROS 기준]', run['limits'])

        # 2) 시작 자세
        if a.send or a.goto_start:
            for c in (node.arm, node.grip):
                if not c.wait_for_server(timeout_sec=15): raise RuntimeError('액션 서버 없음(15 s)')
            node.wait(node.send(node.grip, [GRIP], [[GRIP_OPEN]], 1.0 / a.speed), 5 / a.speed)
            node.wait(node.send(node.arm, ARM, [START_POSE_ROS], 3.0 / a.speed), 10 / a.speed)
            time.sleep(0.5)
            _, s, _, _ = node.obs(a.max_age)
            dev_start = float(np.max(np.abs(s - START_POSE_ROS)))
            run['start_dev'] = round(dev_start, 3)
            if dev_start > 0.05: raise RuntimeError(f'시작 자세 도달 실패(최대 차이 {dev_start:.3f} rad)')
            input('\n시작 자세 도착. 물체 배치·주변 확인 후 엔터 (중단: Ctrl+C) ')
        else:
            _, s, _, _ = node.obs(a.max_age)
            run['start_dev'] = round(float(np.max(np.abs(s - START_POSE_ROS))), 3)
            if run['start_dev'] > 0.05:      # 학습 분포 밖 입력 → 의미 없는 출력. 먼저 시작 자세로
                raise RuntimeError(f"시작 자세 아님(최대 차이 {run['start_dev']} rad) → --goto-start 추가")

        x, s, _, _ = node.obs(a.max_age); infer(x, to_model_state(s, offset), a.seed)   # 예열, 실행 안 함
        print(f'[{trial}] 시작  send={a.send}  speed={a.speed}  dt={dt:.3f} s  {a.task}  기록 {tdir}')

        # 3) VLA 접근
        run['t_start'] = time.time()
        approach_end, n_sent = 'max_chunks', 0
        for c in range(a.max_chunks):
            x, state, jpg, src = node.obs(a.max_age)
            with open(os.path.join(tdir, f'c{c:02d}.jpg'), 'wb') as im:
                im.write(jpg)
            sm = to_model_state(state, offset)
            raw, lat = infer(x, sm, a.seed + c)
            k = min(a.exec_steps, len(raw))
            raw_s = smooth_chunk(raw, sm, a.smooth)
            cmd, ok, reasons, notes = adapt(raw_s[:k], state, dt, lim, offset)
            move = float(np.max(np.abs(cmd[-1] - state))) if ok else None
            rec = dict(trial_id=trial, chunk=c, time=datetime.datetime.now().isoformat(timespec='milliseconds'),
                       mode=a.mode, env='real', input_source=dict(src, topic=a.img_topic, jpg=f'c{c:02d}.jpg'),
                       model=ckpt_name(ckpt), adapter=ADAPTER, task=a.task, state_ros=state.round(5).tolist(),
                       state_model=sm.round(5).tolist(), latency_ms=round(lat, 1),
                       raw_chunk=raw.round(5).tolist(), cmd_exec=cmd.round(5).tolist(), move=move,
                       ok=ok, reasons=reasons[:10], n_reasons=len(reasons), notes=notes, sent=False)
            print(f'chunk {c:2d}  ok={ok}  {lat:4.0f} ms  img_age {src["img_age_s"]:.2f}  '
                  f'cmd[-1] {np.round(cmd[-1], 3).tolist()}' + (f'  거부: {reasons[0]}' if reasons else '')
                  + ''.join(f'  {n}' for n in notes if not n.startswith('ee_end')))
            if not ok:
                log(rec); approach_end = 'rejected'
                raise RuntimeError(f'어댑터 거부(chunk {c}): {reasons[0]}')
            if a.send:
                gh = node.send(node.arm, ARM, cmd, dt)
                rec['sent'] = True; n_sent += 1
                rec['arm_result'] = list(node.wait(gh, k * dt + 5))
            else:
                time.sleep(k * dt)
            log(rec)
            d_ee_cm = float(np.linalg.norm(fk(cmd[-1]) - fk(cmd[0])) * 100)
            rec_still = (float(np.max(np.abs(cmd[-1] - cmd[0]))) < a.still) if a.still is not None else (d_ee_cm < a.still_cm)
            print(f'          그리퍼 끝 이동 {d_ee_cm:.1f} cm')
            if c >= 1 and rec_still:
                approach_end = 'still'; break
        run.update(approach_end=approach_end, n_chunks=c + 1, n_sent=n_sent,
                   approach_s=round(time.time() - run['t_start'], 2))
        print(f"\n접근 끝: {approach_end}  chunk {c + 1}개  {run['approach_s']} s")

        # 4) 스크립트 집기 → held 판정
        run['auto_held'] = None
        if a.send:
            go = 'y' if a.grasp else ask('집기 진행(닫기→들기)? (y/n): ', ('y', 'n'))
            if go == 'y':
                gh = node.send(node.grip, [GRIP], [[GRIP_CLOSE]], 1.5 / a.speed)
                try: node.wait(gh, 6 / a.speed)
                except RuntimeError: node.cancel_all()          # 물체에 막혀 시간 초과여도 진행
                time.sleep(0.5)
                g_closed = node.joint(GRIP)
                node.wait(node.send(node.arm, ARM, [START_POSE_ROS], 3.0 / a.speed), 10 / a.speed)
                time.sleep(2.0)
                g_hold = node.joint(GRIP)
                held = g_hold is not None and g_hold >= a.held_min
                run.update(grip_closed=g_closed, grip_hold=g_hold, auto_held=held,
                           cycle_s=round(time.time() - run['t_start'], 2))
                print(f'그리퍼 닫힘 {g_closed}  들고 2 s {g_hold}  → held={held} (기준 ≥ {a.held_min})')
            r = ask('\n성공? (y=들어올린 채 2초 유지 / n=실패 / u=미확인): ', ('y', 'n', 'u'))
            run['result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[r]
            if ask('그리퍼 열기(물체를 손으로 받을 준비 후)? (y/n): ', ('y', 'n')) == 'y':
                node.wait(node.send(node.grip, [GRIP], [[GRIP_OPEN]], 1.0 / a.speed), 5 / a.speed)
        else:
            run['result'] = 'dry'
    except (RuntimeError, ValueError, KeyboardInterrupt) as e:
        node.cancel_all()
        run['result'] = 'aborted'; run['reason'] = str(e) or 'Ctrl+C'
        run.setdefault('approach_end', approach_end or 'before_start')
        print(f'\n중단: {run["reason"]}')
        if not isinstance(e, KeyboardInterrupt): traceback.print_exc()
    finally:
        run['end'] = datetime.datetime.now().isoformat(timespec='seconds')
        with open(os.path.join(a.out, 'runs.jsonl'), 'a') as rf:
            rf.write(json.dumps(run, ensure_ascii=False) + '\n')     # 실패·중단도 기록(분모 포함)
        try:
            node.pub_log.publish(String(data=json.dumps(dict(run, kind='run_summary'), ensure_ascii=False)))
            time.sleep(0.2)
        except Exception:
            pass                                                    # Ctrl+C로 ROS가 먼저 꺼진 경우
        print(json.dumps(run, ensure_ascii=False, indent=1))
        f.close()
        try: rclpy.shutdown()
        except Exception: pass


if __name__ == '__main__':
    main()
