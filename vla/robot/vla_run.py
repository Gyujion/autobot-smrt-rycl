#!/usr/bin/env python3
"""vla_run.py : SmolVLA 실물 실행 1회 (노트북 GPU에서 추론 → 어댑터 → 로봇 액션).

기본은 미전송(온라인 드라이런). --send 를 줄 때만 로봇에 보냄.
흐름: (--send) 열기 → ready → [엔터] → 반복{ 최신 영상·관절 → 추론 chunk[50×5] → 앞 exec_steps 스텝만
      어댑터 검사 → 통과 시 궤적 전송·완료 대기 / 거부 시 미전송·중단 } → 결과 y/n/u → (선택) 원위치
기록: <out>/<run_id>.jsonl (chunk마다 원출력·변환값·거부 사유·전송 여부·환경·입력 출처·모델)
      + /autobot/vla_log, /autobot/cmd 발행(파이에서 bag 녹화하면 함께 남음)

어댑터 v0.1 (12/4, 오프라인 드라이런 결과 반영 → 새 버전):
  - 관절: demo_pick 과 같은 한계(교집합 안쪽 0.03 rad) 밖이면 거부, 1스텝 이동 > 0.1 rad 거부
  - 그리퍼: 원출력이 한계 ±0.0015 m 밖이면 거부. 명령은 2값으로 변환(원출력 < 0.010 → 닫기 -0.001, 아니면 열기 0.0189)
    이유: action=next 정의에서 그리퍼 목표는 '캔에 막힌 측정값(약 0.0025)'이라 그대로 보내면 쥐는 힘이 거의 없음(추정)

실행 환경: 노트북, ROS 2 Lyrical source 후 ~/git/team_project/autobot/.venv (Python 3.12, lerobot 0.7.0).
예상 VRAM 약 1 GB. 추론 약 0.1 s/chunk.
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
import yaml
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

ADAPTER = 'v0.1'
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
NAMES = ARM + [GRIP]
M = 0.03
LIM = {'joint1': (-2.827 + M, 2.827 - M), 'joint2': (-1.791 + M, 1.571 - M),     # demo_pick.py 와 동일
       'joint3': (-0.942 + M, 1.382 - M), 'joint4': (-1.500 + M, 2.042 - M),
       GRIP: (-0.0063, 0.019)}
GRIP_TOL = 0.0015
GRIP_THR, GRIP_OPEN, GRIP_CLOSE = 0.010, 0.0189, -0.001
MAX_STEP = 0.1
FPS = 15


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


def adapt(raw, state):
    """raw [T,5] 원출력 → (cmd [T,5] 변환값, ok, 거부 사유, 메모)."""
    cmd, reasons, notes, prev = raw.copy(), [], [], state
    for t, a in enumerate(raw):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN/inf'); break
        for i, n in enumerate(ARM):
            lo, hi = LIM[n]
            if not lo <= a[i] <= hi:
                reasons.append(f't{t} {n}={a[i]:+.4f} 범위({lo:+.3f}~{hi:+.3f}) 밖')
            if abs(a[i] - prev[i]) > MAX_STEP:
                reasons.append(f't{t} {n} 이동 {abs(a[i] - prev[i]):.3f} > {MAX_STEP}')
        lo, hi = LIM[GRIP]
        if not lo - GRIP_TOL <= a[4] <= hi + GRIP_TOL:
            reasons.append(f't{t} {GRIP}={a[4]:+.4f} 범위 밖(허용 ±{GRIP_TOL})')
        cmd[t, 4] = GRIP_CLOSE if a[4] < GRIP_THR else GRIP_OPEN
        prev = a
    if cmd[0, 4] != cmd[-1, 4]:
        notes.append(f'그리퍼 전환 {cmd[0, 4]:+.4f}→{cmd[-1, 4]:+.4f}')
    return cmd, not reasons, reasons, notes


class Runner(Node):
    def __init__(self, img_topic):
        super().__init__('vla_run')
        self.lock = threading.Lock()
        self.meas, self.t_js, self.img, self.t_img = {}, 0.0, None, 0.0
        self.active = []
        self.create_subscription(JointState, '/joint_states', self.cb_js, 10)
        # best effort, 최신 1장: 느린 Wi-Fi 수신자가 파이 발행을 붙잡지 않게
        self.create_subscription(CompressedImage, img_topic, self.cb_img,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                            history=HistoryPolicy.KEEP_LAST))
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        tl = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(JointState, '/autobot/cmd', tl)
        self.pub_log = self.create_publisher(String, '/autobot/vla_log', tl)

    def cb_js(self, m):
        with self.lock:
            for n, p in zip(m.name, m.position):
                self.meas[n] = p
            self.t_js = time.time()

    def cb_img(self, m):
        with self.lock:
            self.img, self.t_img = bytes(m.data), time.time()

    def obs(self, max_age):
        with self.lock:
            img, t_img, meas, t_js = self.img, self.t_img, dict(self.meas), self.t_js
        now = time.time()
        if img is None:
            raise RuntimeError('영상 수신 0회(토픽·DDS 설정 확인)')
        if now - t_img > max_age:
            raise RuntimeError(f'영상 오래됨(age {now - t_img:.2f} s > {max_age})')
        if now - t_js > 0.5 or any(n not in meas for n in NAMES):
            raise RuntimeError('관절값 없음/오래됨')
        pil = Image.open(io.BytesIO(img)).convert('RGB')
        x = torch.from_numpy(np.asarray(pil).copy()).permute(2, 0, 1).float() / 255.0   # [3,480,640], 0~1
        state = np.array([meas[n] for n in NAMES], dtype=np.float32)
        return x, state, dict(img_age_s=round(now - t_img, 3), js_age_s=round(now - t_js, 3), img_size=list(pil.size))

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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--task', default='pick up the can')
    ap.add_argument('--pos', type=int, default=1, help='원위치 복귀용 자세 번호(p<N>_grasp)')
    ap.add_argument('--poses', default=os.path.expanduser('~/autobot_data/autobot_poses.yaml'))
    ap.add_argument('--img-topic', default='/camera/color/image_raw/compressed')
    ap.add_argument('--send', action='store_true', help='없으면 미전송(계산·기록만)')
    ap.add_argument('--ready', action='store_true',
                    help='미전송 모드에서도 열기→ready 자세로만 이동(저장 자세, VLA 출력 아님). --send면 항상 이동')
    ap.add_argument('--speed', type=float, default=0.5, help='1.0=녹화 속도, 0.5=두 배 느리게')
    ap.add_argument('--exec-steps', type=int, default=30, help='chunk 50 중 실행할 앞 스텝 수(30 = 2 s 분량, 12/4 비교로 15→30)')
    ap.add_argument('--max-chunks', type=int, default=6, help='6×30 스텝 = 12 s 분량(녹화 에피소드 약 10 s)')
    ap.add_argument('--max-age', type=float, default=0.5, help='영상 최대 나이(s, 노트북 수신 시각 기준)')
    ap.add_argument('--mode', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--fixed-noise', action='store_true', help='chunk마다 같은 시드(같은 초기 노이즈). 기본은 seed+chunk')
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs'))
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    run_id = f"vla_{datetime.datetime.now():%m%d_%H%M%S}"
    log_path = os.path.join(a.out, f'{run_id}.jsonl')
    poses = yaml.safe_load(open(a.poses))
    dt = 1.0 / FPS / a.speed

    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(a.ckpt); policy.to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)

    def infer(x, state, seed):
        torch.manual_seed(seed); policy.reset()
        batch = pre({'observation.state': torch.from_numpy(state), 'observation.images.camera1': x, 'task': a.task})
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

    run = dict(run_id=run_id, mode=a.mode, env='real', send=a.send, ready=a.ready, model=a.ckpt, adapter=ADAPTER, task=a.task,
               speed=a.speed, exec_steps=a.exec_steps, max_chunks=a.max_chunks, seed=a.seed,
               fixed_noise=a.fixed_noise, img_topic=a.img_topic,
               start=datetime.datetime.now().isoformat(timespec='seconds'))
    f = open(log_path, 'a')

    def log(rec):
        f.write(json.dumps(rec, ensure_ascii=False) + '\n'); f.flush()
        node.pub_log.publish(String(data=json.dumps(rec, ensure_ascii=False)))

    try:
        t0 = time.time()                                       # 첫 영상·관절값 대기(최대 10 s)
        while True:
            try: node.obs(a.max_age); break
            except RuntimeError as e:
                if time.time() - t0 > 10: raise RuntimeError(f'입력 대기 실패: {e}')
                time.sleep(0.2)
        if a.send or a.ready:                                   # 학습 시작 조건(ready 자세)과 맞춤
            for c in (node.arm, node.grip):
                if not c.wait_for_server(timeout_sec=15): raise RuntimeError('액션 서버 없음(15 s)')
            node.wait(node.send(node.grip, [GRIP], [[GRIP_OPEN]], 1.0 / a.speed), 5 / a.speed)
            node.wait(node.send(node.arm, ARM, [[poses['ready'][j] for j in ARM]], 2.0 / a.speed), 8 / a.speed)
            input('\nready 도착. 캔 배치·주변 확인 후 엔터 (중단: Ctrl+C) ')
        x, s, _ = node.obs(a.max_age); infer(x, s, a.seed)      # 예열(첫 호출 약 0.6 s), 실행 안 함
        print(f'[{run_id}] 시작  send={a.send}  speed={a.speed}  dt={dt:.3f} s  기록 {log_path}')
        run['t_start'] = time.time()
        for c in range(a.max_chunks):
            x, state, src = node.obs(a.max_age)
            raw, lat = infer(x, state, a.seed if a.fixed_noise else a.seed + c)
            k = min(a.exec_steps, len(raw))
            cmd, ok, reasons, notes = adapt(raw[:k], state)
            rec = dict(run_id=run_id, chunk=c, time=datetime.datetime.now().isoformat(timespec='milliseconds'),
                       mode=a.mode, env='real', input_source=dict(src, topic=a.img_topic), model=a.ckpt,
                       adapter=ADAPTER, task=a.task, state=state.round(5).tolist(), latency_ms=round(lat, 1),
                       raw_chunk=raw.round(5).tolist(), cmd_exec=cmd.round(5).tolist(),
                       ok=ok, reasons=reasons[:10], n_reasons=len(reasons), notes=notes, sent=False)
            print(f'chunk {c:2d}  ok={ok}  {lat:4.0f} ms  img_age {src["img_age_s"]:.2f}  '
                  f'cmd[-1] {np.round(cmd[-1], 3).tolist()}' + (f'  거부: {reasons[0]}' if reasons else '')
                  + (f'  {notes[0]}' if notes else ''))
            if not ok:
                log(rec); raise RuntimeError(f'어댑터 거부(chunk {c}): {reasons[0]}')
            if a.send:
                gh_g = node.send(node.grip, [GRIP], cmd[:, 4:5], dt)   # 그리퍼는 결과 안 기다림(캔에 막혀도 진행)
                gh_a = node.send(node.arm, ARM, cmd[:, :4], dt)
                rec['sent'] = True
                code, msg = node.wait(gh_a, k * dt + 5)
                rec['arm_result'] = [code, msg]
                node.active = [h for h in node.active if h is not gh_g]
            else:
                time.sleep(k * dt)
            log(rec)
        run['duration_s'] = round(time.time() - run['t_start'], 2)
        if a.send:
            try:
                import sys, termios; termios.tcflush(sys.stdin, termios.TCIFLUSH)
            except Exception:
                pass
            ok = ''
            while ok not in ('y', 'n', 'u'):
                ok = input('\n성공? (y=들어올린 채 2초 유지 / n=실패 / u=미확인): ').strip().lower()
            run['result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[ok]
            if input(f'원위치 복귀(p{a.pos}_grasp → 열기 → ready)? (y/n): ').strip().lower() == 'y':
                node.wait(node.send(node.arm, ARM, [[poses[f'p{a.pos}_grasp'][j] for j in ARM]], 3.0 / a.speed), 10 / a.speed)
                node.wait(node.send(node.grip, [GRIP], [[GRIP_OPEN]], 1.0 / a.speed), 5 / a.speed)
                node.wait(node.send(node.arm, ARM, [[poses['ready'][j] for j in ARM]], 3.0 / a.speed), 10 / a.speed)
        else:
            run['result'] = 'dry'
    except (RuntimeError, KeyboardInterrupt) as e:
        node.cancel_all()
        run['result'] = 'aborted'; run['reason'] = str(e) or 'Ctrl+C'
        print(f'\n중단: {run["reason"]}')
        traceback.print_exc() if not isinstance(e, KeyboardInterrupt) else None
    finally:
        run['end'] = datetime.datetime.now().isoformat(timespec='seconds')
        with open(os.path.join(a.out, 'runs.jsonl'), 'a') as rf:
            rf.write(json.dumps(run, ensure_ascii=False) + '\n')     # 실패·중단도 기록(분모 포함)
        print(json.dumps(run, ensure_ascii=False, indent=1))
        f.close(); rclpy.shutdown()


if __name__ == '__main__':
    main()
