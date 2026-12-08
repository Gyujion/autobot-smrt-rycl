#!/usr/bin/env python3
"""vla_run.py : SmolVLA 실물 실행 1회 (노트북 GPU에서 추론 → 어댑터 → 로봇 액션).

기본은 미전송(온라인 드라이런). --send 를 줄 때만 로봇에 보냄.
흐름: (--send) 열기 → ready → [엔터] → 반복{ 최신 영상·관절 → 추론 chunk[50×5] → 앞 exec_steps 스텝만
      어댑터 검사 → 통과 시 궤적 전송·완료 대기 / 거부 시 미전송·중단 } → 결과 y/n/u → (선택) 원위치
기록: <out>/<run_id>.jsonl (chunk마다 원출력·변환값·거부 사유·전송 여부·환경·입력 출처·모델)
      + /autobot/vla_log, /autobot/cmd 발행(파이에서 bag 녹화하면 함께 남음)

어댑터: adapter.py (v0.2 = v0.1 + 그리퍼 끝 높이 ≥ 0.152 m 검사). 내용은 adapter.py 머리말 참고.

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

import adapter
from adapter import ARM, GRIP, NAMES, GRIP_OPEN, adapt   # 어댑터 v0.2(같은 폴더 adapter.py)

FPS = 15


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


# Servo droop: the XM430s run P-only position control (firmware default gains), so under gravity they stop short of
# the goal by about k x torque. The bringup's sag model covers the bend behind the encoders, not this, and the sim arm
# (stiff drives) has none. Fitted on pa09 2026-12-07, moving ready -> [0, 0, 0, 0] (the way an approach goes; the
# friction makes the stop depend on the side it comes from): it sat at joint2 +1.09, joint3 +0.80, joint4 +0.55 deg
# (joint4 after --j4-offset). Same link model as opencr_system.cpp gravity_torque.
DROOP = (0.027, 0.024, 0.06)                     # rad per N m, joint2..4 (joint4 between the [0,0,0,0] 0.08 and ready)
_G, _M3, _C3, _L3, _M4, _C4, _L4, _M5, _C5 = 9.81, 0.1116, (0.00958, 0.11128), (0.024, 0.128), 0.1043, (0.09924, 0.0), \
    (0.124, 0.0), 0.3044, (0.03937, 0.02306)


def gravity_torque(q):
    """q joint1..4 (rad) -> gravity torque on joint2, joint3, joint4 (N m, + = pulls the arm forward / down)"""
    x = lambda p, a: p[0] * np.cos(a) + p[1] * np.sin(a)
    a3, a4 = q[1] + q[2], q[1] + q[2] + q[3]
    j3x = x(_L3, q[1]); j4x = j3x + x(_L4, a3)
    x3, x4, x5 = x(_C3, q[1]), j3x + x(_C4, a3), j4x + x(_C5, a4)
    return np.array([_G * (_M3 * x3 + _M4 * x4 + _M5 * x5), _G * (_M4 * (x4 - j3x) + _M5 * (x5 - j3x)), _G * _M5 * (x5 - j4x)])


class Runner(Node):
    # joint offsets (rad) from the robot's /joint_states to the URDF / sim angles: true = measured + OFFSET. The policy,
    # the adapter and logs work in true angles; commands go out as true - OFFSET. Set in main (--j4-offset)
    OFFSET = {}
    DROOP_FF = False                                              # aim arm goals DROOP x gravity torque above (gravity pulls them +)

    def __init__(self, img_topic, camera_url=''):
        super().__init__('vla_run')
        self.lock = threading.Lock()
        self.meas, self.t_js, self.img, self.t_img = {}, 0.0, None, 0.0
        self.names = NAMES                                   # state 순서. --adapter approach 는 팔 4개만
        self.active = []
        self.create_subscription(JointState, '/joint_states', self.cb_js, 10)
        # best effort, 최신 1장: 느린 Wi-Fi 수신자가 파이 발행을 붙잡지 않게
        if camera_url:
            threading.Thread(target=self.read_mjpeg, args=(camera_url,), daemon=True).start()
        else:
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

    def read_mjpeg(self, url):
        # the teleop recording path (logicat-teleop armcam -> armdash): q90 MJPEG over HTTP, decoded by FFmpeg and
        # saved as q95 JPEG, so the policy sees what the teleop dataset holds
        import cv2
        while True:
            cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
            while cap.isOpened():
                ok, bgr = cap.read()
                if not ok:
                    break
                jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
                with self.lock:
                    self.img, self.t_img = jpg, time.time()
            cap.release()
            time.sleep(1.0)                                   # stream down (armcam restart, Wi-Fi): retry

    def obs(self, max_age, wait=1.5):
        # a Wi-Fi hiccup can hold frames back for ~1 s: the arm is standing still between chunks, so wait for a
        # fresh frame (up to `wait` s) instead of giving up on the first stale one
        deadline = time.time() + wait
        while True:
            with self.lock:
                img, t_img, meas, t_js = self.img, self.t_img, dict(self.meas), self.t_js
            now = time.time()
            if img is None or now - t_img <= max_age or now >= deadline:
                break
            time.sleep(0.02)
        if img is None:
            raise RuntimeError('영상 수신 0회(토픽·DDS 설정 확인)')
        if now - t_img > max_age:
            raise RuntimeError(f'영상 오래됨(age {now - t_img:.2f} s > {max_age})')
        if now - t_js > 0.5 or any(n not in meas for n in self.names):
            raise RuntimeError('관절값 없음/오래됨')
        pil = Image.open(io.BytesIO(img)).convert('RGB')
        x = torch.from_numpy(np.asarray(pil).copy()).permute(2, 0, 1).float() / 255.0   # [3,480,640], 0~1
        state = np.array([meas[n] + self.OFFSET.get(n, 0.0) for n in self.names], dtype=np.float32)
        return x, state, dict(img_age_s=round(now - t_img, 3), js_age_s=round(now - t_js, 3), img_size=list(pil.size))

    def send(self, client, names, pts, dt):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        off = np.array([self.OFFSET.get(n, 0.0) for n in names])
        ff = (lambda p: np.r_[0.0, np.array(DROOP) * gravity_torque(p)]) if self.DROOP_FF and list(names) == ARM else (lambda p: 0.0)
        pts = [np.asarray(p, float) - ff(np.asarray(p, float)) - off for p in pts]   # aim above by the droop; true -> robot's own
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
    ap.add_argument('--camera-url', default='',
                    help='teleop camera path: armcam MJPEG, e.g. http://<robot Pi>:8080/stream (overrides --img-topic)')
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
    ap.add_argument('--j4-offset', type=float, default=0.0,
                    help='approach: joint4 true - measured (rad). pa09 measured -0.0195 (-1.12 deg) on 2026-12-07 (D435 floor '
                         'plane at 7 arm poses vs URDF TF); the team then set every robot zero with the servo Homing Offset, '
                         'so the default is 0 until re-measured')
    ap.add_argument('--droop-ff', action='store_true',
                    help='approach: aim the arm goals above by the servo droop under gravity (DROOP). Off by default: the '
                         'real teleop data and the sim (servo stiffness) both keep the droop uncorrected')
    ap.add_argument('--stop-range', type=float, default=0.08,
                    help='approach: stop when a chunk\'s commands and the joints stay within this range (rad), as in the sim eval; 0 = run all chunks')
    ap.add_argument('--repeat', action='store_true',
                    help='한 번 끝나면 같은 프로세스에서 다음 시도(모델을 다시 불러오지 않음). 엔터=같은 명령문, 새 명령문 입력, q=종료')
    ap.add_argument('--adapter', choices=['can', 'paper', 'approach'], default='can',
                    help='paper: 종이팩 시뮬 정책 시험용(손끝 높이 하한·그리퍼 범위를 명령문별로, adapter.PROFILES) / '
                         'approach: sim VLA 접근 데이터셋(sim_vla_v1) 정책. 팔 4개만, 10 fps, ready = START_POSE, '
                         '그리퍼는 처음에 SRDF open(0.0225)으로 연 뒤 건드리지 않음(잡기는 알고리즘), --task "approach the can" 등')
    a = ap.parse_args()
    approach = a.adapter == 'approach'
    if a.adapter == 'paper':
        adapter.use_profile(a.task)
    if approach:
        adapter.use_profile(a.task, 'approach')
    ADAPTER = adapter.ADAPTER
    fps = 10 if approach else FPS                          # sim_vla_v1 은 10 fps
    grip_open = 0.0225 if approach else GRIP_OPEN          # SRDF open = 시뮬 데이터의 손가락 위치

    os.makedirs(a.out, exist_ok=True)
    # approach: START_POSE (= SRDF ready, logicat-teleop) 고정, 자세 파일 불필요
    poses = {'ready': dict(zip(ARM, [0.0, -0.446, -1.072, 1.985]))} if approach else yaml.safe_load(open(a.poses))
    dt = 1.0 / fps / a.speed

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

    rclpy.init(); node = Runner(a.img_topic, a.camera_url)
    if approach:
        node.names = ARM
        Runner.OFFSET = {'joint4': a.j4_offset}
        Runner.DROOP_FF = a.droop_ff
    ex = MultiThreadedExecutor(); ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    try:
        while True:
            run_id = f"vla_{datetime.datetime.now():%m%d_%H%M%S}"
            log_path = os.path.join(a.out, f'{run_id}.jsonl')
            run = dict(run_id=run_id, mode=a.mode, env='real', send=a.send, ready=a.ready, model=a.ckpt, adapter=ADAPTER, task=a.task, j4_offset=Runner.OFFSET.get('joint4', 0.0), droop_ff=Runner.DROOP_FF,
                       speed=a.speed, exec_steps=a.exec_steps, max_chunks=a.max_chunks, seed=a.seed,
                       fixed_noise=a.fixed_noise, img_topic=a.img_topic, camera_url=a.camera_url,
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
                    node.wait(node.send(node.grip, [GRIP], [[grip_open]], 1.0 / a.speed), 5 / a.speed)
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
                               mode=a.mode, env='real', input_source=dict(src, topic=a.camera_url or a.img_topic), model=a.ckpt,
                               adapter=ADAPTER, task=a.task, state=state.round(5).tolist(), latency_ms=round(lat, 1),
                               raw_chunk=raw.round(5).tolist(), cmd_exec=cmd.round(5).tolist(),
                               ok=ok, reasons=reasons[:10], n_reasons=len(reasons), notes=notes, sent=False)
                    print(f'chunk {c:2d}  ok={ok}  {lat:4.0f} ms  img_age {src["img_age_s"]:.2f}  '
                          f'cmd[-1] {np.round(cmd[-1], 3).tolist()}' + (f'  거부: {reasons[0]}' if reasons else '')
                          + (f'  {notes[0]}' if notes else ''))
                    if not ok:
                        log(rec); raise RuntimeError(f'어댑터 거부(chunk {c}): {reasons[0]}')
                    if a.send:
                        gh_g = None if approach else node.send(node.grip, [GRIP], cmd[:, 4:5], dt)   # 그리퍼는 결과 안 기다림(캔에 막혀도 진행)
                        gh_a = node.send(node.arm, ARM, cmd[:, :4], dt)
                        rec['sent'] = True
                        code, msg = node.wait(gh_a, k * dt + 5)
                        rec['arm_result'] = [code, msg]
                        node.active = [h for h in node.active if h is not gh_g]
                    else:
                        time.sleep(k * dt)
                    log(rec)
                    # handoff: the commands and the joints stayed inside a small box over this chunk (1 s at 10 steps),
                    # the same rule as the sim evaluation (sim_vla_collect.py --stop-range)
                    if approach and a.stop_range > 0 and c > 0 and \
                            np.ptp(np.vstack([cmd[:, :4], state[None, :4]]), 0).max() < a.stop_range:
                        run['stopped_chunk'] = c
                        print(f'정지: chunk {c}에서 1초 동안 변동 폭 < {a.stop_range} rad (넘겨줄 자리)')
                        break
                run['duration_s'] = round(time.time() - run['t_start'], 2)
                if a.send:
                    try:
                        import sys, termios; termios.tcflush(sys.stdin, termios.TCIFLUSH)
                    except Exception:
                        pass
                    ok = ''
                    while ok not in ('y', 'n', 'u'):
                        ok = input('\n성공? ' + ('(y=잡을 자리에 멈춤 / n=실패 / u=미확인): ' if approach else
                                                  '(y=들어올린 채 2초 유지 / n=실패 / u=미확인): ')).strip().lower()
                    run['result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[ok]
                    if approach:
                        if input('ready로 복귀? (y/n): ').strip().lower() == 'y':
                            node.wait(node.send(node.arm, ARM, [[poses['ready'][j] for j in ARM]], 3.0 / a.speed), 10 / a.speed)
                    elif input(f'원위치 복귀(p{a.pos}_grasp → 열기 → ready)? (y/n): ').strip().lower() == 'y':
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
                f.close()
            if not a.repeat:
                break
            nxt = input(f'\n다음 시도? (엔터 = "{a.task}" 다시 / 새 명령문 / q = 종료): ').strip()
            if nxt.lower() == 'q':
                break
            if nxt:
                a.task = nxt
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
