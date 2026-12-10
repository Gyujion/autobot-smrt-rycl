#!/usr/bin/env python3
"""vla_run_v4.py : SmolVLA 4차원(팔 접근 전용) 실물 실행 1회 — 노트북 GPU 추론 → 어댑터 v1.1-4d → pa24 팔.

기본은 미전송(온라인 드라이런: 실제 영상·관절로 추론·검사·기록만). --send 를 줄 때만 로봇이 움직임.
--session: 모델·ROS 연결을 한 번 만들고 회차를 이어서 실행(명령문 번호·회차 ID·조건을 회차마다 입력, q로 끝)
흐름
  (--send) 그리퍼 열기 → 시작 자세 [0, −0.46, −1.05, 2.04] → [엔터]
  → 반복{ 최신 영상·관절 → 추론 chunk[50×4] → 앞 --exec-steps 스텝 어댑터 검사
          → 통과: 궤적 전송·완료 대기 / 거부: 미전송·중단(사유 기록) }
     접근 끝 = 실행 구간 이동량 < --still rad (2번째 chunk부터) 또는 --max-chunks
  → (선 병만) 손 기울기 유지하고 손끝 반대 방향으로 2 cm 후퇴(--retract-cm로 조정, --no-retract로 끔)
  → (--send, 확인 후) 스크립트 집기(팀 mission_fsm grasp()와 같게): 끝까지 닫기(−0.0063) → 판정 → carry 자세로 들기
     → 2 s → held = 위치 > −0.0033 그리고 |전류| ≥ 0.1 A
  → 사람 판정 y/n/u → (--place) 팀 SRDF place/place_can 자세 → 열기 → carry → 놓기 판정 / 아니면 그리퍼 열기
--place-test place|place_can : VLA 없이 carry → 놓기 자세 → carry (수거함과 부딪히는지 물체 없이 확인)
기록 (<out>/<trial_id>/)
  chunks.jsonl : chunk마다 원출력·변환값·거부 사유·전송 여부·환경·입력 출처·모델·어댑터
  cNN.jpg      : 그 chunk에 넣은 입력 영상(받은 JPEG 그대로)
  <out>/runs.jsonl : 회차 요약 1줄(실패·중단·미확인 포함 = 분모)
  + /autobot/vla_log(String JSON), /autobot/cmd(JointState) 발행 → Pi에서 bag 녹화 시 함께 남음

실행 환경: 노트북 Ubuntu 24.04, ROS 2 Lyrical source + ~/git/team_project/autobot-smrt-rycl/vla/.venv
  (Python 3.12, lerobot 0.7.0, PyTorch CUDA 12.8). 예상 VRAM 약 1 GB, 추론 약 90 ms/chunk(드라이런 88 ms)
  DDS(12/9 오후 확정): 노트북·pa24 모두 팀 XML(~/.ros/autobot_fastdds.xml, UDP+SHM, peer range 64) + 서로 ROS_STATIC_PEERS,
       LARGE_DATA 안 씀. (LARGE_DATA + 고정 peer는 찾기 성공률 35%, 팀 XML 양쪽은 8/8)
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
                        retract_path, smooth_chunk, to_model_state, urdf_limits)

FPS = 10                       # 학습 데이터 fps
GRIP = 'gripper_left_joint'
GRIP_OPEN = 0.0189            # adapter.py v0.2와 같은 값(팀 SRDF open 0.0225보다 덜 엶: 접근 중 물체 건드림 줄임)
# 잡기 판정은 팀 mission_fsm.py(develop)와 같게(12/9 오후): 끝까지 닫기 명령 → 위치 + 전류
GRIP_CLOSE = -0.0063          # 팀 GRIPPER_CLOSED. 서보 전류 제한 모드라 물체에 닿으면 거기서 멈춤
GRASP_MARGIN = 0.003          # 팀 GRASP_MARGIN: 완전히 닫힌 위치까지 이만큼 남기고 멈췄으면 물체에 막힌 것
HELD_A = 0.1                  # 팀 HELD_A(A): 쥐면 약 0.21 A, 빈손 끝까지 닫힘 0.02 A 이하(팀 12-05 측정)
# held 규칙 v2.1(12/9 17:00, 연습 p23~p32 실측, 평가 전 확정): 들고 2 s 뒤 전류(부호 있음) ≥ HELD_A_V2 이면 잡음(위치 조건 없음).
#   부호: 쥐고 있으면 항상 +(0.046~0.226), 빈손 닫힘 순간 −0.024(p31) → 절댓값 쓰면 0.025와 0.001 차이라 부호 있는 값으로.
#   빈손 끝까지 닫힘(p25·26) 전류 0.000 / 찌그러진 팩(p24·27·28) 0.046~0.078 / 병(p23) 0.191.
#   팀 규칙(위치 > −0.0033 & 전류 ≥ 0.1)은 찌그러진 팩 3/3을 '못 잡음'으로 판정 → 팀 공유 필요. 팀 규칙 결과도 함께 기록
HELD_A_V2 = 0.025
# held 규칙 v3 후보(12/9 18:00): 그리퍼 전류 규칙(v2.1) 또는 '무게' 규칙.
#   빨간 부분(목) 걸쳐 들기는 그리퍼가 병에 닿지 않아 위치·전류가 빈손과 같음(p36·p41·p43) → 팔이 느끼는 무게로 판정.
#   12/9 실측(시작 자세로 든 뒤 joint3 전류 1 s 평균): 빈손 −0.1087·−0.1095 / 선 병 −0.1256·−0.1294 → 차이 약 −0.018
#   같은 회차 안에서 '시작 자세 빈손'(접근 전) 값을 기준으로 빼서 로봇·시간에 따른 차이를 없앰: Δj3 ≤ WEIGHT_J3_DELTA 이면 잡음
#   ❗ Δ 방식은 아직 실측 검증 전(기준값 기록을 이번에 추가) → 빈손·선 병 각 2회로 확인 후 평가 전 고정
WEIGHT_J3_DELTA = -0.009     # 이하이면 '든 것 있음'
WEIGHT_J3_EMPTY = -0.004      # 이상이면 '빈손'. 둘 사이 = '미확인'(떨림·마찰로 애매) → 1번 다시 잼, 그래도 애매하면 미확인
WEIGHT_STD_MAX = 0.008        # 2 s 동안 joint3 전류 흔들림(표준편차)이 이보다 크면 '떨림' → 다시 잼(12/9 정지 상태 0.0025~0.0052)
# 접근 끝 → 닫기 전 후퇴(12/9 17:05 결정, A안): 선 병은 VLA가 너무 깊이 들어가 뚜껑이 손가락 뿌리 쪽에 옴(p_1209_10·31, 사진)
#   → 손 기울기 유지하고 손끝 반대 방향으로 뒤로. 값은 사용자 실측 판단 3 cm. 다른 명령문은 0(성공 중이라 건드리지 않음)
#   12/9 17:25: 3 cm(p34·p35)는 사람 판정 성공이지만 전류 0~0.019(뚜껑을 쥐지 못하고 걸쳐서 듦, 오른쪽 3 cm 배치는 '간신히')
#   → 사용자 제안 2 cm(대각선·좌우 배치 여유). 2 cm 결과로 다시 판단
RETRACT_M = {'pick up the standing bottle': 0.02}
# 12/9 17:40: 2 cm(p36~38) 사람 3/3 성공(가운데·좌우 3 cm), 그러나 손가락이 끝까지 닫히고 전류 0~0.02
#   → 뚜껑을 쥐지 않고 뚜껑 아래(목)에서 걸쳐 듦(추정). 뚜껑을 쥐도록 닫기 전 위로 RAISE_M 올리는 후보 시험 중(기본 0)
RAISE_M = {'pick up the standing bottle': 0.0}
# 팀 model/waffle.srdf(develop) 팔 프리셋. place·place_can은 URDF 계산값(실물 티칭 전)
ARM_PRESETS = {'carry': [0.0, -0.86, -0.38, 1.43],
               'place': [0.0, 1.35, -0.45, -1.0],
               'place_can': [-0.52, 1.35, -0.9, -0.2],
               # 12/9 실물: place는 내려가는 중 수거함 뒷벽에 닿을 듯 말 듯 → 손끝 방향(q2+q3+q4) 유지하고 덜 뻗는 후보.
               # FK 끝점 x 0.253→0.230, 경로 최대 x 0.272→0.254(1.8 cm 덜 감), z 0.098→0.104. 실물 확인 후 팀 SRDF 반영 여부 결정
               'place_v2': [0.0, 1.2, -0.1, -1.2],
               # 12/9 p_1209_24: place_v2로 가는 높은 구간에서 든 물체가 파이캠에 닿음 → 사용자 제안 "위에서 떨어뜨리기".
               # FK 끝 (0.244, 0, 0.204), 손끝은 실측상 약 3 cm 낮음(≈ 0.17 m, 수거함 벽 0.16 m 바로 위), 경로가 끝점보다 앞으로 안 나감,
               # carry에서 관절 최대 이동 1.4 rad(place_v2는 2.6). 앞 턱이 2.5 cm뿐이라 튀어 나가는지 확인 필요
               'place_high': [0.0, 0.54, -0.36, 0.22],
               # 12/9 p25~28: 팀 carry 자세에서 든 물체가 파이캠에 닿음. 오전 p01~p22는 시작 자세로 들었고 닿았다는 보고 없음
               #   → 운반 자세 후보 = VLA 시작 자세(= 팀 SRDF observe와 거의 같음). FK 손끝 x 0.001(몸체 안), z 0.363
               'start': [0.0, -0.46, -1.05, 2.04],
               # 12/10 place_can(SRDF)은 옛 place와 같은 '뻗어 내려 넣기' 계열: FK 손끝 z 0.097(수거함 벽 0.16 m보다 낮음).
               #   실물 확인 전 후보 = place_high의 joint2~4 + joint1 −0.52(E1 도킹 시 수거함 중심이 오른쪽 0.20 m).
               #   FK 끝 (0.199, −0.161, 0.204). 실물 확인 후 팀 SRDF 반영 여부 결정
               'place_can_high': [-0.52, 0.54, -0.36, 0.22],
               # 12/10 실물: place_can, place_can_high 모두 물체 없이 수거함 앞벽에 닿음(joint1 −30°라 앞으로 덜 뻗음: 손끝이 앞벽 너머 3.6 cm).
               #   후보 v2 = 손끝 20° 아래 유지, 앞벽 위 가장 낮은 점 FK 0.237 m(high 0.204보다 3.3 cm 위), 손끝 (0.221, −0.172, 0.237)
               'place_can_v2': [-0.52, 0.82, -1.10, 0.64],
               # 12/10 g_1210_155421·155612: place_can_high로 캔을 들고 가면 캔 아랫부분이 수거함 벽에 걸림(0/2).
               #   v3 = 든 캔 아래(약 6 cm)까지 벽 위로: 앞벽 근처 팔 최저점 FK 0.27 m 이상(경로 포함), 손끝 10° 아래,
               #   손끝 (0.233, −0.136, 0.281), 캔 중심 추정(손끝 2.5 cm 안쪽) (0.211, −0.126) → 앞벽·왼벽 여유 각 약 1.2 cm(FK)
               'place_can_v3': [-0.41, 0.72, -1.10, 0.56],
               # 12/10 g_1210_161505: v3도 캔 아래가 벽에 걸림(VLA가 캔 윗부분을 잡아 손 아래로 약 11 cm 늘어짐).
               #   v4 = 손 수평, 잡은 높이 FK 0.33 m(캔 바닥 추정 0.19 m), 손끝 (0.227, −0.130, 0.331), 앞·왼벽 여유 0.5~0.7 cm(FK)
               'place_can_v4': [-0.40, 0.75, -1.34, 0.53]}
IMG_SIZE = (640, 480)
DEFAULT_CKPT = '~/autobot_data/train/teleop_v4_0_s20k/checkpoints/020000/pretrained_model'


def dur(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


def ckpt_name(p):
    parts = os.path.normpath(p).split(os.sep)
    return '/'.join(parts[-4:-1]) if len(parts) >= 4 else p    # 예: teleop_v4_0_s20k/checkpoints/020000


class Runner(Node):
    def __init__(self, img_topic, name='vla_run_v4'):
        super().__init__(name)
        self.lock = threading.Lock()
        self.meas, self.t_js, self.img, self.t_img, self.urdf = {}, 0.0, None, 0.0, None
        self.eff = {}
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
            if len(m.effort) == len(m.name):          # 전류(effort)를 안 내보내는 드라이버면 비워 둠(팀 FSM과 같음)
                for n, e in zip(m.name, m.effort):
                    self.eff[n] = e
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

    def effort(self, name):
        with self.lock:
            return self.eff.get(name)

    def holding(self):
        """반환 (held_v2, held_team, 위치, 전류).
        held_team = 팀 mission_fsm.holding(): 완전히 닫히기 전에 멈췄고 전류 ≥ HELD_A(전류가 없으면 위치만)
        held_v2   = 전류 ≥ HELD_A_V2, 부호 있음(전류가 없으면 팀 규칙)"""
        pos, cur = self.joint(GRIP), self.effort(GRIP)
        team = pos is not None and pos > GRIP_CLOSE + GRASP_MARGIN and (cur is None or abs(cur) >= HELD_A)
        v2 = team if cur is None else cur >= HELD_A_V2
        return v2, team, pos, cur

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
    ap.add_argument('--task', default=None, help='명세 v1.2: pick up the {standing|lying} {can|bottle|carton}. --session이면 회차마다 물음')
    ap.add_argument('--trial-id', default=None, help='회차 ID(없으면 v4_MMDD_HHMMSS). --session이면 회차마다 물음')
    ap.add_argument('--session', action='store_true',
                    help='모델·ROS 연결을 한 번만 만들고 여러 회차를 이어서 실행(12/9: 회차마다 새로 접속하면 영상 연결이 번갈아 실패)')
    ap.add_argument('--prefix', default=None, help='--session 회차 ID 앞부분(기본 p_MMDD_, eval_unit이면 e_MMDD_)')
    ap.add_argument('--mode', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--cond', default='', help='시험 조건 메모(물체·위치·각도 등). 예: "lying bottle 0deg center"')
    ap.add_argument('--robot', default='pa24', help='기록용 로봇 이름(예: pa21). OFFSET·시작 자세는 pa24 실측값 그대로')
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
    ap.add_argument('--place', default='none', choices=['none', 'place', 'place_can', 'place_v2', 'place_high', 'place_can_high', 'place_can_v2', 'place_can_v3', 'place_can_v4'],
                    help='잡은 뒤 놓기: 팀 SRDF 프리셋(place = PET·carton 수거함, place_can = 캔 수거함). 로봇을 수거함에 도킹한 위치에 두고 사용')
    ap.add_argument('--no-retract', action='store_true', help='선 병 후퇴 보정 끄기(비교용)')
    ap.add_argument('--retract-cm', type=float, default=None, help='선 병 후퇴 거리 직접 지정(cm, 연습용 조정)')
    ap.add_argument('--raise-cm', type=float, default=None, help='선 병 닫기 전 위로 올림(cm, 연습용 조정, 기본 0)')
    ap.add_argument('--carry', default='start', choices=['start', 'carry'],
                    help='들기·운반 자세. start = VLA 시작 자세(기본, 12/9 팀 carry는 든 물체가 파이캠에 닿음), carry = 팀 SRDF')
    ap.add_argument('--place-test', default=None, choices=['place', 'place_can', 'place_v2', 'place_high', 'place_can_high', 'place_can_v2', 'place_can_v3', 'place_can_v4'],
                    help='VLA 없이 carry → 놓기 자세 → carry만(물체 없이 수거함과 부딪히는지 확인). 그리퍼는 그대로')
    ap.add_argument('--wait', type=float, default=40, help='첫 입력(영상·관절·URDF) 대기 한계(s)')
    ap.add_argument('--max-age', type=float, default=0.5, help='영상 최대 나이(s, 노트북 수신 시각 기준)')
    ap.add_argument('--smooth', type=int, default=SMOOTH, help='원출력 이동평균 창(1 = 끔 = 어댑터 v1.1-4d)')
    ap.add_argument('--no-offset', action='store_true', help='team→ROS 각도 보정 끄기(비교용)')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs'))
    a = ap.parse_args()

    if not a.session and not a.place_test:
        if not a.task: raise SystemExit('--task 필요(또는 --session, --place-test)')
        if not TASK_RE.match(a.task): raise SystemExit(f'명령문이 명세 v1.2 밖: {a.task!r}')
    ckpt = os.path.expanduser(a.ckpt)
    dt = 1.0 / FPS / a.speed
    offset = not a.no_offset
    ADAPTER = adapter_name(a.smooth)
    os.makedirs(a.out, exist_ok=True)

    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    policy = SmolVLAPolicy.from_pretrained(ckpt); policy.to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=ckpt)

    def infer(x, state_model, seed, task):
        torch.manual_seed(seed); policy.reset()
        batch = pre({'observation.state': torch.from_numpy(state_model.astype(np.float32)),
                     'observation.images.camera1': x, 'task': task})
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

    def arm_effort_avg(sec):
        """sec 동안 10 Hz로 재서 관절별 중앙값(튀는 값에 덜 흔들림)과 표준편차"""
        vals = []
        for _ in range(int(sec * 10)):
            vals.append([node.effort(n) or 0.0 for n in ARM]); time.sleep(0.1)
        return np.round(np.median(vals, 0), 4).tolist(), np.round(np.std(vals, 0), 4).tolist()

    def weight_check(base_j3):
        """들고 있는 자세에서 무게 판정. 반환 (판정 True/False/None, Δj3, 중앙값, 표준편차, 잰 횟수)
        떨림(표준편차 > WEIGHT_STD_MAX)이나 애매한 값이면 1번 더 재고, 그래도 애매하면 None(미확인)"""
        for k in (1, 2):
            med, sd = arm_effort_avg(2.0)
            d = round(med[2] - base_j3, 4)
            if sd[2] > WEIGHT_STD_MAX:
                verdict = None
            elif d <= WEIGHT_J3_DELTA:
                verdict = True
            elif d >= WEIGHT_J3_EMPTY:
                verdict = False
            else:
                verdict = None
            if verdict is not None or k == 2:
                return verdict, d, med, sd, k
            time.sleep(0.5)

    def wait_inputs(run):
        """영상·관절·URDF 대기(최대 --wait s). 3 s마다 무엇이 없는지 출력"""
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
                    try: n_nodes = len(node.get_node_names())
                    except Exception: n_nodes = -1
                    print(f'  대기 {el:4.1f} s: 영상 {"O" if node.img else "X"}  관절 {"O" if node.meas else "X"}  '
                          f'URDF {"O" if node.urdf else "X"}  찾은 노드 {n_nodes}개  ({e})')
                time.sleep(0.2)
        run['wait_s'] = round(time.time() - t0, 1); run['img_resub'] = node.n_resub
        try: run['n_nodes'] = len(node.get_node_names())
        except Exception: pass
        run['dds_profile'] = os.environ.get('FASTDDS_DEFAULT_PROFILES_FILE', '')
        run['static_peers'] = os.environ.get('ROS_STATIC_PEERS', '')

    def run_trial(task, trial, cond):
        tdir = os.path.join(a.out, trial)
        os.makedirs(tdir)
        run = dict(trial_id=trial, mode=a.mode, cond=cond, env='real', robot=a.robot, send=a.send,
                   goto_start=a.goto_start, session=a.session, model=ckpt_name(ckpt), model_path=ckpt, data=DATA_REF,
                   adapter=ADAPTER, smooth=a.smooth, offset=offset, task=task,
                   speed=a.speed, dt_exec=round(dt, 3), exec_steps=a.exec_steps, max_chunks=a.max_chunks,
                   still=a.still, still_cm=a.still_cm, held_rule=f'v3 cand: grip effort>={HELD_A_V2} OR d_j3<={WEIGHT_J3_DELTA} (unknown {WEIGHT_J3_DELTA}<d<{WEIGHT_J3_EMPTY} or std>{WEIGHT_STD_MAX}) (team: pos>{GRIP_CLOSE + GRASP_MARGIN:.4f} & |effort|>={HELD_A})',
                   carry=a.carry, retract_m=0.0 if a.no_retract else (
                       a.retract_cm / 100 if a.retract_cm is not None and task in RETRACT_M else RETRACT_M.get(task, 0.0)),
                   raise_m=0.0 if a.no_retract else (
                       a.raise_cm / 100 if a.raise_cm is not None and task in RAISE_M else RAISE_M.get(task, 0.0)),
                   place=a.place, seed=a.seed, img_topic=a.img_topic,
                   start=datetime.datetime.now().isoformat(timespec='seconds'))
        f = open(os.path.join(tdir, 'chunks.jsonl'), 'a')

        def log(rec):
            f.write(json.dumps(rec, ensure_ascii=False) + '\n'); f.flush()
            node.pub_log.publish(String(data=json.dumps(rec, ensure_ascii=False)))

        approach_end = None
        try:
            # 1) 입력 대기
            wait_inputs(run)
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
                time.sleep(0.5)
                run['arm_effort_base'], run['arm_effort_base_std'] = arm_effort_avg(2.0)   # 무게 판정 기준: 같은 자세, 빈 그리퍼
                print(f"팔 관절 전류(시작 자세, 빈손 기준) j1~j4 {run['arm_effort_base']}")
                input('\n시작 자세 도착. 물체 배치·주변 확인 후 엔터 (중단: Ctrl+C) ')
            else:
                _, s, _, _ = node.obs(a.max_age)
                run['start_dev'] = round(float(np.max(np.abs(s - START_POSE_ROS))), 3)
                if run['start_dev'] > 0.05:      # 학습 분포 밖 입력 → 의미 없는 출력. 먼저 시작 자세로
                    raise RuntimeError(f"시작 자세 아님(최대 차이 {run['start_dev']} rad) → --goto-start 추가")

            x, s, _, _ = node.obs(a.max_age); infer(x, to_model_state(s, offset), a.seed, task)   # 예열, 실행 안 함
            print(f'[{trial}] 시작  send={a.send}  speed={a.speed}  dt={dt:.3f} s  {task}  기록 {tdir}')

            # 3) VLA 접근
            run['t_start'] = time.time()
            approach_end, n_sent = 'max_chunks', 0
            for c in range(a.max_chunks):
                x, state, jpg, src = node.obs(a.max_age)
                with open(os.path.join(tdir, f'c{c:02d}.jpg'), 'wb') as im:
                    im.write(jpg)
                sm = to_model_state(state, offset)
                raw, lat = infer(x, sm, a.seed + c, task)
                k = min(a.exec_steps, len(raw))
                raw_s = smooth_chunk(raw, sm, a.smooth)
                cmd, ok, reasons, notes = adapt(raw_s[:k], state, dt, lim, offset)
                move = float(np.max(np.abs(cmd[-1] - state))) if ok else None
                d_ee_cm = float(np.linalg.norm(fk(cmd[-1]) - fk(cmd[0])) * 100) if ok else None
                rec = dict(trial_id=trial, chunk=c, time=datetime.datetime.now().isoformat(timespec='milliseconds'),
                           mode=a.mode, env='real', input_source=dict(src, topic=a.img_topic, jpg=f'c{c:02d}.jpg'),
                           model=ckpt_name(ckpt), adapter=ADAPTER, task=task, state_ros=state.round(5).tolist(),
                           state_model=sm.round(5).tolist(), latency_ms=round(lat, 1),
                           raw_chunk=raw.round(5).tolist(), cmd_exec=cmd.round(5).tolist(), move=move,
                           ee_move_cm=d_ee_cm, ok=ok, reasons=reasons[:10], n_reasons=len(reasons), notes=notes,
                           sent=False)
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
                still = (float(np.max(np.abs(cmd[-1] - cmd[0]))) < a.still) if a.still is not None else (d_ee_cm < a.still_cm)
                print(f'          그리퍼 끝 이동 {d_ee_cm:.1f} cm')
                if c >= 1 and still:
                    approach_end = 'still'; break
            run.update(approach_end=approach_end, n_chunks=c + 1, n_sent=n_sent,
                       approach_s=round(time.time() - run['t_start'], 2))
            print(f"\n접근 끝: {approach_end}  chunk {c + 1}개  {run['approach_s']} s")

            # 3.5) 후퇴 보정(선 병): 측정 자세에서 손끝 반대 방향으로 run['retract_m'] 만큼
            if run['retract_m'] > 0 or run['raise_m'] > 0:
                _, s_end, _, _ = node.obs(a.max_age)
                path, err = retract_path(s_end, run['retract_m'], lim=lim, raise_m=run['raise_m'])
                run.update(retract_from=s_end.round(4).tolist(), retract_to=path[-1].round(4).tolist(),
                           retract_ee_cm=round(float(np.linalg.norm(fk(path[-1]) - fk(s_end))) * 100, 2))
                print(f"후퇴 {run['retract_m'] * 100:.1f} cm, 올림 {run['raise_m'] * 100:.1f} cm: {np.round(s_end, 3).tolist()} → {np.round(path[-1], 3).tolist()}"
                      f"  (손끝 이동 {run['retract_ee_cm']} cm, IK 오차 {err * 1000:.1f} mm)")
                if a.send:
                    node.wait(node.send(node.arm, ARM, path, 2.0 / a.speed / len(path)), 10 / a.speed)
                    time.sleep(0.3)

            # 4) 스크립트 집기 → held 판정(팀 FSM grasp(): 닫기 → 판정 → carry로 들기 → 다시 판정) → (선택) 놓기
            run['auto_held'] = None
            placed = False
            if a.send:
                go = 'y' if a.grasp else ask('집기 진행(닫기→들기)? (y/n): ', ('y', 'n'))
                if go == 'y':
                    gh = node.send(node.grip, [GRIP], [[GRIP_CLOSE]], 1.5 / a.speed)
                    try: node.wait(gh, 6 / a.speed)
                    except RuntimeError:                            # 물체에 막혀 목표에 못 감 = 정상. 취소하지 않음
                        node.active = [h for h in node.active if h is not gh]   # (취소하면 목표가 현재 위치로 바뀌어 쥐는 힘이 빠짐)
                    time.sleep(0.5)
                    h1, t1, p1, c1 = node.holding()
                    run['t_grasp_s'] = round(time.time() - run['t_start'], 2)
                    node.wait(node.send(node.arm, ARM, [ARM_PRESETS[a.carry]], 3.0 / a.speed), 10 / a.speed)
                    time.sleep(2.0)
                    h2, t2, p2, c2 = node.holding()
                    held_w = None
                    if run.get('arm_effort_base'):
                        held_w, d, med, sd, k = weight_check(run['arm_effort_base'][2])
                        run.update(d_j3=d, arm_effort_hold=med, arm_effort_hold_std=sd, weight_tries=k)
                        print(f"팔 관절 전류(들고, 2 s 중앙값) j1~j4 {med}  흔들림 {sd}  Δj3 {d} ({k}회 잼)"
                              f" → 무게 판정 {({True: '있음', False: '빈손', None: '미확인'})[held_w]}"
                              f" (있음 ≤ {WEIGHT_J3_DELTA} < 미확인 < {WEIGHT_J3_EMPTY} ≤ 빈손, 떨림 > {WEIGHT_STD_MAX})")
                    run['held_weight'] = held_w
                    # v3: 그리퍼 전류로 잡음이면 잡음. 아니면 무게 판정(있음/빈손/미확인=None)
                    v3 = True if h2 else held_w
                    run.update(grip_closed=p1, grip_closed_effort=c1, held_closed=h1,
                               grip_hold=p2, grip_hold_effort=c2, auto_held_v21=h2, auto_held_team=t2,
                               auto_held=v3,
                               cycle_s=round(time.time() - run['t_start'], 2))
                    print(f'닫힘: 위치 {p1} 전류 {c1}   {a.carry} 2 s: 위치 {p2} 전류 {c2}'
                          f'  → 그리퍼 전류 판정(v2.1)={h2}  팀 규칙={t2}  → held(v3 = 전류 또는 무게)={run["auto_held"]}')
                r = ask('\n집기 성공? (y=들어 올린 자세에서 2초 물고 있음 / n=실패 / u=미확인): ', ('y', 'n', 'u'))
                run['result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[r]
                if a.place != 'none' and go == 'y':
                    if ask(f'놓기 진행({a.place})? (y/n): ', ('y', 'n')) == 'y':
                        tp = time.time()
                        node.wait(node.send(node.arm, ARM, [ARM_PRESETS[a.place]], 4.0 / a.speed), 12 / a.speed)
                        time.sleep(0.5)
                        node.wait(node.send(node.grip, [GRIP], [[GRIP_OPEN]], 1.0 / a.speed), 5 / a.speed)
                        time.sleep(0.5)
                        node.wait(node.send(node.arm, ARM, [ARM_PRESETS[a.carry]], 4.0 / a.speed), 12 / a.speed)
                        placed = True
                        run['place_s'] = round(time.time() - tp, 2)
                        run['cycle_place_s'] = round(time.time() - run['t_start'], 2)
                        pr = ask('놓기 성공? (y=수거함 안 / n=밖·걸림 / u=미확인): ', ('y', 'n', 'u'))
                        run['place_result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[pr]
                        run['place_note'] = input('놓기 메모(위치·걸림 등, 엔터=없음): ').strip()
                if not placed and ask('그리퍼 열기(물체를 손으로 받을 준비 후)? (y/n): ', ('y', 'n')) == 'y':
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
        return run

    def place_test(preset):
        """VLA 없이 운반 자세(--carry) → 놓기 자세 → 운반 자세. 그리퍼 끝 위치(FK)를 출력해 수거함 치수와 비교"""
        t0 = time.time()
        while node.joint('joint1') is None:
            if time.time() - t0 > a.wait: raise RuntimeError('관절값 없음')
            time.sleep(0.2)
        for c in (node.arm,):
            if not c.wait_for_server(timeout_sec=15): raise RuntimeError('액션 서버 없음(15 s)')
        for name in (a.carry, preset, a.carry):
            q = np.array(ARM_PRESETS[name])
            print(f'  → {name} {q.tolist()}  그리퍼 끝(FK) {np.round(fk(q), 3).tolist()} m')
            input('    엔터 = 이동 (Ctrl+C = 중단) ')
            node.wait(node.send(node.arm, ARM, [q], 4.0 / a.speed), 12 / a.speed)
        print('놓기 자세 시험 끝')

    try:
        if a.place_test:
            place_test(a.place_test)
        elif not a.session:
            trial = a.trial_id or f"v4_{datetime.datetime.now():%m%d_%H%M%S}"
            if os.path.exists(os.path.join(a.out, trial)): raise SystemExit(f'회차 ID 중복: {trial}')
            run_trial(a.task, trial, a.cond)
        else:
            tasks = [f'pick up the {p} {o}' for p in ('standing', 'lying') for o in ('can', 'bottle', 'carton')]
            prefix = a.prefix or (('e_' if a.mode == 'eval_unit' else 'p_') + f'{datetime.datetime.now():%m%d}_')
            summary = []
            print(f'\n[세션] mode={a.mode} send={a.send} 접두어 {prefix}  (끝내기: 명령문 번호에서 q)')
            while True:
                print('\n명령문: ' + '  '.join(f'{i + 1}) {t[12:]}' for i, t in enumerate(tasks)))
                v = input('번호(1~6, q=끝): ').strip().lower()
                if v == 'q': break
                if v not in [str(i) for i in range(1, 7)]: continue
                task = tasks[int(v) - 1]
                nums = [int(d[len(prefix):]) for d in os.listdir(a.out)
                        if d.startswith(prefix) and d[len(prefix):].isdigit()]
                sug = f'{prefix}{(max(nums) + 1 if nums else 1):02d}'
                trial = input(f'회차 ID (엔터 = {sug}, q=취소): ').strip() or sug
                if trial.lower() == 'q':            # 12/9 'q' 폴더가 회차로 생긴 실수 방지
                    print('  취소'); continue
                if os.path.exists(os.path.join(a.out, trial)):
                    print(f'  회차 ID 중복: {trial}'); continue
                cond = input('조건 메모(위치·방향·방해물 등): ').strip()
                r = run_trial(task, trial, cond)
                summary.append((trial, task[12:], r.get('result'), r.get('auto_held'), r.get('cycle_s')))
            print('\n[세션 요약]')
            for row in summary: print('  ', *row)
    finally:
        try: rclpy.shutdown()
        except Exception: pass


if __name__ == '__main__':
    main()
