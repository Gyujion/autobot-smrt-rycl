#!/usr/bin/env python3
"""팔 '주차' 스크립트 — bringup을 끄기 전에 팔을 안전한 자세로 천천히 내려놓는다.
(bringup 종료 시 토크가 꺼지면서 팔이 떨어지는 것을 막기 위함)

로봇(라즈베리파이, ROS 2 Lyrical, bringup 실행 중)에서 사용:
  1) 주차 자세 저장: teleop으로 팔을 접어서 바닥/몸체에 거의 닿게 만든 뒤
       python3 ~/park.py --save
     → ~/park_pose.yaml 생성 (한 번만)
  2) 주차 실행:
       python3 ~/park.py            # 기본 4초에 걸쳐 이동
       python3 ~/park.py --sec 6    # 더 천천히
의존성: rclpy, sensor_msgs, control_msgs, trajectory_msgs, PyYAML (ROS 2 기본 설치에 포함)
"""
import argparse, re, sys, time
from pathlib import Path

import rclpy, yaml
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

POSE_FILE = Path.home() / "park_pose.yaml"
ACTION = "/arm_controller/follow_joint_trajectory"
MAX_JUMP_RAD = 2.5  # 현재 자세와 목표 차이가 이보다 크면 거부(오설정 방지)
# 12/1 로봇 URDF와 develop(f48b5ca) URDF·joint_limits.yaml의 교집합 [rad], 여유 0.03 rad 안쪽으로 잘라서 보냄
LIMITS = {"joint1": (-2.8274, 2.8274), "joint2": (-1.7907, 1.5708),
          "joint3": (-1.0800, 1.3823), "joint4": (-1.5000, 2.0420)}
MARGIN = 0.03


def wait_joint_state(node, timeout=5.0):
    msg = {}
    node.create_subscription(JointState, "/joint_states", lambda m: msg.setdefault("m", m), 10)
    t0 = time.time()
    while "m" not in msg and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    return msg.get("m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--save", action="store_true", help="현재 팔 자세를 주차 자세로 저장")
    ap.add_argument("--sec", type=float, default=4.0, help="이동 시간(초)")
    ap.add_argument("--joints", default=r"^joint[1-4]$", help="팔 관절 이름 정규식")
    ap.add_argument("--file", default=str(Path.home() / "park_pose.yaml"),
                    help="주차 자세 파일 (develop 스택: ~/park_pose_dev.yaml = SRDF stow)")
    a = ap.parse_args()
    POSE_FILE = Path(a.file).expanduser()

    rclpy.init()
    node = Node("park_arm")
    js = wait_joint_state(node)
    if js is None:
        print("[park] /joint_states 수신 실패 — bringup이 켜져 있는지, ROS_DOMAIN_ID가 같은지 확인"); return 2
    cur = {n: p for n, p in zip(js.name, js.position) if re.match(a.joints, n)}
    if not cur:
        print(f"[park] 정규식 {a.joints}에 맞는 관절 없음. 실제 이름: {list(js.name)} → --joints로 지정"); return 2

    if a.save:
        names = sorted(cur)
        POSE_FILE.write_text(yaml.safe_dump({"joints": names, "positions": [float(cur[n]) for n in names]}))
        print(f"[park] 저장: {POSE_FILE}\n{POSE_FILE.read_text()}"); return 0

    if not POSE_FILE.exists():
        print(f"[park] {POSE_FILE} 없음 — 먼저 --save로 주차 자세를 저장하세요"); return 2
    pose = yaml.safe_load(POSE_FILE.read_text())
    names, target = pose["joints"], list(pose["positions"])
    for i, n in enumerate(names):  # 한계 밖 목표는 컨트롤러가 거부할 수 있어 한계 안쪽으로 보정
        if n in LIMITS:
            lo, hi = LIMITS[n]
            t = min(max(target[i], lo + MARGIN), hi - MARGIN)
            if abs(t - target[i]) > 1e-6:
                print(f"[park] {n}: {target[i]:.4f} → {t:.4f} (URDF 한계 안쪽으로 보정)")
            target[i] = t
    missing = [n for n in names if n not in cur]
    if missing:
        print(f"[park] 저장된 관절 {missing}가 현재 /joint_states에 없음"); return 2
    jump = max(abs(cur[n] - t) for n, t in zip(names, target))
    if jump > MAX_JUMP_RAD:
        print(f"[park] 거부: 이동량 {jump:.2f} rad > {MAX_JUMP_RAD} (주차 자세를 다시 저장하세요)"); return 3

    client = ActionClient(node, FollowJointTrajectory, ACTION)
    if not client.wait_for_server(timeout_sec=5.0):
        print(f"[park] {ACTION} 액션 서버 없음"); return 2
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = names
    pt = JointTrajectoryPoint()
    pt.positions = [float(x) for x in target]
    pt.velocities = [0.0] * len(names)
    pt.time_from_start = Duration(sec=int(a.sec), nanosec=int((a.sec % 1) * 1e9))
    goal.trajectory.points = [pt]

    print(f"[park] 주차 시작 ({a.sec:.1f}초): {dict(zip(names, [round(x, 3) for x in target]))}")
    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print("[park] 목표 거부됨"); return 4
    res = gh.get_result_async()
    rclpy.spin_until_future_complete(node, res, timeout_sec=a.sec + 5.0)
    if res.result() is None:
        print("[park] 시간 초과"); return 5
    code = res.result().result.error_code
    print("[park] 완료" if code == 0 else f"[park] 실패 error_code={code}")
    node.destroy_node(); rclpy.shutdown()
    return 0 if code == 0 else 6


if __name__ == "__main__":
    sys.exit(main())
