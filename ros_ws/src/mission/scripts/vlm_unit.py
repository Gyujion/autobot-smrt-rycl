#!/usr/bin/env python3
"""VLM 대상 판단 단위 시험(발제 ④, 평가표 3): 로봇은 제자리, 팔은 INSPECT 자세(observe), 손목 카메라 앞 (x, y)(base_footprint)
에 장면을 두고 지시 + 지금 영상으로 VLM 추론 -> 미션 FSM judge 와 같은 규칙으로 선택 / 보류 / 건너뜀 / 없음, 후속 동작(APPROACH)
실행 · 차단을 /vlm_unit/result(JSON) 와 표준출력에 남김. '모름'이면 FSM 처럼 한 번 더 봄(REINSPECT, 여기서는 제자리 새 영상).

    ros2 run waffle_mission vlm_unit.py --id N1 --type normal --order "pick up the can" [--x 0.50 --y 0.0]

Pi bringup 과 vlm_node(목록 모드)가 떠 있어야 함. bag 에 /perception/inspect_image · /perception/inspect_result · /vlm_unit/result.
"""
import argparse
import json
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from recycling_interfaces.srv import Inspect
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from command import parse
from mission_fsm import CATEGORIES, HOLD

OBSERVE = [0.0, -0.446, -1.072, 1.985]  # SRDF observe(INSPECT 자세)


def decide(reply, targets):
    """mission_fsm.judge 와 같은 순서. -> (판단, 후속 동작, REINSPECT 할지)."""
    if reply is None:
        return '보류(답 없음)', '차단', False
    if not reply.present:
        return '없음(nothing)', '차단', False
    if reply.category == 'box' and reply.confidence >= HOLD:
        return '장애물(box)', '차단', False
    if reply.confidence < HOLD or reply.category not in CATEGORIES:
        return '보류(모름)', '차단', True
    if reply.category not in targets:
        return f'건너뜀({reply.category}, 지시 대상 아님)', '차단', False
    return f'선택({reply.category})', '실행(APPROACH)', False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', required=True)
    ap.add_argument('--type', required=True, choices=['normal', 'ambiguous', 'absent'])
    ap.add_argument('--order', required=True)
    ap.add_argument('--x', type=float, default=0.50)
    ap.add_argument('--y', type=float, default=0.0)
    a = ap.parse_args()
    intent, targets = parse(a.order)
    if intent != 'start':
        raise SystemExit(f'not an order: {a.order}')
    rclpy.init()
    node = rclpy.create_node('vlm_unit')
    pub = node.create_publisher(String, '/vlm_unit/result', QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    arm = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
    cli = node.create_client(Inspect, '/perception/inspect')
    if not cli.wait_for_service(timeout_sec=10.0):
        raise SystemExit('no /perception/inspect (vlm_node)')
    time.sleep(0.5)
    arm.publish(JointTrajectory(joint_names=['joint1', 'joint2', 'joint3', 'joint4'], points=[JointTrajectoryPoint(
        positions=OBSERVE, time_from_start=Duration(sec=2))]))
    time.sleep(3.0)
    target = PoseStamped()
    target.header.frame_id = 'base_footprint'
    target.pose.position.x, target.pose.position.y = a.x, a.y
    target.pose.orientation.w = 1.0
    answers = []
    for _ in range(2):
        future = cli.call_async(Inspect.Request(target=target))
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        reply = future.result()
        verdict, follow, again = decide(reply, targets)
        answers.append(dict(detail=reply.detail if reply else 'no answer', category=reply.category if reply else '',
                            verdict=verdict, follow=follow))
        if not again or len(answers) == 2:
            break
        time.sleep(1.5)  # REINSPECT: 새 영상으로 한 번 더
    rec = dict(id=a.id, type=a.type, order=a.order, targets=list(targets), target_base=[a.x, a.y],
               first=answers[0], final=answers[-1], reinspect=len(answers) == 2, stamp=time.time())
    pub.publish(String(data=json.dumps(rec, ensure_ascii=False)))
    print(json.dumps(rec, ensure_ascii=False, indent=1))
    time.sleep(1.0)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
