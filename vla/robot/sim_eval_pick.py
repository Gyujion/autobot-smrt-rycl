#!/usr/bin/env python3
"""sim_eval_pick.py : 미션 FSM과 같은 방식으로 vla_node의 /manipulation/pick을 1회 부르고 시뮬 정답으로 판정.

흐름(feat/integration mission_fsm PICK과 같음): 그리퍼 열기 → 팔 SRDF ready → Pick(category) 목표 → 결과 → 2초 유지 → 판정
판정: 시뮬 정답(/sim/carton_pose)이 처음보다 최고 50 mm 이상, 끝에도 30 mm 이상 떠 있으면 success(기준 v1과 같음).
vla_node 자체 판정(그리퍼가 물체에 걸려 멈춤)도 node_success로 같이 남긴다.
기록: <out>/runs.jsonl 에 1줄. sim_eval.py --fsm 이 배치마다 부른다. ROS 2 Lyrical + ros_ws/install source한 시스템 python3.
"""
import argparse, datetime, json, os, threading, time
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from recycling_interfaces.action import Pick
from trajectory_msgs.msg import JointTrajectoryPoint
import sim_teacher as T

GRIP_OPEN = 0.0225  # mission_fsm GRIPPER_OPEN


class Runner(Node):
    def __init__(self):
        super().__init__('sim_eval_pick', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.carton, self.zmax, self.steps = None, -np.inf, 0
        self.create_subscription(PoseStamped, '/sim/carton_pose', self.cb_carton, 1)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.pick = ActionClient(self, Pick, '/manipulation/pick')

    def cb_carton(self, m):
        self.carton = m.pose.position.z; self.zmax = max(self.zmax, self.carton)

    def wait(self, future, timeout):
        end = time.time() + timeout
        while not future.done():
            if time.time() > end: raise RuntimeError('시간 초과')
            time.sleep(0.02)
        return future.result()

    def go(self, client, names, q, sec):
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
        g.trajectory.points = [JointTrajectoryPoint(positions=[float(v) for v in q],
                                                    time_from_start=Duration(sec=int(sec), nanosec=int(sec % 1 * 1e9)))]
        gh = self.wait(client.send_goal_async(g), 10)
        if not gh.accepted: raise RuntimeError('궤적 거부됨')
        self.wait(gh.get_result_async(), sec + 10)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--category', default='carton')
    ap.add_argument('--out', required=True)
    ap.add_argument('--info', default='{}', help='배치 정보 JSON(기록에 그대로 넣음)')
    a = ap.parse_args()
    rclpy.init(); node = Runner()
    ex = MultiThreadedExecutor(); ex.add_node(node); threading.Thread(target=ex.spin, daemon=True).start()
    run = dict(time=datetime.datetime.now().isoformat(timespec='seconds'), category=a.category, info=json.loads(a.info))
    try:
        t0 = time.time()
        while node.carton is None:
            if time.time() - t0 > 30: raise RuntimeError('/sim/carton_pose 없음')
            time.sleep(0.1)
        for c in (node.arm, node.grip, node.pick):
            if not c.wait_for_server(timeout_sec=300): raise RuntimeError('action server 없음(vla_node 로드 실패?)')
        node.go(node.grip, ['gripper_left_joint'], [GRIP_OPEN], 1.5)
        node.go(node.arm, T.ARM, T.READY, 2.0)
        time.sleep(0.5)
        z0 = node.carton; node.zmax = z0
        t1 = time.time()
        gh = node.wait(node.pick.send_goal_async(Pick.Goal(category=a.category)), 10)
        if not gh.accepted: raise RuntimeError('Pick 거부됨')
        res = node.wait(gh.get_result_async(), 120).result
        run.update(node_success=res.success, node_message=res.message, pick_s=round(time.time() - t1, 1))
        time.sleep(2.0)  # 유지
        run['lift_max_mm'] = round((node.zmax - z0) * 1000, 1); run['lift_end_mm'] = round((node.carton - z0) * 1000, 1)
        run['result'] = 'success' if run['lift_max_mm'] >= 50 and run['lift_end_mm'] >= 30 else 'fail'
    except Exception as e:
        run['result'] = 'aborted'; run['reason'] = str(e)
    finally:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, 'runs.jsonl'), 'a') as f:
            f.write(json.dumps(run, ensure_ascii=False) + '\n')
        print(f"[eval] {run['result']} lift_max {run.get('lift_max_mm')} mm node {run.get('node_message')} {run.get('reason', '')}",
              flush=True)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
