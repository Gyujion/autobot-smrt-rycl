#!/usr/bin/env python3
"""영어로 로봇에 명령: /mission/command로 명령, /mission/answer로 응답을 보내고 FSM의 답을 출력.

    ros2 run waffle_mission chat.py "pick up the cans"     # 명령 한 번 전송
    ros2 run waffle_mission chat.py                        # 한 줄씩 입력, Ctrl+D 또는 Ctrl+C로 종료

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/chat.py.
명령 예: "clean all", "pick up the cans and the bottles" 등(command.py).
FSM은 INIT에서 시작 명령을 받으면 실행한다. 도중 정지 명령은 없다(mission 터미널 Ctrl+C).
질문 중에는(CONFIRM: /mission/ask에 보존되는 "pick up the can? ...") 입력한 줄을 응답으로 처리한다.
응답 예: "yes", "no", "bottles first"(= no, command.parse_answer).
"""
import sys
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from recycling_interfaces.srv import Command
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    rclpy.init()
    node = rclpy.create_node('chat')
    orders = node.create_client(Command, '/mission/command')
    answers = node.create_client(Command, '/mission/answer')
    question = ['']

    def on_ask(msg):
        question[0] = msg.data
        if msg.data:
            print(f'\nrobot> {msg.data}\nanswer> ', end='', flush=True)

    node.create_subscription(String, '/mission/ask', on_ask, LATCHED)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    if not orders.wait_for_service(timeout_sec=5.0):
        print('no /mission/command: is mission_fsm.py running (same ROS_DOMAIN_ID)?', file=sys.stderr)
        sys.exit(1)
    lines = sys.argv[1:] and [' '.join(a for a in sys.argv[1:] if not a.startswith('--'))]
    try:
        while True:
            text = lines.pop() if lines else (None if len(sys.argv) > 1 else input('order> ').strip())
            if text is None:
                break
            if not text:
                continue
            client = answers if question[0] else orders
            done = threading.Event()
            future = client.call_async(Command.Request(text=text))
            future.add_done_callback(lambda _: done.set())
            done.wait(15.0)
            reply = future.result() if future.done() else None
            print(('OK   ' if reply.accepted else 'NO   ') + reply.reply if reply else 'no reply in 15 s', flush=True)
    except (EOFError, KeyboardInterrupt):
        print()
    finally:
        executor.shutdown()
        spin.join(2.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
