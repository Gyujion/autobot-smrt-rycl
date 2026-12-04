#!/usr/bin/env python3
"""Talk to the robot in English: orders to /mission/command, answers to /mission/answer; prints the FSM's reply.

    ros2 run waffle_mission chat.py "pick up the cans"     # one order
    ros2 run waffle_mission chat.py                        # a prompt: one line at a time, Ctrl+D or Ctrl+C ends

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/chat.py. Orders: "clean all", "pick up the cans and the
bottles", "stop", ... (command.py); the FSM starts on one in INIT and stops on "stop" in any state.
While the FSM asks (CONFIRM: /mission/ask, latched, "pick up the can? ..."), a line is the answer: "yes", "no",
"bottles first" (command.parse_answer); "stop" is always an order.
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
            client = answers if question[0] and text.lower() != 'stop' else orders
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
