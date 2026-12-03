#!/usr/bin/env python3
"""Measure distances on the map: click two points with rviz Publish Point, get the distance between them.

    python3 measure_points.py [--use-sim-time]

Goes to autobot-smrt-rycl: ros_ws/src/navigation/scripts/measure_points.py. Listens to /clicked_point; every second
click closes a pair and prints its length in cm, for the "map vs tape" table (docs/nav_metrics.md). Click the same
two marks you measured with the tape (pillar centres, wall corners). Ctrl+C prints all pairs again.
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


class MeasurePoints(Node):
    def __init__(self):
        super().__init__('measure_points')
        self.first, self.pairs = None, []
        self.create_subscription(PointStamped, 'clicked_point', self.on_point, 10)
        self.get_logger().info('rviz Publish Point: click two points per distance')

    def on_point(self, msg):
        p = (msg.point.x, msg.point.y)
        if self.first is None:
            self.first = p
            self.get_logger().info(f'point 1: ({p[0]:.3f}, {p[1]:.3f}) m, click point 2')
            return
        cm = 100 * math.dist(self.first, p)
        self.pairs.append(cm)
        self.get_logger().info(f'#{len(self.pairs)}: ({self.first[0]:.3f}, {self.first[1]:.3f}) -> '
                               f'({p[0]:.3f}, {p[1]:.3f}) = {cm:.1f} cm')
        self.first = None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--use-sim-time', action='store_true')
    args = ap.parse_args()
    rclpy.init()
    node = MeasurePoints()
    if args.use_sim_time:
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    for i, cm in enumerate(node.pairs, 1):
        print(f'#{i}: {cm:.1f} cm')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
