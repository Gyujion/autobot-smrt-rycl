#!/usr/bin/env python3
"""자가 검증: dashboard.py가 보존된 /mission/state·/mission/fault를 받아 화면과 위치 추정 지표를 표시하는지 확인.
2 × 2 m 가상 방에서 (1.0, 1.0)의 스캔과 같은 위치의 TF는 약 100% 일치해야 한다.
같은 스캔에 TF만 10 cm 어긋나게 하면 일치율이 낮아져야 한다.
오도메트리 오차는 주행 거리와 map->odom 보정량으로 확인한다.

    source ros_ws/install/setup.bash && ROS_DOMAIN_ID=77 python3 ros_ws/src/mission/scripts/check_dashboard.py
"""
import threading
import time

import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

from dashboard import FAULTS, LATCHED, Dashboard


def room(res=0.02):
    """원점 (0, 0)에 놓인 2 × 2 m 방을 OccupancyGrid로 표현. 벽 두께는 2 cm."""
    n = int(2.0 / res)
    g = np.zeros((n, n), np.int8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution, msg.info.width, msg.info.height = res, n, n
    msg.data = g.flatten().tolist()
    return msg


def scan_from(x, y, frame='base_scan'):
    """(x, y)에서 yaw 0으로 바라본 방의 LaserScan."""
    msg = LaserScan()
    msg.header.frame_id = frame
    msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max = 0.0, 2 * math.pi / 360, 0.12, 3.0
    r = []
    for i in range(360):
        a = i * msg.angle_increment
        c, s = math.cos(a), math.sin(a)
        hits = [t for t in ((0.01 - x) / c if c < -1e-9 else math.inf, (1.99 - x) / c if c > 1e-9 else math.inf,
                            (0.01 - y) / s if s < -1e-9 else math.inf, (1.99 - y) / s if s > 1e-9 else math.inf)]
        r.append(min(hits))
    msg.ranges = r
    return msg


def tf(parent, child, x, y):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y = float(x), float(y)
    t.transform.rotation.w = 1.0
    return t


def main():
    rclpy.init()
    pub = rclpy.create_node('check_dashboard_pub')
    state = pub.create_publisher(String, '/mission/state', LATCHED)
    fault = pub.create_publisher(String, '/mission/fault', FAULTS)
    state.publish(String(data='INIT'))  # 대시보드 생성 전에 발행: 보존된 메시지가 나중에도 전달되어야 함
    dash = Dashboard()
    executor = MultiThreadedExecutor()
    executor.add_node(pub)
    executor.add_node(dash)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    time.sleep(1.0)
    for st in ('PATROL', 'SCAN', 'GOTO_OBJECT', 'INSPECT', 'REINSPECT', 'INSPECT', 'APPROACH'):
        state.publish(String(data=st))
        time.sleep(0.05)
    fault.publish(String(data='BIN: test fault'))
    time.sleep(0.5)

    screen = '\n'.join(dash.render(100, 40))
    print(screen)
    assert [st for _, st in dash.transitions][0] == 'INIT', dash.transitions  # 보존된 메시지
    assert '현재  접근  APPROACH' in screen
    assert ' APPROACH ' in screen and '✓PATROL' in screen and '✓INSPECT↻' in screen and '✓INIT' in screen
    assert 'BIN: test fault' in screen and '오류 1' in screen
    assert '진행중' in screen and 'Nav2  목표 없음' in screen

    # 위치 추정: 지도 + 스캔 + map->base_scan TF
    maps = pub.create_publisher(OccupancyGrid, '/map', LATCHED)
    scans = pub.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    static = StaticTransformBroadcaster(pub)
    maps.publish(room())
    static.sendTransform(tf('map', 'base_scan', 1.0, 1.0))
    for _ in range(4):
        scans.publish(scan_from(1.0, 1.0))
        time.sleep(0.3)
    time.sleep(0.6)
    good = dash.match
    static.sendTransform(tf('map', 'base_scan', 1.1, 1.0))  # 스캔을 측정한 위치에서 TF를 10 cm 어긋나게 설정
    time.sleep(0.3)
    for _ in range(4):
        scans.publish(scan_from(1.0, 1.0))
        time.sleep(0.3)
    time.sleep(0.6)
    off = dash.match
    assert good and good[0] > 95 and good[1] < 0.02, good
    assert off and off[0] < 70 and off[1] > 0.02, off
    # 오도메트리 오차: 2 m 주행 중 AMCL이 map->odom을 조금씩 총 6 cm 보정(0.5 m 재초기화 한 번은 제외)
    for i in range(21):
        o = Odometry()
        o.pose.pose.position.x = 0.1 * i
        dash.on_odom(o)
    for x in (0.0, 0.02, 0.04, 0.06, 0.56):
        dash.track_map_odom(x, 0.0)
    screen = '\n'.join(dash.render(120, 40))
    print(screen)
    assert abs(dash.odom_m - 2.0) < 1e-6 and abs(dash.correction_m - 0.06) < 1e-6, (dash.odom_m, dash.correction_m)
    assert '스캔-지도 일치' in screen and '오차 3.0 %' in screen, screen
    print(f'check_dashboard: OK (match {good[0]:.0f} % on the spot, {off[0]:.0f} % 10 cm off; odometry error 3.0 %)')
    executor.shutdown()  # 이후 join: Python 종료 시 spin 스레드가 실행 중이면 프로세스가 비정상 종료됨(rclpy, 종료 코드 -6)
    spin.join()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
