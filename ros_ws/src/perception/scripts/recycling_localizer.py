#!/usr/bin/env python3
"""recycling_localizer(플로우차트, PC): 손목 D435의 정렬된 깊이 영상에서 바닥 위 물체 검출.

    ros2 run recycling_perception recycling_localizer.py [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/recycling_localizer.py.
기하 처리는 localize.py에서 수행(RANSAC 바닥 추정, 1 cm 높이 절단, 군집화, PCA yaw, 최고 높이).
발행 QoS: RELIABLE, keep last 1, volatile(docs/qos.md).
  /perception/recycling_candidates  geometry_msgs/PoseArray, map 좌표계. 장애물이 아니며 지도 벽·수거함과
                                    떨어진 모든 물체(SCAN, PATROL용). orientation = yaw
  /perception/recycling_pose        geometry_msgs/PoseStamped, base_footprint 좌표계. 위 조건의 최근접 물체
                                    (APPROACH용). position.z = 바닥 위 최고 높이(0.10 m 초과면 서 있음), orientation = yaw
파라미터: depth_topic, info_topic, rate(Hz), gripper_mask(정규화한 손가락 영역 x0 y0 x1 y1 ...),
wall_clearance(지도 점유 셀에서 떨어질 거리, m), bin_zone_x(이 x 넘는 후보 = 수거함 칸 안, 버림, m).
후보에서 빼는 것(12-09 bag): 장애물 상자(localize.is_obstacle), 잘리지 않고 본 상자 자리 BOX_R 안(잘려 작게 보여도),
지도 벽 근처, 수거함 구역, 고정물(낮은 덩어리 바로 위에 LiDAR 점 = 기둥 받침 · 칸막이 끝). 디버그(bag · RViz): /perception/candidates_debug(JSON, 군집마다 크기 · 판정) ·
/perception/candidate_markers(MarkerArray: 초록 = 후보, 빨강 = 뺀 것 + 이유).
"""
import json
import math
import threading

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from tf2_ros import Buffer, TransformListener

from localize import is_obstacle, objects, points_from_depth, transform

RESULT = QoSProfile(depth=1)
# 고정물(12-09 bag 1209_9): 낮은 덩어리(꼭대기 FIXTURE_TOP 미만 = LiDAR 높이 0.138 m 아래)인데 FIXTURE_R 안에 LiDAR 점이
# 있으면 그 위로 키 큰 것(기둥 · 칸막이 끝)이 서 있다는 뜻 -> 받침 · 끝단. 진짜 물체는 LiDAR 점에서 0.35~0.61 m(can · pet ·
# carton), I1 끝 (1.4, 0.4) 덩어리는 0.06 m. 서 있는 PET 처럼 키 큰 물체는 자기 몸이 LiDAR 에 걸리므로 낮은 것만 봄
FIXTURE_TOP, FIXTURE_R = 0.12, 0.10
BOX_R = 0.20  # 단위 m: 잘리지 않고 본 장애물 상자 자리에서 이 안의 후보는 버림(상자가 일부만 보여 작게 나와도)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_quat(yaw):
    p = Pose().orientation
    p.z, p.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Localizer(Node):
    def __init__(self):
        super().__init__('recycling_localizer')
        p = self.declare_parameter
        depth_topic = p('depth_topic', '/camera/wrist/aligned_depth_to_color/image_raw/compressedDepth').value
        info_topic = p('info_topic', '/camera/wrist/aligned_depth_to_color/camera_info').value
        # 그리퍼 손가락 영역(화면 비율 x0 y0 x1 y1 여러 개). 12-08 Isaac: 카메라가 그리퍼와 같은 link5 에 있어 화면 속 그리퍼는
        # 팔 자세와 무관(열림 정도로만 바뀜). observe(= x) · look 자세의 그리퍼는 base_footprint 앞 0.06 m 이하라 몸체 영역(localize BODY, joint1 어느 각이든) 안이고,
        # 마스크 없이도 빈 바닥에서 가짜 후보 0(그리퍼 열림 · 닫힘). 예전 기본값 [0.30, 0.72, 1.0, 1.0] 은 APPROACH 막바지(look, 물체
        # base 앞 0.24 m 정면) 물체의 앞쪽 절반을 가려 위치가 +2 cm 밀림 -> 기본은 가리지 않음(빈 상자). 처진 케이블처럼 ROI 안에
        # 들어오는 로봇 부품이 실물에서 보이면 그것만 가림. 측정 도구 handoff_tools/measure_gripper_mask.py
        self.mask_boxes = list(p('gripper_mask', [0.0, 0.0, 0.0, 0.0]).value)
        self.wall_clearance = p('wall_clearance', 0.06).value
        self.bin_zone_x = p('bin_zone_x', 1.85).value  # map_6: 수거함 입구 x 1.95, 칸막이 끝 1.95~2.05
        self.boxes = []  # map (x, y): 잘리지 않고 본 장애물 상자
        rate = p('rate', 5.0).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.depth = self.info = self.dist = self.map_info = None
        self.create_subscription(CompressedImage, depth_topic, lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.scan = None
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.candidates = self.create_publisher(PoseArray, '/perception/recycling_candidates', RESULT)
        self.nearest = self.create_publisher(PoseStamped, '/perception/recycling_pose', RESULT)
        self.debug_pub = self.create_publisher(String, '/perception/candidates_debug', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/perception/candidate_markers', 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_map(self, msg):
        from scipy.ndimage import distance_transform_edt
        cells = np.asarray(msg.data, np.int16).reshape(msg.info.height, msg.info.width)
        self.dist, self.map_info = distance_transform_edt(cells < 65) * msg.info.resolution, msg.info

    def near_wall(self, x, y):
        if self.dist is None:
            return False
        i = self.map_info
        c, r = int((x - i.origin.position.x) / i.resolution), int((y - i.origin.position.y) / i.resolution)
        inside = 0 <= r < self.dist.shape[0] and 0 <= c < self.dist.shape[1]
        return not inside or self.dist[r, c] < self.wall_clearance

    def scan_points(self):
        """최근 /scan 을 map (N, 2) 로(스캔 시각의 TF, 없으면 최신). 스캔 · TF 가 없으면 빈 배열."""
        s = self.scan
        if s is None:
            return np.zeros((0, 2))
        try:
            t = self.tf.lookup_transform('map', s.header.frame_id, Time.from_msg(s.header.stamp))
        except Exception:
            try:
                t = self.tf.lookup_transform('map', s.header.frame_id, Time())
            except Exception:
                return np.zeros((0, 2))
        r = np.asarray(s.ranges, float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > max(s.range_min, 0.15)) & (r < s.range_max)
        pts = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())]
        q, tr = t.transform.rotation, t.transform.translation
        return transform(pts, quat_matrix(q), [tr.x, tr.y, tr.z])[:, :2]

    def verdict(self, o, mx, my, lidar=None):
        """군집 판정: candidate 또는 뺀 이유(box · box_memory · bin_zone · wall)."""
        if is_obstacle(o):
            if not o['edge'] and all(math.hypot(mx - x, my - y) > 0.10 for x, y in self.boxes):
                self.boxes.append((float(mx), float(my)))  # 잘리지 않은 상자: 자리 기억(나중에 잘려 작게 보여도 버림)
            return 'box'
        if any(math.hypot(mx - x, my - y) < BOX_R for x, y in self.boxes):
            return 'box_memory'
        if mx > self.bin_zone_x:
            return 'bin_zone'
        if lidar is not None and len(lidar) and o['top'] < FIXTURE_TOP and \
                np.min(np.hypot(lidar[:, 0] - mx, lidar[:, 1] - my)) < FIXTURE_R:
            return 'fixture'
        if self.near_wall(mx, my):
            return 'wall'
        return 'candidate'

    def publish_markers(self, debug, stamp):
        """RViz: 이번 프레임 군집(초록 = 후보, 빨강 = 뺀 것) + 판정 글자, 기억한 상자 자리(갈색). 0.5 s 뒤 사라짐."""
        arr = MarkerArray()
        for i, c in enumerate(debug):
            for k, kind in enumerate((Marker.SPHERE, Marker.TEXT_VIEW_FACING)):
                m = Marker(type=kind, id=2 * i + k, ns='localizer_clusters')
                m.header.frame_id, m.header.stamp = 'map', stamp
                m.pose.position.x, m.pose.position.y, m.pose.orientation.w = c['x'], c['y'], 1.0
                m.lifetime.nanosec = 500_000_000
                ok = c['verdict'] == 'candidate'
                if kind == Marker.SPHERE:
                    m.scale.x = m.scale.y = m.scale.z = 0.05
                    m.pose.position.z = c['top']
                    m.color.r, m.color.g, m.color.b = (0.1, 0.9, 0.1) if ok else (0.95, 0.1, 0.1)
                else:
                    m.scale.z, m.pose.position.z = 0.04, c['top'] + 0.08
                    m.text = f"{c['verdict']} h{c['top'] * 100:.0f} L{c['size'] * 100:.0f}{' edge' if c['edge'] else ''}"
                    m.color.r = m.color.g = m.color.b = 1.0
                m.color.a = 1.0
                arr.markers.append(m)
        for i, (x, y) in enumerate(self.boxes):
            m = Marker(type=Marker.CUBE, id=i, ns='localizer_boxes')
            m.header.frame_id, m.header.stamp = 'map', stamp
            m.pose.position.x, m.pose.position.y, m.pose.position.z, m.pose.orientation.w = x, y, 0.1, 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.2, 0.2, 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = 0.55, 0.35, 0.15, 0.6
            arr.markers.append(m)
        self.markers_pub.publish(arr)

    def mask(self, h, w):
        m = np.zeros((h, w), bool)
        b = self.mask_boxes
        for x0, y0, x1, y1 in zip(b[0::4], b[1::4], b[2::4], b[3::4]):
            m[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)] = True
        return m

    def tick(self):
        depth, info = self.depth, self.info
        if depth is None or info is None:
            return
        # compressedDepth(Wi-Fi): 12 바이트 헤더(형식 · 양자화 파라미터) 뒤에 16UC1 PNG(mm), 무손실
        if not depth.format.startswith('16UC1') or 'compressedDepth png' not in depth.format:
            self.get_logger().warning(f'depth format {depth.format!r} not handled', throttle_duration_sec=10.0)
            return
        img = cv2.imdecode(np.frombuffer(bytes(depth.data)[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None:
            return
        d = img / 1000.0
        stamp = Time.from_msg(depth.header.stamp)
        try:
            cam = self.tf.lookup_transform('base_footprint', depth.header.frame_id, stamp)
            base = self.tf.lookup_transform('map', 'base_footprint', stamp)
        except Exception:
            try:  # 영상 시각의 TF가 아직 버퍼에 없으면 최신 TF 사용
                cam = self.tf.lookup_transform('base_footprint', depth.header.frame_id, Time())
                base = self.tf.lookup_transform('map', 'base_footprint', Time())
            except Exception:
                return
        pts, edge = points_from_depth(d, info.k, mask=self.mask(*d.shape), edges=True)
        t = cam.transform
        found = objects(transform(pts, quat_matrix(t.rotation), [t.translation.x, t.translation.y, t.translation.z]), edge)
        b = base.transform
        rb, tb = quat_matrix(b.rotation), np.array([b.translation.x, b.translation.y, b.translation.z])
        base_yaw = math.atan2(rb[1, 0], rb[0, 0])
        arr = PoseArray()
        arr.header.frame_id, arr.header.stamp = 'map', depth.header.stamp
        keep, debug = [], []
        lidar = self.scan_points() if found else None
        for o in found:
            mx, my, _ = rb @ [o['x'], o['y'], 0.0] + tb
            verdict = self.verdict(o, mx, my, lidar)
            debug.append(dict(x=round(float(mx), 3), y=round(float(my), 3), bx=round(o['x'], 3), by=round(o['y'], 3),
                              top=round(o['top'], 3), size=round(o['size'], 3), width=round(o['width'], 3),
                              points=o['points'], edge=o['edge'], verdict=verdict))
            if verdict != 'candidate':
                continue
            pose = Pose()
            # z = 꼭대기 높이, 화면 끝에 잘린 덩어리는 0(모름): 잘리면 높이가 엉망(12-09: 위가 잘린 상자 8~21 cm, 캔 5.8~13.4 cm,
            # 다 보일 때는 캔 13.2~13.5 · 종이팩 3.7~4.1). FSM 은 0 이 아닌 값 중 최댓값으로 box / carton 을 가름
            pose.position.x, pose.position.y, pose.position.z = float(mx), float(my), 0.0 if o['edge'] else o['top']
            pose.orientation = yaw_quat(o['yaw'] + base_yaw)
            arr.poses.append(pose)
            keep.append(o)
        self.candidates.publish(arr)
        self.debug_pub.publish(String(data=json.dumps(dict(stamp=stamp.nanoseconds * 1e-9, clusters=debug,
                                                           boxes=[[round(x, 3), round(y, 3)] for x, y in self.boxes]))))
        self.publish_markers(debug, depth.header.stamp)
        if keep:
            o = min(keep, key=lambda o: math.hypot(o['x'], o['y']))
            msg = PoseStamped()
            msg.header.frame_id, msg.header.stamp = 'base_footprint', depth.header.stamp
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = o['x'], o['y'], o['top']
            msg.pose.orientation = yaw_quat(o['yaw'])
            self.nearest.publish(msg)


def main():
    rclpy.init()
    node = Localizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
