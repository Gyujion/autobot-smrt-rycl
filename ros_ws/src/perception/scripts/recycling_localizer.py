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
역할(12-09 사용자): "바닥 위 어디에 뭔가 있다"만. 무엇인지 · 진짜 물체인지는 VLM(INSPECT, LoRA)이 정함.
높이 · 크기로 거르지 않음(잘린 덩어리는 높이 · 크기가 엉망이라 상자 판정이 PET · 종이팩을 버리거나 상자를 남겼음).
위치로만 빼는 것: 지도 벽 근처(wall_clearance), 수거함 칸 안(bin_zone_x).
디버그(bag · RViz): /perception/candidates_debug(JSON, 군집마다 크기 · 판정) · /perception/candidate_markers
(MarkerArray: 초록 = 후보, 빨강 = 뺀 것 + 이유).
12-10 깊이 가드: /perception/depth_obstacles(PointCloud2, base_footprint) = 같은 깊이 프레임에서 로봇 바로 앞(GUARD_BOX)
바닥 위 점. Nav2 collision_monitor 의 두 번째 입력(LiDAR 는 시뮬에서 0.4 m 안, 실물에서도 12.8 cm 아래 낮은 물체를 못 봄).
/mission/state 가 GUARD_STATES 일 때만 점을 내고, 그 밖(APPROACH · PICK: 목표에 일부러 다가감, NAV_TO_BIN · DOCK: 팔이 carry
라 앞을 안 봄 · 수거함 벽에 붙음, SCAN: 팔이 옆을 봄)에는 빈 구름을 냄(collision_monitor 쪽 source_timeout 0: 마지막 구름이 남음).
12-10 바닥: /perception/depth_floor(PointCloud2, base_footprint) = 같은 상자 안 바닥 점(|z| < FLOOR_Z). Nav2 지역 costmap 의
depth_layer 가 depth_obstacles 로 표시하고 이 점까지의 광선으로 지움(장애물 레이어 표시는 시간으로 안 사라짐: 바닥이 다시 보이면
지워짐). GUARD_STATES 밖이면 상자 전체 격자를 바닥으로 내서 남은 표시를 지움(집은 물체 · 수거함 앞에서 MPPI 가 막히지 않게).
"""
import json
import math
import threading

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import Buffer, TransformListener

from localize import objects, points_from_depth, transform

RESULT = QoSProfile(depth=1)
# 깊이 가드: base_footprint 기준 x(앞) · y(옆) · z(바닥 위) 범위(m). x 0.10 부터 = 그리퍼 손가락(앞 0.06 m 이하) 제외,
# 0.55 까지 = 0.1 m/s 로 1 s(collision_monitor time_before_collision) 넘게 여유. z 0.04 부터 = 바닥 기울기 · 잡음(1~2 cm) 위
GUARD_BOX = ((0.10, 0.55), (-0.22, 0.22), (0.04, 0.40))
GUARD_STATES = ('PATROL', 'GOTO_OBJECT', 'RETURN_HOME')
FLOOR_Z, FLOOR_EVERY, FLOOR_GRID = 0.02, 4, 0.03  # 바닥 점 높이 한계(m) · 바닥 점 솎기 · GUARD_STATES 밖에서 내는 격자 간격(m)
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
        # 12-10 Isaac: 0.06 은 위쪽 벽 · I2 끝(벽에서 0.06~0.10 m)을 후보로 올려 순찰이 멈추고 코너로 헛걸음 -> 0.12
        self.wall_clearance = p('wall_clearance', 0.12).value
        self.bin_zone_x = p('bin_zone_x', 1.85).value  # map_6: 수거함 입구 x 1.95, 칸막이 끝 1.95~2.05
        rate = p('rate', 5.0).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.depth = self.info = self.dist = self.map_info = None
        self.create_subscription(CompressedImage, depth_topic, lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.candidates = self.create_publisher(PoseArray, '/perception/recycling_candidates', RESULT)
        self.nearest = self.create_publisher(PoseStamped, '/perception/recycling_pose', RESULT)
        self.debug_pub = self.create_publisher(String, '/perception/candidates_debug', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/perception/candidate_markers', 10)
        self.guard_pub = self.create_publisher(PointCloud2, '/perception/depth_obstacles', 10)
        self.floor_pub = self.create_publisher(PointCloud2, '/perception/depth_floor', 10)
        (x0, x1), (y0, y1), _ = GUARD_BOX
        self.box_floor = [(float(x), float(y), 0.0) for x in np.arange(x0, x1, FLOOR_GRID) for y in np.arange(y0, y1, FLOOR_GRID)]
        self.state = ''
        self.create_subscription(String, '/mission/state', lambda m: setattr(self, 'state', m.data), LATCHED)
        self.create_timer(1.0 / rate, self.tick)

    def publish_guard(self, p_base, stamp):
        """로봇 바로 앞 바닥 위 점(GUARD_STATES 에서만, 아니면 빈 구름)과 같은 상자 안 바닥 점(GUARD_STATES 밖이면 상자 격자).
        p_base None = 이번에 깊이 없음."""
        header = Header(frame_id='base_footprint', stamp=stamp)
        pts, floor = [], self.box_floor
        if self.state in GUARD_STATES:
            floor = []
            if p_base is not None:
                (x0, x1), (y0, y1), (z0, z1) = GUARD_BOX
                x, y, z = p_base.T
                inside = (x > x0) & (x < x1) & (y > y0) & (y < y1)
                pts = p_base[inside & (z > z0) & (z < z1)]
                floor = p_base[inside & (np.abs(z) < FLOOR_Z)][::FLOOR_EVERY]
        self.guard_pub.publish(create_cloud_xyz32(header, [tuple(map(float, q)) for q in pts]))
        self.floor_pub.publish(create_cloud_xyz32(header, [tuple(map(float, q)) for q in floor]))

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

    def verdict(self, o, mx, my):
        """군집 판정(위치로만): candidate, 수거함 칸 안(bin_zone), 지도 벽 근처(wall)."""
        if mx > self.bin_zone_x:
            return 'bin_zone'
        if self.near_wall(mx, my):
            return 'wall'
        return 'candidate'

    def publish_markers(self, debug, stamp):
        """RViz: 이번 프레임 군집(초록 = 후보, 빨강 = 뺀 것) + 판정 글자. 0.5 s 뒤 사라짐."""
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
        self.markers_pub.publish(arr)

    def mask(self, h, w):
        m = np.zeros((h, w), bool)
        b = self.mask_boxes
        for x0, y0, x1, y1 in zip(b[0::4], b[1::4], b[2::4], b[3::4]):
            m[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)] = True
        return m

    def tick(self):
        depth, info = self.depth, self.info
        if self.state not in GUARD_STATES:  # 가드 꺼짐: 깊이가 없어도 빈 구름(남아 있던 점 지움)
            self.publish_guard(None, self.get_clock().now().to_msg())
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
        p_base = transform(pts, quat_matrix(t.rotation), [t.translation.x, t.translation.y, t.translation.z])
        if self.state in GUARD_STATES:
            self.publish_guard(p_base, depth.header.stamp)
        found = objects(p_base, edge)
        b = base.transform
        rb, tb = quat_matrix(b.rotation), np.array([b.translation.x, b.translation.y, b.translation.z])
        base_yaw = math.atan2(rb[1, 0], rb[0, 0])
        arr = PoseArray()
        arr.header.frame_id, arr.header.stamp = 'map', depth.header.stamp
        keep, debug = [], []
        for o in found:
            mx, my, _ = rb @ [o['x'], o['y'], 0.0] + tb
            verdict = self.verdict(o, mx, my)
            debug.append(dict(x=round(float(mx), 3), y=round(float(my), 3), bx=round(o['x'], 3), by=round(o['y'], 3),
                              top=round(o['top'], 3), size=round(o['size'], 3), width=round(o['width'], 3),
                              points=o['points'], edge=o['edge'], verdict=verdict))
            if verdict != 'candidate':
                continue
            pose = Pose()
            # z = 꼭대기 높이, 화면 끝에 잘린 덩어리는 0(모름): 잘리면 높이가 엉망(12-09: 위가 잘린 상자 8~21 cm, 캔 5.8~13.4 cm,
            # 다 보일 때는 캔 13.2~13.5 · 종이팩 3.7~4.1). 높이는 누움 · 서 있음(VLA 지시문, 접근 방향)에만 씀
            pose.position.x, pose.position.y, pose.position.z = float(mx), float(my), 0.0 if o['edge'] else o['top']
            pose.orientation = yaw_quat(o['yaw'] + base_yaw)
            arr.poses.append(pose)
            keep.append(o)
        self.candidates.publish(arr)
        self.debug_pub.publish(String(data=json.dumps(dict(stamp=stamp.nanoseconds * 1e-9, clusters=debug))))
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
