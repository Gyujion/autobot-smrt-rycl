#!/usr/bin/env python3
"""recycling_localizer(플로우차트, PC): 손목 D435의 정렬된 깊이 영상에서 바닥 위 물체 검출.

    ros2 run recycling_perception recycling_localizer.py [--ros-args -p use_sim_time:=true]

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/recycling_localizer.py.
기하 처리는 localize.py에서 수행(RANSAC 바닥 추정, 1 cm 높이 절단, 군집화, PCA yaw, 최고 높이).
발행 QoS: RELIABLE, keep last 1, volatile(docs/qos.md).
  /perception/recycling_candidates  geometry_msgs/PoseArray, map 좌표계. 지도 벽 · 수거함 · 로봇 몸체가 아닌 모든 물체
                                    (SCAN, PATROL용). position = x, y, z(바닥 위 최고 높이, 화면 끝에 잘린 덩어리면 -1), orientation = yaw
  /perception/recycling_pose        geometry_msgs/PoseStamped, base_footprint 좌표계. 위 조건의 최근접 물체
                                    (APPROACH용). position = x, y, z(덩어리 앞 끝 x, 잘렸으면 -1), orientation = yaw
  12-11 사용자: 종류는 v8 VLM(vlm_node --list), 자세는 이 높이(FSM 이 안 잘린 높이 중앙값으로 정함, 모자라면 VLM 자세).
  bag 1211_3~5: 안 잘린 높이 중앙값 선 캔 0.133 · 선 carton 0.121, 누운 PET 0.053~0.056 · 캔 0.052 · carton 0.036,
  VLM 은 누운 투명 PET 자세를 6/6 틀림. 잘린 덩어리 높이는 못 믿음(선 carton 0.047)
파라미터: depth_topic, info_topic, rate(Hz), gripper_mask(정규화한 손가락 영역 x0 y0 x1 y1 ...),
wall_clearance(지도 점유 셀에서 떨어질 거리, m), bin_zone_x(이 x 넘는 후보 = 수거함 칸 안, 버림, m).
역할(12-09 사용자): "바닥 위 어디에 뭔가 있다"만. 무엇인지 · 진짜 물체인지는 VLM(INSPECT, LoRA)이 정함.
높이 · 크기로 거르지 않음(잘린 덩어리는 높이 · 크기가 엉망이라 상자 판정이 PET · 종이팩을 버리거나 상자를 남겼음).
위치로만 빼는 것: 점 대부분이 지도 벽 칸 가까이(wall_clearance, WALL_SHARE), 수거함 칸 안(bin_zone_x).
디버그(bag · RViz): /perception/candidates_debug(JSON, 군집마다 크기 · 판정) · /perception/candidate_markers
(MarkerArray: 초록 = 후보, 빨강 = 뺀 것 + 이유).
"""
import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from tf2_ros import Buffer, TransformListener

from localize import objects, points_from_depth, transform

RESULT = QoSProfile(depth=1)
LIDAR_WALL = 0.12      # m: 지도 벽에서 이보다 가까운 LiDAR 점은 벽(위치 추정 오차 5~10 cm 포함, 1209_10 I1 끝 0.14 m 점)
LIDAR_CELL = 0.025     # m: LiDAR 점 묶는 격자
# m: 덩어리 길이(점 범위의 대각선)가 이보다 길면 후보 아님. LiDAR(0.138 m 높이)에 걸리는 재활용품은 서 있는 PET(지름 6.5 cm, 보이는
# 호 <= 7 cm)뿐. 12-09 bag 1209_6 · 8 · 10: 장애물 상자 정면 · 비스듬히 0.18~0.23 m(일부만 보이면 0.10~0.15), 옆면만 0.05~0.07(드묾,
# 이건 INSPECT 에서 LoRA 가 nothing). 벽은 지도에 있어 LIDAR_WALL 로 이미 빠짐
LIDAR_MAX_SIZE = 0.08
# 상자(12-11 사용자): LiDAR(0.138 m 높이)에 폭 LIDAR_BOX 넘게 걸리는 지도 밖 덩어리 = 상자(PET · 캔은 LiDAR 폭 7 cm 미만, 누운 것은 안
# 걸림). 카메라 덩어리가 그 LiDAR 점에 BOX_TOUCH 안으로 닿고 위에서 본 긴 변(size)이 BOX_SIZE 넘으면 verdict 'box'(후보 아님 ->
# INSPECT 안 함, Nav2 는 LiDAR 로 피함). 크기도 보는 이유: 상자 바로 앞 PET 은 LiDAR 로는 상자와 한 덩어리지만 카메라 덩어리는 7 cm.
# 얇은 면(7 cm)만 정면으로 보이는 상자는 LiDAR 폭이 모자라 그대로 후보(INSPECT -> VLM nothing). 화면 끝에 잘린 덩어리도 판정함
# (12-11 bag 1211_1 3차: 높은 상자는 가까이서 늘 위가 잘려 '잘리면 안 봄' 으로 매번 빠짐 -> VLM 이 잘린 아랫면을 carton 0.77)
LIDAR_BOX, BOX_SIZE, BOX_TOUCH, BOX_AGE = 0.15, 0.15, 0.04, 1.5
WALL_SHARE = 0.5  # 덩어리 점 중 지도 벽 칸 가까이(wall_clearance)가 이 비율 넘으면 wall
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def clusters(pts, cell):
    """2D 점을 cell 격자 8 방향 연결로 묶은 인덱스 배열 목록(LiDAR 덩어리)."""
    cells = {}
    for k, key in enumerate(map(tuple, np.floor(pts / cell).astype(int))):
        cells.setdefault(key, []).append(k)
    seen, out = set(), []
    for start in cells:
        if start in seen:
            continue
        stack, group = [start], []
        seen.add(start)
        while stack:
            c = stack.pop()
            group += cells[c]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (c[0] + dx, c[1] + dy)
                    if nb in cells and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        out.append(np.array(group))
    return out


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
        # 12-10 실물(bag 1210_6): joint1 을 돌린 home 스캔(-37 · 50 · 100°)에서 손가락 테두리의 depth 튐 점(손가락과 바닥 사이 깊이)이
        # 몸체 영역 밖 0.4 m 바닥 근처(높이 3 cm, 50 점)에 덩어리로 잡혀 가짜 후보 -> 정찰 GOTO 37 s 낭비. 손가락 자체는 BODY 안이라
        # Isaac 에서는 안 보였음. 영상 속 손가락(열림, joint1 100° 손목 영상: x 160~390, y 240~480 px / 640 x 480) + 테두리 여유.
        # joint1 이 mask_min_j1 넘게 돌았을 때만 가림: 정면(joint1 0)에서는 튐 점이 안 생겼고(같은 bag), APPROACH(정면)의 물체를
        # 가리면 위치가 밀림(위 12-08)
        self.mask_boxes = list(p('gripper_mask', [0.22, 0.45, 0.64, 1.0]).value)
        self.mask_min_j1 = p('mask_min_j1', 0.10).value  # rad
        self.joint1 = 0.0
        self.wall_clearance = p('wall_clearance', 0.06).value
        self.bin_zone_x = p('bin_zone_x', 1.85).value  # map_6: 수거함 입구 x 1.95, 칸막이 끝 1.95~2.05
        rate = p('rate', 5.0).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.depth = self.info = self.dist = self.map_info = None
        self.create_subscription(CompressedImage, depth_topic, lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, 'info', m), 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.candidates = self.create_publisher(PoseArray, '/perception/recycling_candidates', RESULT)
        self.nearest = self.create_publisher(PoseStamped, '/perception/recycling_pose', RESULT)
        self.debug_pub = self.create_publisher(String, '/perception/candidates_debug', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/perception/candidate_markers', 10)
        self.create_timer(1.0 / rate, self.tick)
        # LiDAR 로 지도에 없는 것(12-10 explore): 서 있는 PET · 장애물 상자처럼 LiDAR 높이(0.138 m)에 걸리는 물체를 360° · 2.5 m 에서
        # 바로 찾음. 낮은 물체(캔 12 cm, 누운 병 · 종이팩)는 못 봄 -> 손목 카메라 탐색과 같이 씀
        self.scan = None
        self.box_pts, self.box_t = np.zeros((0, 2)), 0.0  # 상자 LiDAR 점(map), lidar_tick 시각
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.lidar_pub = self.create_publisher(PoseArray, '/perception/lidar_candidates', RESULT)
        self.create_timer(0.5, self.lidar_tick)

    def on_map(self, msg):
        from scipy.ndimage import distance_transform_edt
        cells = np.asarray(msg.data, np.int16).reshape(msg.info.height, msg.info.width)
        self.dist, self.map_info = distance_transform_edt(cells < 65) * msg.info.resolution, msg.info
        self.free_cells = (cells >= 0) & (cells < 25)  # 지도에서 빈 칸으로 확인된 곳(미지 -1 · 벽 밖은 아님)

    def on_wall(self, xy_map):
        """덩어리 점(map x, y) 중 지도 벽 칸에서 wall_clearance 안(또는 지도 밖)인 비율."""
        if self.dist is None or not len(xy_map):
            return 0.0
        i = self.map_info
        c = ((xy_map[:, 0] - i.origin.position.x) / i.resolution).astype(int)
        r = ((xy_map[:, 1] - i.origin.position.y) / i.resolution).astype(int)
        inside = (r >= 0) & (r < self.dist.shape[0]) & (c >= 0) & (c < self.dist.shape[1])
        near = ~inside
        near[inside] = self.dist[r[inside], c[inside]] < self.wall_clearance
        return float(near.mean())

    def touches_box(self, xy_map):
        """카메라 덩어리 점(map) 중 하나라도 최근(BOX_AGE) 상자 LiDAR 점에서 BOX_TOUCH 안."""
        b = self.box_pts
        if not len(b) or not len(xy_map) or time.monotonic() - self.box_t > BOX_AGE:
            return False
        q = xy_map[::max(1, len(xy_map) // 400)]
        return bool((np.hypot(q[:, None, 0] - b[None, :, 0], q[:, None, 1] - b[None, :, 1]) < BOX_TOUCH).any())

    def verdict(self, o, mx, my, xy_map):
        """군집 판정: candidate, 수거함 칸 안(bin_zone), 지도 벽(wall), 상자(box: LiDAR 폭 + 카메라 크기, LIDAR_BOX 주석).
        wall = 덩어리 점의 WALL_SHARE 넘게 지도 벽 칸 wall_clearance 안(12-10 사용자: '덩어리 중심이 벽 6 cm 안' 은 뺌 -> bag 1210_7
        3차: I1 벽 끝에 붙어 누운 carton(길이 0.20 m, 400 점)의 중심이 벽 선 위라 wall 로 버려져 한 번도 후보가 안 됨). 벽 밑동 ·
        벽면 덩어리는 점이 거의 다 벽 칸 위라 그대로 wall."""
        if mx > self.bin_zone_x:
            return 'bin_zone'
        if self.on_wall(xy_map) > WALL_SHARE:
            return 'wall'
        if o['size'] > BOX_SIZE and self.touches_box(xy_map):  # 잘려도(edge) 됨: 잘리면 작게 잴 뿐, 이미 크면 실제는 더 큼
            return 'box'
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

    def lidar_tick(self):
        """지도 벽에서 LIDAR_WALL 넘게 떨어진 LiDAR 점을 2.5 cm 격자로 묶어, 길이 LIDAR_MAX_SIZE 이하 덩어리(서 있는 PET 크기)의
        중심(map). 장애물 상자(정면 ~20 cm)는 후보 아님."""
        s = self.scan
        if s is None or self.dist is None:
            return
        try:
            t = self.tf.lookup_transform('map', s.header.frame_id, Time.from_msg(s.header.stamp))
        except Exception:
            try:
                t = self.tf.lookup_transform('map', s.header.frame_id, Time())
            except Exception:
                return
        r = np.asarray(s.ranges, float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > max(s.range_min, 0.15)) & (r < min(s.range_max, 2.5))
        q, tr = t.transform.rotation, t.transform.translation
        pts = transform(np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())], quat_matrix(q),
                        [tr.x, tr.y, tr.z])[:, :2]
        i = self.map_info
        c = ((pts[:, 0] - i.origin.position.x) / i.resolution).astype(int)
        w = ((pts[:, 1] - i.origin.position.y) / i.resolution).astype(int)
        inside = (c >= 0) & (c < self.dist.shape[1]) & (w >= 0) & (w < self.dist.shape[0])
        keep = np.zeros(len(pts), bool)
        keep[inside] = (self.dist[w[inside], c[inside]] > LIDAR_WALL) & self.free_cells[w[inside], c[inside]]
        keep &= pts[:, 0] < self.bin_zone_x
        arr = PoseArray()
        arr.header.frame_id, arr.header.stamp = 'map', s.header.stamp
        boxes = []
        for idx in clusters(pts[keep], LIDAR_CELL):
            q = pts[keep][idx]
            if len(q) >= 3 and math.hypot(np.ptp(q[:, 0]), np.ptp(q[:, 1])) > LIDAR_BOX:
                boxes.append(q)
            if len(q) >= 3 and math.hypot(np.ptp(q[:, 0]), np.ptp(q[:, 1])) <= LIDAR_MAX_SIZE:
                pose = Pose()
                pose.position.x, pose.position.y = float(q[:, 0].mean()), float(q[:, 1].mean())
                pose.orientation.w = 1.0
                arr.poses.append(pose)
        self.lidar_pub.publish(arr)
        self.box_pts, self.box_t = (np.vstack(boxes) if boxes else np.zeros((0, 2))), time.monotonic()

    def on_joints(self, msg):
        if 'joint1' in msg.name:
            self.joint1 = msg.position[msg.name.index('joint1')]

    def mask(self, h, w):
        m = np.zeros((h, w), bool)
        if abs(self.joint1) <= self.mask_min_j1:
            return m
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
        for o in found:
            mx, my, _ = rb @ [o['x'], o['y'], 0.0] + tb
            xy_map = o['xy'] @ rb[:2, :2].T + tb[:2]
            verdict = self.verdict(o, mx, my, xy_map)
            debug.append(dict(x=round(float(mx), 3), y=round(float(my), 3), bx=round(o['x'], 3), by=round(o['y'], 3),
                              top=round(o['top'], 3), size=round(o['size'], 3), width=round(o['width'], 3),
                              points=o['points'], edge=o['edge'], verdict=verdict))
            if verdict != 'candidate':
                continue
            pose = Pose()
            # z = 최고 높이, 화면 끝에 잘린 덩어리는 -1(높이를 못 믿음: FSM 은 자세 판정에서 빼고, 목표면 다가가 다시 봄)
            pose.position.x, pose.position.y, pose.position.z = float(mx), float(my), -1.0 if o['edge'] else float(o['top'])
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
            # z = 로봇에 가장 가까운 덩어리 점의 x(누운 긴 물체의 앞 끝, FSM APPROACH), 화면 끝에 잘렸으면 -1(앞 끝을 못 믿음)
            near = -1.0 if o['edge'] else float(o['xy'][:, 0].min())
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = o['x'], o['y'], near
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
