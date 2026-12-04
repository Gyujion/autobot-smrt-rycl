# 토픽 QoS

> 옮길 곳: autobot-smrt-rycl `docs/qos.md`. 토픽 이름은 플로우차트(인지 · 판단 · 제어)를 따른다.

세 가지 원칙:

1. **센서 스트림은 BEST_EFFORT** — 늦게 온 프레임은 쓸모가 없고, Wi‑Fi(Pi → PC)에서 재전송하면 뒤 프레임까지 밀린다.
2. **로봇에 내리는 명령은 RELIABLE, keep last 1** — ros2_controllers(diff_drive, JTC)가 구독을 RELIABLE로 고정해 두었다.
3. **상태는 TRANSIENT_LOCAL(latched)** — 늦게 붙은 노드도 현재 값을 바로 받는다.

<br>

## 먼저 알아둘 것

- **BEST_EFFORT 발행 + RELIABLE 구독 = 연결 안 됨.** 에러 없이 메시지가 0개 온다. 반대(RELIABLE 발행 + BEST_EFFORT 구독)는 된다.
- 그래서 영상 · `/scan` 을 받는 노드(`vlm_node`, `vla_node`, `recycling_localizer`, 녹화 스크립트)는 **반드시 `qos_profile_sensor_data`** 로 구독한다. `create_subscription(..., 10)` (기본값 = RELIABLE) 로 받으면 영상이 안 온다.
- tf2, map_server, ros2_controllers 의 QoS 는 코드에 박혀 있어 바꿀 수 없다. 이쪽에 맞춘다.
- 확인: `ros2 topic info -v <토픽>` 으로 발행 · 구독 양쪽의 Reliability / Durability 를 본다.

<br>

## 1. 센서 (Pi → PC)

| 토픽 | 타입 | QoS | 설정 위치 |
|---|---|---|---|
| `/scan` | LaserScan | BEST_EFFORT, last 5 | coin_d4_driver (SensorDataQoS, 고정) |
| `/camera/wrist/color/image_raw/compressed` | CompressedImage (JPEG 60) | BEST_EFFORT, last 5 | `bringup/config/d435.yaml` `color_qos: SENSOR_DATA` |
| `/camera/wrist/aligned_depth_to_color/image_raw` (+ `/compressed`, PNG) | Image | BEST_EFFORT, last 5 | `d435.yaml` `depth_qos: SENSOR_DATA` |
| `/camera/wrist/*/camera_info` | CameraInfo | RELIABLE | realsense 기본 |
| `/camera/front/image_raw/compressed` | CompressedImage (JPEG 80) | BEST_EFFORT, last 1 | `robot.launch.py` `qos_overrides./camera/front/...` |
| `/camera/front/camera_info` | CameraInfo | RELIABLE | camera_ros 기본 |

D435 노드 이름은 `/camera` 그대로이고 토픽만 `/camera/wrist/...` 로 remap 한다(`robot.launch.py` `WRIST_STREAMS`). 그래서 image_transport 파라미터는 `camera.wrist.color.image_raw.compressed.*` 이다.

<br>

## 2. 상태 (고정, 손대지 않음)

| 토픽 | QoS | 누가 정함 |
|---|---|---|
| `/tf` | RELIABLE, last 100, VOLATILE | tf2 |
| `/tf_static` | RELIABLE, TRANSIENT_LOCAL | tf2 |
| `/odom`, `/imu`, `/joint_states` | RELIABLE, last 10, VOLATILE | ros2_controllers |
| `/map` | RELIABLE, TRANSIENT_LOCAL, last 1 | map_server. rviz Map 표시는 Durability 를 **Transient Local** 로 둔다 |

<br>

## 3. 명령

| 토픽 | 발행 | QoS | 비고 |
|---|---|---|---|
| `/cmd_vel` (TwistStamped) | collision_monitor, FSM(APPROACH) | RELIABLE, last 1 | diff_drive 구독이 RELIABLE 고정 |
| `/arm_controller/joint_trajectory` | vla_node, FSM 프리셋 | RELIABLE, last 1 | JTC 구독이 RELIABLE 고정. VLA 15 Hz 라도 최신 1 개면 된다 |
| `/gripper_controller/joint_trajectory` | vla_node, FSM | RELIABLE, last 1 | 위와 같음 |
| `/initialpose` | FSM(INIT), rviz | RELIABLE, last 1, VOLATILE | AMCL 구독이 VOLATILE 이라 먼저 보낸 건 사라진다. FSM 은 `get_subscription_count() > 0` 을 확인하고 보낸다 |

<br>

## 4. 미션 · 인지 (새로 만드는 노드)

| 토픽 | 발행 | QoS | 이유 |
|---|---|---|---|
| `/perception/recycling_pose` (PoseStamped) | recycling_localizer | RELIABLE, last 1, VOLATILE | 최신 위치만 필요. 지난 값은 위험 |
| `/perception/recycling_candidates` (PoseArray, map) | recycling_localizer | RELIABLE, last 1, VOLATILE | 위와 같음. 오래된 후보는 `header.stamp` 로 거른다 |
| `/mission/state` (String) | mission_fsm | RELIABLE, last 1, **TRANSIENT_LOCAL** | rviz · 모니터를 늦게 켜도 현재 상태가 보인다 |
| `/mission/fault` (String) | mission_fsm | RELIABLE, last 10, **TRANSIENT_LOCAL** | 늦게 붙어도 최근 오류 10 개 |
| `/mission/ask` (String) | mission_fsm (CONFIRM) | RELIABLE, last 1, **TRANSIENT_LOCAL** | 늦게 띄운 chat.py 도 걸린 질문을 받는다. 빈 문자열 = 질문 없음 |

구독 쪽은 발행과 같은 프로파일을 쓴다(TRANSIENT_LOCAL 토픽은 구독도 TRANSIENT_LOCAL 이어야 지난 값을 받는다).

```python
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)        # /mission/state
FAULTS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)        # /mission/fault
LATEST = QoSProfile(depth=1)                                                      # 명령, /perception/*
# 영상 · /scan 구독: qos_profile_sensor_data
```

<br>

## 5. 서비스 · 액션

`/perception/inspect`, `/manipulation/pick`, `/mission/command`, `/mission/answer`, `navigate_to_pose`, `spin`, `follow_path`,
`/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory`: 기본값(RELIABLE) 그대로 둔다.
