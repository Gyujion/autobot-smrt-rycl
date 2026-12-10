# twin: Shadow · Parallel mode

실물 로봇과 Isaac 가상 로봇을 실시간으로 잇는 도구다.

| 모드 | 데이터 흐름 | 무엇을 보나 |
| --- | --- | --- |
| Shadow | 실물 상태 → sim (덮어쓰기) | sim이 실물 자세를 그대로 따라 한다. sim 센서가 실물 자세에서 본 장면(`/twin/scan`)을 실물 센서(`/scan`)와 겹쳐 본다. 자세를 강제로 맞추므로 차이가 나면 원인은 환경(미로 배치)이다 |
| Parallel | 실물 명령 → sim, 결과 비교 | 같은 명령을 받은 두 로봇이 얼마나 다르게 움직이는지 실시간으로 잰다. sim은 보정하지 않는다(보정하면 재려는 차이가 지워진다) |

| 파일 | 내용 |
| --- | --- |
| `parallel.py` | Parallel mode: 실물·sim 두 ROS domain을 한 프로세스에서 잇는 중계·비교 노드 |
| `parallel_on_box.sh` | 상자 위 parallel 시험: sim 쪽(Isaac + bringup, domain 30)을 띄우고 `parallel.py` 실행 |
| `fanout.py` | action goal을 실물과 sim에 같이 보내는 helper(`Twin.send_goal`) |
| `view.launch.py` | 시각화: twin용 robot_state_publisher, foxglove_bridge, (선택) RViz |
| `foxglove_layout.json`, `twin.rviz` | Foxglove 레이아웃, RViz 설정 |
| `test_parallel_align.py` | `parallel.py` 시각 맞춤 self-check |
| `logs/` | `parallel.py` CSV와 Isaac 로그 (git 제외) |

Shadow mode 본체는 Isaac extension `sim/exts/waffle.shadow/`이고, `sim/run_virtual.py --shadow`로 켠다.

## 준비: 실물 domain 환경

실물 로봇(Pi)은 Fast DDS로 bringup한다. ROS domain과 Pi 주소는 로봇·사람마다 다르므로 자기 값으로 바꾼다. Wi-Fi에서 multicast discovery가 불안정하면 Pi를 static peer로 둔다. 아래에서 "실물 환경"은 이 셸이다(레포 루트에서):

```bash
source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=<실물 domain> ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=<Pi IP 또는 호스트 이름>
ros2 daemon stop
```

Isaac을 띄우는 명령(`parallel_on_box.sh` 포함)은 `$ISAAC_SIM_PYTHON`(자기 Isaac Python 경로)을 쓴다. 설정은 `sim/README.md`의 "처음 한 번".

- `ROS_DOMAIN_ID`는 Pi bringup과 같아야 한다. 같은 네트워크의 다른 로봇과 겹치지 않게 정한다.
- `ROS_STATIC_PEERS`는 자기 Pi 주소다. IP가 DHCP로 바뀌면 `$(getent hosts <Pi 호스트 이름> | awk '{print $1; exit}')`처럼 이름으로 찾는다.
- `ros2 daemon stop`은 이전 설정으로 뜬 CLI daemon을 내려서 `ros2 topic list`가 새 설정을 쓰게 한다.

| | domain | 실행 위치 |
| --- | --- | --- |
| 실물 bringup | 실물 domain | Pi |
| Shadow mode Isaac | 실물 domain (topic은 `/twin/...`) | PC |
| Parallel mode sim (Isaac + bringup) | 30 (localhost만, 실물 네트워크로 안 나감) | PC |
| `parallel.py` | 실물 domain과 30 둘 다 | PC |
| Foxglove · RViz | 실물 domain | PC |

sim domain 30이 실물 domain과 겹치면 `SIM_DOMAIN=31 twin/parallel_on_box.sh`처럼 바꾼다(손으로 띄울 때는 sim 쪽 `ROS_DOMAIN_ID`와 `parallel.py --sim-domain`을 같이). `parallel.py`의 실물 domain은 셸의 `ROS_DOMAIN_ID`를 쓴다(`--real-domain`으로 바꿀 수 있다).

## Shadow mode

Pi에서 실물 bringup을 띄운 뒤, PC의 실물 환경에서:

```bash
$ISAAC_SIM_PYTHON sim/run_virtual.py scene --headless --shadow
```

- 가상 OpenCR 없이 `waffle.shadow`가 실물 관절 각도와 odom 위치를 physics 상태에 써 넣는다.
- sim 센서는 `/twin/scan`, `/twin/camera/...`, `/twin/clock`으로 publish한다. frame_id가 실물과 같아 RViz·Foxglove에서 그대로 겹쳐 보인다.
- 실물 메시지가 0.5초 넘게 끊기면 마지막 상태로 멈췄다가, 다시 들어오면 이어서 따라간다.
- base 위치는 실물 odom 기준이다. 실물 바퀴가 미끄러지면 shadow도 odom이 믿는 위치에 선다.

## Parallel mode

### 상자 위 시험 (실물 바퀴를 띄움)

로봇을 상자 위에 올려 바퀴를 띄우고 Pi에서 실물 bringup을 먼저 띄운다. 터미널 1(레포 루트, `ros_ws` 빌드된 상태):

```bash
twin/parallel_on_box.sh
```

sim 쪽(Isaac `on_the_box` 씬 + `mode:=virtual` bringup, domain 30, localhost)을 띄우고 `parallel.py --fanout`을 돌린다. `relaying and comparing`이 나오면 터미널 2(실물 환경)에서 실물을 움직인다. 예를 들어 리더암 teleop(`teleop/README.md`)을 그대로 돌리면 된다. Ctrl-C로 끝내면 요약이 나오고 sim도 같이 꺼진다.

- 상자는 몸체만 받치고 바퀴는 떠 있어야 한다(sim 상자: 0.30 × 0.20 × 0.10 m, 타이어 사이 0.27 m보다 좁음). 실물 상자 크기가 달라도 바퀴만 떠 있으면 결과는 같다.
- 바닥 주행은 아래 "바닥 시험"(`--floor`). 다른 씬은 `SCENE=<sim/ 안 이름> twin/parallel_on_box.sh`.
- MoveIt처럼 action goal을 sim에 같이 보낼 수 없는 명령원은 `twin/parallel_on_box.sh --relay`를 쓴다. 실물 JTC reference를 sim으로 넘기며 40–80 ms 늦다.

### 바닥 시험

실물은 바닥에, sim은 `sim/floor.usda`(`scene.usda`에서 미로·상자·수거함·물체를 끈 빈 바닥)에 둔다. sim은 보정하지 않으므로 경로가 실물과 점점 벌어진다. 벽이 있으면 그 차이가 충돌로 바뀌어 측정이 망가지므로 sim에는 벽을 두지 않는다. 실물은 미로 안 아무 곳(앞뒤 0.6 m 빈 곳)에서 시작해도 된다.

```bash
twin/parallel_on_box.sh --floor
```

`relaying and comparing`이 나오면 실물을 게임패드, Nav2, `run.py drive --twin` 중 하나로 움직인다. 모두 `/cmd_vel`이라 그대로 넘어간다.

바닥에서 볼 값:

- **`gyro_z`** (IMU yaw rate): 바퀴 odom을 거치지 않은 몸체 회전. 실물 odom은 bringup multiplier로 보정되어 있고 sim odom은 sim 바퀴가 미끄러져도 모르므로, 두 `base_turn`은 둘 다 명령을 따라간다. 실제로 몸이 얼마나 도는지는 gyro로 본다.
- `base_speed`, 10초 구간 드리프트: 실물 쪽은 multiplier로 보정한 odom이다.
- 바퀴 속도는 실물이 원래 빠르게 나온다. `mode:=hardware`의 multiplier(반지름 0.95, 간격 1.06) 때문에 같은 `cmd_vel`에 실물 바퀴가 직진 1.05배, 제자리 회전 1.12배 빨리 돈다. 바닥 보정이지 모델 오차가 아니다.
- Foxglove 바닥용 레이아웃은 `twin/foxglove_floor.json`이다. yaw rate 판에 명령·실물 odom·실물 gyro·twin gyro를, 속도 판에 명령·실물 odom·twin odom을 겹친다.
- 2026-12-05 결과(게임패드·Nav2): sim 몸체 회전이 실물의 0.93–0.95였다. 원인은 sim 바퀴 I항이 약해 회전 중 scrub 부하를 못 이긴 것이고, `WHEEL_I_STIFFNESS` 0.1 → 0.5로 고쳤다(Nav2 `/cmd_vel` replay: 명령 대비 회전 실물 0.983, sim 0.912 → 0.970).

### 손으로 띄우기 (바닥 주행 등)

sim은 domain 30, localhost로 띄운다(실물 네트워크로 새지 않게). 바닥 주행과 비교하려면 씬을 `on_the_box` 대신 `scene`으로 바꾼다.

```bash
ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST $ISAAC_SIM_PYTHON sim/run_virtual.py on_the_box --headless --command-delay 0.025
```

```bash
ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 launch waffle_bringup robot.launch.py mode:=virtual
```

세 번째는 실물 환경에서:

```bash
python3 twin/parallel.py --fanout
```

- `--command-delay 0.025`는 Pi bringup의 Wi-Fi·Pi 경로 지연이다. 이 값으로 sim 바퀴 응답이 실물과 맞는다.
- 시작하면 sim 팔·그리퍼를 실물 자세로 3초 동안 옮긴 뒤 중계를 시작한다.
- 옵션: `--no-arm`(`/cmd_vel`만 중계), `--real-domain`, `--sim-domain`.

### 명령 전달 (실물 → sim)

sim은 실물이 처리한 결과가 아니라 원래 명령을 받는다(fan-out).

- topic 명령은 `parallel.py`가 그대로 넘긴다: `/cmd_vel`, `/profile_controller/commands`, teleop의 `/arm_controller/joint_trajectory`·`/gripper_controller/joint_trajectory`.
- action goal은 밖에서 보이지 않으므로 보내는 쪽이 sim에도 보낸다: 자기 스크립트에서 `twin/fanout.py`의 `Twin.send_goal`을 쓴다. 안 쓰면 sim 팔이 안 움직이고, 실물 팔만 1초 넘게 움직이면 `parallel.py`가 경고한다.

### 출력

- 1초마다 상태줄.
- `twin/logs/<시각>_parallel.csv`: 20 ms마다 실물·sim 값.
- Ctrl-C 요약: 항목별 rms·최대, sim이 몇 ms 늦거나 앞서는지, 10초 구간 base 드리프트, 끊긴 시간.
- 실물 domain으로 `/twin/joint_states`, `/twin/imu`, `/twin/odom`(도착 시각으로 stamp, frame은 `twin/odom`), TF `odom → twin/base_footprint`, `/twin/error`를 낸다.

비교는 메시지 header stamp 기준이라 Wi-Fi 도착 지연에 영향받지 않는다. 팔 관절·그리퍼·바퀴 속도·base 속도는 시각별로, base 위치는 오차가 쌓이므로 10초 구간마다 기준을 다시 잡아 잰다.

`/twin/error` (sensor_msgs/JointState, sim − 실물) 순서: 0–3 joint1–4 (°), 4 gripper (mm), 5–6 바퀴 속도 (rad/s), 7 base 속도 (mm/s), 8 base 회전 (°/s), 9 10초 구간 base 드리프트 (mm), 10 구간 방향 드리프트 (°), 11 IMU yaw rate (°/s).

## 시각화 (Foxglove · RViz)

실물 환경에서:

```bash
ros2 launch twin/view.launch.py
```

- Foxglove: 앱에서 `ws://localhost:8765`로 연결하고 Layout → Import로 `twin/foxglove_layout.json`을 불러온다. 3D(실물 + 반투명 파란 twin, `/scan`·`/twin/scan`)와 팔·바퀴·base 오차 plot이 있다.
- RViz: `ros2 launch twin/view.launch.py rviz:=true`.
- 실물 robot_state_publisher는 실물 bringup이 돌린다. 이 launch는 twin용만 띄운다.
