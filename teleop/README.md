# teleop

로봇 팔·차체를 사람이 조종하는 도구다. 실행은 `teleop.sh` 하나로 한다.

```text
teleop/
├── teleop.sh          실행 스크립트 (주행·팔·둘 다, sim·실물)
├── scripts/           teleop.sh가 띄우는 노드와 모듈
├── sim/               Isaac 시뮬 리더
├── model/             SO-101 URDF·mesh
└── record.sh          녹화 스크립트 (bag은 ~/.ros/autobot_bags)
```

| 파일 | 내용 |
| --- | --- |
| `record.sh` | teleop topic을 ros2 bag으로 녹화. `twin`·`parallel` 묶음 추가 |
| `teleop.sh` | 주행(`wheel`, 기본)·팔(`arm`)·둘 다(`all`) teleop 노드를 한 번에 띄운다. 기본은 실물, `virtual`이면 가상 봇 |
| `scripts/teleop.py` | `/leader/joint_states` → RMX52 `arm_controller`·`gripper_controller` 명령. 연결(engage) 판단, 속도 제한 |
| `scripts/mapping.py` | SO-101 관절각 → RMX52 관절각 변환, 관절 한계·충돌 금지 영역(`KEEP_OUT`, `FLOOR_Z`) |
| `scripts/kin.py` | 두 팔의 FK (mapping, 시뮬 리더 IK가 쓴다) |
| `scripts/leader_real.py` | 실물 SO-101 리더 encoder → `/leader/joint_states`. `/leader/goto`·`/leader/free`로 자세 이동·torque off |
| `scripts/gta_joy.py` | 게임패드로 주행: `/joy` → `/cmd_vel` |
| `sim/run_sim.py` | Isaac 시뮬 리더: 바닥 + waffle + SO-101 리더. gizmo로 리더를 움직이면 `/leader/joint_states` |
| `sim/build_leader.py` | `model/so101.urdf` → `sim/so101/` USD 빌드 |

팔은 시뮬과 실물이 리더 쪽만 다르다. `/leader/joint_states` 뒤(`teleop.py` → controller)는 같다.

```mermaid
flowchart LR
    SIM["sim/run_sim.py<br/>gizmo → IK → SO-101 puppet"] -->|"/leader/joint_states"| TEL
    REAL["leader_real.py<br/>STS3215 encoder (torque off)"] -->|"/leader/joint_states"| TEL
    TEL["teleop.py + mapping.py"] -->|"/arm_controller/joint_trajectory<br/>/gripper_controller/joint_trajectory"| BOT["waffle_bringup<br/>mode:=virtual 또는 hardware"]
    BOT -->|"/joint_states"| TEL
```

## 처음 쓰는 PC에 필요한 것

로봇 bringup을 Pi에서 돌리면 PC에는 teleop 노드만 뜬다. DYNAMIXEL SDK와 `ros_ws` 빌드는 필요 없다.

| 모드 | 필요한 것 |
| --- | --- |
| 공통 | ROS 2 Lyrical, `numpy`. 로봇과 같은 `ROS_DOMAIN_ID` |
| `wheel`·`all` | `ros-lyrical-joy`(`game_controller_node`), 게임패드 실물 |
| `arm`·`all` | SO-101 리더 실물, `teleop/.venv`의 `ftservo-python-sdk`(Feetech SDK, "실물 리더로 teleop"의 준비 1번) |

- 게임패드는 Xbox가 아니어도 된다. SDL2가 인식하는 패드면 쓸 수 있다. Xbox 패드는 USB로 꽂으면 커널 `xpad` 드라이버가 잡으므로 따로 설치할 것이 없다. Bluetooth로 붙이면 축 번호가 다를 수 있다. 인식과 축 값 확인은 "게임패드 주행" 절을 따른다.
- `arm` 모드는 패드가 필요 없다.
- DYNAMIXEL SDK(`dynamixel_sdk`)는 로봇 쪽 `ros_ws/src/hardware`만 쓴다. PC에서 `ros_ws`를 빌드하거나 bringup을 직접 띄울 때만 필요하다. 가상 봇(`mode:=virtual`)도 여기에 해당한다.
- `ros_ws`를 빌드하지 않은 PC에서 `teleop.sh`를 실행하면 `ros_ws/install/setup.bash: No such file or directory`가 찍힌다. teleop 노드는 그래도 뜨므로 무시해도 된다.

```bash
sudo apt install ros-lyrical-joy
```

아래 명령은 모두 레포 루트 기준이다. `teleop.sh`는 ROS 2 source를 스스로 한다. 그 밖의 터미널(bringup 등)에서는 먼저 source한다.

```bash
source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash
```

Isaac을 띄우는 명령은 `$ISAAC_SIM_PYTHON`(자기 Isaac Python 경로)을 쓴다. 설정은 `sim/README.md`의 "처음 한 번".

## `teleop.sh`

```bash
teleop/teleop.sh [wheel|arm|all] [virtual] [teleop.py 인자]
```

| 인자 | 띄우는 노드 |
| --- | --- |
| 없음, `wheel` | `game_controller_node` + `gta_joy.py` (주행) |
| `arm` | `leader_real.py`(실물 SO-101 리더) + `teleop.py` (팔) |
| `all` | 위 둘 다 |
| `virtual` | 가상 봇용. `gta_joy.py`가 sim 시간(`use_sim_time`)을 쓴다. 없으면 실물용(PC 시계). 팔 리더는 어느 쪽이든 실물 SO-101 |
| 그 밖의 인자 | `teleop.py`로 넘긴다(`--max-vel 0.3` 등) |

```bash
teleop/teleop.sh                    # 실물 주행
teleop/teleop.sh all                # 실물 주행 + 팔
teleop/teleop.sh all virtual        # 가상 봇 주행 + 팔 (실물 리더로)
```

- bringup(가상 봇이면 Isaac도)은 먼저 띄워 둔다. `teleop.sh`는 teleop 노드만 띄운다.
- Ctrl-C 한 번이면 `teleop.sh`가 띄운 노드가 모두 꺼진다.
- 실물 리더 port는 기본 `/dev/ws-servo-board-leader`. 다르면 `LEADER_PORT=/dev/ttyACM0 teleop/teleop.sh arm`.
- 실물이면 PC의 `ROS_DOMAIN_ID`를 로봇 bringup과 맞춘다.

## 시뮬 리더로 teleop

처음 한 번, 또는 `teleop/model/so101.urdf`를 바꾼 뒤 리더 USD를 빌드한다:

```bash
$ISAAC_SIM_PYTHON teleop/sim/build_leader.py
```

1. Isaac Sim (바닥 + waffle + 옆에 SO-101 리더). 가상 OpenCR은 레포 `sim/exts/`에서 불러온다:

   ```bash
   $ISAAC_SIM_PYTHON teleop/sim/run_sim.py
   ```

2. 로그에 초록 `[vopencr] SIM READY`가 뜬 뒤 bringup:

   ```bash
   ros2 launch waffle_bringup robot.launch.py mode:=virtual
   ```

3. teleop:

   ```bash
   python3 teleop/scripts/teleop.py
   ```

   `teleop.sh arm`은 실물 리더(`leader_real.py`)를 띄우므로 시뮬 리더와 같이 쓰지 않는다.

조작:

- viewport에서 주황 구(`/World/LeaderTarget`)를 클릭하고 `W`(이동)·`E`(회전) gizmo를 끈다. 구 = SO-101 jaw 끝, 빨간 원뿔(+Z) = jaw 방향.
- 창 "SO-101 leader": gripper 슬라이더(0 닫힘, 1 열림), "Reset: align leader to the arm" 버튼. 팔이 안 따라오면 먼저 Reset.
- bringup이 뜨면 처음 한 번 자동 Reset되고 `engaged`가 찍힌다. 그 뒤 target을 움직인다. 변화량 추종이라 Reset 점프는 연결을 끊었다가 그 자리에서 다시 잇는다.

headless 점검 (다른 sim과 같이 돌릴 때는 port·domain을 바꾼다). `--sweep 55`는 55초 대기 뒤 target을 정해진 자세들로 자동 이동시킨다:

```bash
ROS_DOMAIN_ID=77 $ISAAC_SIM_PYTHON teleop/sim/run_sim.py --headless --sweep 55 --port /tmp/vopencr_test
```

## 실물 리더로 teleop

`leader_real.py`는 `scservo_sdk`(pip `ftservo-python-sdk`)로 STS3215 서보를 직접 읽는다. torque를 끄고 현재 위치만 읽으므로 캘리브레이션 파일은 필요 없다.

준비 (처음 한 번):

1. 서보 SDK. rclpy를 쓰므로 system site-packages를 보는 venv를 `teleop/.venv`에 만든다(git 제외):

   ```bash
   python3 -m venv --system-site-packages teleop/.venv && teleop/.venv/bin/python -m pip install ftservo-python-sdk
   ```

2. 리더 보드 포트. 기본값은 `/dev/ws-servo-board-leader`다. udev rule로 이 이름을 붙이거나, 그냥 `--port /dev/ttyACM0`처럼 준다. udev rule은 자기 보드 serial(`udevadm info -a /dev/ttyACM0 | grep serial`)로 `/etc/udev/rules.d/80-so-101.rules`에 넣는다:

   ```text
   SUBSYSTEM=="tty",ATTRS{serial}=="<보드 serial>", SYMLINK+="ws-servo-board-leader"
   ```

   ```bash
   sudo udevadm control --reload && sudo udevadm trigger
   ```

실행 (터미널 둘):

```bash
ros2 launch waffle_bringup robot.launch.py mode:=hardware
```

```bash
teleop/teleop.sh arm
```

실물 로봇이 Pi에서 bringup 중이면 첫 번째 명령 대신 Pi의 bringup을 쓰고, PC는 같은 ROS domain에 맞춘다.

실물 첫 연결 전 확인:

- 리더를 손으로 움직이며 `ros2 topic echo /leader/joint_states` 부호를 시뮬 리더와 비교한다. 반대인 서보는 `scripts/leader_real.py`의 `SIGN`을 −1로 바꾼다.
- 리더 그리퍼를 끝까지 닫고 연 값을 `scripts/mapping.py`의 `LEADER_GRIPPER_RANGE`에 넣는다.
- 처음에는 `teleop/teleop.sh arm --max-vel 0.3`으로 시작한다.

## 연결(engage) 규칙: 변화량 추종

1. `teleop.py`는 첫 리더 메시지에서 바로 연결한다. 그 순간의 리더 값과 팔 값을 기준으로 저장한다.
2. 팔 목표 = 팔 기준값 + (리더 현재값 − 리더 기준값). 관절 방향(`SIGN`)만 맞추고, 두 팔 모양이 달라도 연결 순간 팔이 튀지 않는다. 그래서 `TRIM`이나 정렬 단계가 필요 없다.
3. 연결 뒤 `--max-vel`(기본 1.0 rad/s)로 제한해 따라간다. 목표는 RMX52 관절 한계로 자른다.
4. 리더 메시지가 0.5초 끊기거나 0.3 rad 넘게 점프하면 연결을 끊고 팔은 그 자리에 선다. 다음 리더 메시지에서 그때의 두 팔 값을 새 기준으로 다시 연결한다.

리더 쪽 차이(예: 리더를 ready로 보낼 때 SO-101 손목 한계에 걸려 잘린 값)는 그대로 남는다. 팔은 리더의 변화만 따른다.

## 리더를 자세로 보내기 (`/leader/goto`)

`leader_real.py`는 `/leader/goto`(JointState, 리더 관절 이름, rad)를 받으면 그 서보의 torque를 켜고 천천히(약 0.6 rad/s) 옮긴다. `/leader/free`(std_msgs/Empty)를 받으면 torque를 모두 끈다. free 전에는 리더를 손으로 잡는다. 안 잡으면 중력으로 떨어지고 팔이 그 변화를 따라간다. 녹화 도구 `vla/robot/teleop_episode.py`는 회차마다 Enter 한 번으로 팔과 리더를 SRDF `ready`로 보낸다(리더 값은 `mapping.leader_pose`, SO-101 한계 안으로 자른 값).

매핑 self-check:

```bash
python3 teleop/scripts/mapping.py
```

## 녹화 (`record.sh`)

teleop 노드는 publish만 하고, 녹화는 `record.sh`가 따로 한다. `teleop.sh`와 같은 domain의 다른 터미널에서 띄운다:

```bash
teleop/record.sh                # 실물·가상 봇 teleop
teleop/record.sh twin           # + Shadow mode sim 센서
teleop/record.sh parallel       # + Parallel mode 비교 결과
```

bag은 레포 밖, 자기 PC의 `~/.ros/autobot_bags/teleop[_<묶음>]_<시각>/`에 쌓인다(`BAG_DIR`로 바꿀 수 있다). mcap, zstd 압축, 5분마다 파일을 나눈다. Ctrl-C로 끝내면 bag이 닫힌다. `ros2 bag record` 옵션은 `--` 뒤에 붙인다(예: `teleop/record.sh -- --start-paused`).

| 묶음 | 역할 | topic |
| --- | --- | --- |
| 항상 | 관측 | `/camera/wrist/color/image_raw/compressed`(JPEG), `/camera/wrist/color/camera_info`, `/joint_states`, `/odom`, `/imu`, `/scan`, `/tf`, `/tf_static` |
| 항상 | 행동 | `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`, `/cmd_vel` |
| 항상 | 리더 | `/leader/joint_states` |
| `twin` | sim 관측 | `/twin/camera/wrist/color/image_raw`(rgb8 640×480, 15 Hz), `/twin/camera/wrist/color/camera_info`, `/twin/scan` |
| `parallel` | 비교 | `/twin/joint_states`, `/twin/error` (twin TF는 `/tf`에 있다) |

- 팔 명령은 engage 동안에만 나가므로, 명령이 있는 구간이 시연 구간이다.
- 이미지는 로봇이 JPEG로 압축한 topic만 받는다. raw나 depth를 Wi-Fi로 받으면 `/joint_states`가 밀린다.
- `twin`: Shadow mode(`twin/README.md`)를 실물 domain에서 먼저 띄운다(`$ISAAC_SIM_PYTHON sim/run_virtual.py scene --headless --shadow`). twin stamp는 sim timeline 시각(0부터)이라 실물 topic과는 bag 수신 시각으로 맞춘다. 녹화가 구독하므로 sim LiDAR도 렌더링해 Isaac 부하가 늘고, 영상은 압축 전 약 14 MB/s(시간당 약 50 GB)다.

## 게임패드 주행 (`gta_joy.py`)

RT = 전진, LT = 브레이크·후진, 왼쪽 스틱 X = 조향. `/joy` → `/cmd_vel`(TwistStamped).

```bash
teleop/teleop.sh          # 실물
teleop/teleop.sh virtual  # 가상 봇
```

- 최고 속도는 0.26 m/s, 1.82 rad/s다. `diff_drive_controller` 상한과 같다.
- 조향은 스틱 값의 제곱(부호 유지)이라 가운데 근처는 섬세하고 끝까지 밀면 최대다.
- 패드는 USB 또는 Bluetooth로 연결한다. 인식 확인: `ros2 run joy joy_enumerate_devices`에서 `GamePad`·`Mapped`가 `true`.
- Xbox One S 패드 + `game_controller_node` 실측: trigger는 놓으면 `0.0`, 끝까지 누르면 `-1.0`. 다른 패드면 `ros2 topic echo /joy`로 확인하고 parameter `axis_lt`·`axis_rt`·`trigger_rest`·`trigger_press`를 바꾼다(`scripts/gta_joy.py` 기본값).
