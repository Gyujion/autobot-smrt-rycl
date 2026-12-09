# sim

Isaac Sim 가상 봇(waffle-rmx52). 실물과 같은 ROS 2 스택(`ros_ws`의 `waffle_bringup`)을 그대로 쓰고, 실물의 하드웨어 자리(OpenCR 보드, 서보, IMU, LiDAR, D435)만 Isaac이 맡는다.

```mermaid
flowchart LR
    subgraph ISAAC["Isaac Sim (sim/run_virtual.py)"]
        PHYS["물리<br/>관절 · IMU"]
        OPENCR["waffle.vopencr<br/>가상 OpenCR (펌웨어 원본)"]
        SENS["waffle.sensors<br/>LiDAR · D435 · /clock"]
        PHYS <--> OPENCR
    end
    OPENCR <-->|"PTY /tmp/vopencr"| HW["waffle_bringup mode:=virtual<br/>ros2_control waffle_hardware"]
    HW <--> T1["/cmd_vel · /odom · /joint_states<br/>arm · gripper controller"]
    SENS --> T2["/scan · /camera/... · /clock"]
```

모든 명령은 레포 루트에서, ROS 2 Lyrical을 source한 셸에서 돌린다(extension이 rclpy를 쓴다).

```bash
source /opt/ros/lyrical/setup.bash
```

## 처음 한 번

1. 가상 OpenCR 빌드. ROBOTIS 펌웨어 원본을 PC에서 돌리는 라이브러리를 만든다. 결과 `sim/exts/waffle.vopencr/bin/libvopencr.so`는 git에 없으므로 clone마다 한 번 한다. 펌웨어 소스(`firmware/vendor/`)나 `firmware/waffle.patch`를 바꾸면 다시 한다.

   ```bash
   sim/exts/waffle.vopencr/native/build.sh
   ```

2. ROS 패키지 의존성과 빌드:

   ```bash
   sudo apt install ros-lyrical-dynamixel-sdk ros-lyrical-coin-d4-driver
   ```

   ```bash
   (cd ros_ws && colcon build)
   ```

3. Isaac Python 경로. Isaac Sim 설치 위치는 사람마다 다르므로 `ISAAC_SIM_PYTHON`에 자기 Isaac Python을 넣는다. `~/.bashrc`에 넣어 두면 매번 안 해도 된다. 아래 명령과 `twin/parallel_on_box.sh`가 이 변수를 쓴다.

   ```bash
   export ISAAC_SIM_PYTHON=<Isaac Sim venv>/bin/python
   ```

   pip로 설치한 venv면 `<venv>/bin/python`, standalone 설치면 `<설치 폴더>/python.sh`다.

이 레포는 Isaac Sim 6.2.0(pip, Python 3.12)에서 만들고 확인했다. 다른 버전에서는 확인하지 않았다(아래 "Isaac Sim 버전").

## 가상 봇 띄우기

터미널 1, Isaac. GUI, 기본 로봇 `waffle`, 기본 씬 `scene`(바닥 + 경기장):

```bash
$ISAAC_SIM_PYTHON sim/run_virtual.py
```

상자 위 씬(바퀴가 떠 있음), 창 없이:

```bash
$ISAAC_SIM_PYTHON sim/run_virtual.py waffle on_the_box --headless
```

로그에 `[waffle.vopencr] board powered on`이 뜨고 약 8초 뒤 초록 `[vopencr] SIM READY`가 뜨면 펌웨어 부팅이 끝난 것이다. 그때 터미널 2에서 bringup을 띄운다:

```bash
source ros_ws/install/setup.bash && ros2 launch waffle_bringup robot.launch.py mode:=virtual
```

이제 실물과 같은 topic(`/cmd_vel`, `/odom`, `/joint_states`, `/scan`, `/camera/...`)과 controller가 뜬다. MoveIt은 `ros2 launch waffle_bringup move_group.launch.py`.

| `run_virtual.py` 인자 | 하는 일 |
| --- | --- |
| `[robot]` | `sim/waffle/` 안의 로봇 이름(`waffle` 기본, `waffle_spring`) 또는 `.usda` 경로. 씬의 `waffle/waffle.usda`를 session layer에서만 바꿔 끼우므로 씬 파일은 그대로다. 이름 하나만 주고 그게 로봇이 아니면 씬으로 본다(`run_virtual.py sim/pick_paper.usda`) |
| `[scene]` | `sim/` 안의 씬 이름(`scene` 기본, `on_the_box`) 또는 `.usda` 경로 |
| `--headless` | 창 없이. 뷰포트를 그리지 않는다 |
| `--fast` | 실시간 상한을 끈다(데이터 수집) |
| `--command-delay 0.025` | 서보 명령을 늦춘다. 실물 bringup이 Pi에서 돌 때의 Wi-Fi·Pi 경로 지연 흉내 |
| `--shadow` | 가상 OpenCR 없이 실물 상태를 따라간다(`twin/README.md`) |

### 시간과 속도

- 가상 봇은 Isaac 물리 시간으로 돈다. 물리 200 Hz, 가상 OpenCR 펌웨어, `/clock`, 센서 stamp가 모두 물리 시간이다.
- `mode:=virtual` bringup은 `use_sim_time`이다. 거기에 붙이는 노드(MoveIt, 직접 만든 노드, `ros2 bag record`)도 `use_sim_time:=true`로 띄운다. 안 그러면 stamp와 시간 계산이 어긋난다.
- GUI나 카메라 렌더링 때문에 Isaac이 실시간보다 느려도 로봇 쪽 타이밍은 맞는다. 느려진 만큼 전체가 천천히 돌 뿐이다. 실제 속도는 10초마다 찍히는 `real-time factor`로 본다.
- LiDAR와 카메라는 누가 구독할 때만 렌더링한다. 카메라를 구독하면 실시간보다 느려질 수 있다.

### 같은 PC에서 둘 이상 띄울 때

가상 봇은 ROS domain과 PTY `/tmp/vopencr`를 쓴다. 한 PC에서 하나만 띄운다. `sim/checks/`와 `teleop/sim/run_sim.py`도 같은 port를 쓰므로 같이 돌리지 않는다.

## 씬

| 파일 | 내용 |
| --- | --- |
| `scene.usda` | 교실 HDRI와 바닥, 로봇. 물리 200 Hz |
| `on_the_box.usda` | `scene.usda` + 몸체만 받치는 상자(0.30 × 0.20 × 0.10 m). 바퀴 시험, Parallel mode |
| `assets/` | 미로, 선반, 퍽, HDRI, 텍스처 |
| `waffle/waffle.usda` | robot asset. `build_robot.py`가 만들므로 직접 고치지 않는다. 이름 붙은 자세만 `waffle/payloads/poses.usda`에서 고친다 |

## robot asset 다시 만들기

`model/waffle.urdf`, 물리값(`build_robot.py` 상단 상수), 센서 설정을 바꾼 뒤:

```bash
$ISAAC_SIM_PYTHON sim/build_robot.py
```

URDF를 바꿨으면 ROS 쪽도 다시 빌드한다(`waffle_description`이 같은 `model/waffle.urdf`를 설치한다):

```bash
(cd ros_ws && colcon build --packages-select waffle_description waffle_bringup)
```

## 동작 점검 (`checks/`)

ROS 스택 없이 가상 OpenCR에 직접 붙는다. 각 1–3분, 한 번에 하나만 돌린다.

| 명령 | 확인하는 것 |
| --- | --- |
| `$ISAAC_SIM_PYTHON sim/checks/wheels.py` | 팔을 움직일 때 제자리 유지, 0.1 m/s 응답과 3초 주행 거리. `LIFT=1`: 바퀴 띄움 |
| `$ISAAC_SIM_PYTHON sim/checks/grasp.py` | 3 cm 큐브를 잡아 들고 5초 유지. `CUBE_FRICTION=0.3`처럼 마찰을 바꿀 수 있다 |
| `$ISAAC_SIM_PYTHON sim/checks/camera_board.py` | 두 카메라 앞에 체커보드를 놓고, 찾은 꼭짓점과 `camera_info` K로 투영한 위치의 차이 (2 px 안이면 OK, 2026-12-03 Pi 1.4 px, D435 0.7 px). ROS를 쓰니 `ROS_DOMAIN_ID`를 실물과 다르게 |
| `$ISAAC_SIM_PYTHON sim/checks/arm_hold.py` | stow와 수평 자세를 위·아래에서 접근해 유지할 때 관절 오차와 전류 |
| `$ISAAC_SIM_PYTHON sim/checks/board.py` | Stop → Play 뒤 목표 자세·바퀴 encoder 유지, torque off/on |

## Extension (`sim/exts/`)

`run_virtual.py`가 `sim/exts/`를 extension 경로에 넣고 켜므로 보통은 따로 다룰 일이 없다.

| extension | 하는 일 |
| --- | --- |
| `waffle.vopencr` | 가상 OpenCR. ROBOTIS 펌웨어 원본(`firmware/vendor/`에 `firmware/waffle.patch` 적용, 실물과 같은 소스)을 PC용 HAL 위에서 돌리고, Isaac 물리를 서보·IMU로 쓴다. bringup은 PTY `/tmp/vopencr`에 실물 보드처럼 붙는다 |
| `waffle.sensors` | LiDAR(`/scan`), D435(`/camera/wrist/color/...`, `/camera/wrist/aligned_depth_to_color/...`), `/clock` |
| `waffle.shadow` | Shadow mode: 실물 `/joint_states`·`/odom`을 asset에 써 넣는다(`twin/README.md`) |

### GUI에서 직접 켜기

Isaac Sim을 ROS 2 Lyrical을 source한 셸에서 띄운다. Window > Extensions에서 레포의 `sim/exts/` 폴더를 경로에 추가하고 "Waffle virtual OpenCR", "Waffle sensor drivers"를 켠 뒤 씬(`sim/scene.usda` 등)을 열고 Play한다. 자기 씬에 로봇을 넣을 때는 `sim/waffle/waffle.usda`를 reference로 넣는다.

### 물리 없이 가상 OpenCR만

Isaac 없이 펌웨어와 ROS 연결만 볼 때. 서보가 setpoint를 바로 따라가고, 펌웨어는 실제 시계로 돌며 `/clock`이 없다.

```bash
(cd sim/exts/waffle.vopencr && python3 -m waffle.vopencr.native --port /tmp/vopencr)
```

이때 bringup은 `use_sim_time:=false`:

```bash
ros2 launch waffle_bringup robot.launch.py mode:=virtual use_sim_time:=false
```

펌웨어 계약 테스트:

```bash
python3 sim/exts/waffle.vopencr/tests/test_contract.py
```

### 설정 키 (carb settings)

| 키 | 기본 | 뜻 |
| --- | --- | --- |
| `/exts/waffle.vopencr/port` | `/tmp/vopencr` | PTY 경로. 바꾸면 bringup에 `opencr_port:=`로 같은 경로를 준다 |
| `/exts/waffle.vopencr/command_delay_s` | 0 | 서보 명령 지연(`run_virtual.py --command-delay`) |
| `/exts/waffle.sensors/namespace` | 없음 | 센서 topic 앞에 붙임(Shadow mode는 `/twin`) |

가상 OpenCR의 물리 모델 값(팔 기어 마찰, 바퀴 속도 PI)은 `sim/exts/waffle.vopencr/waffle/vopencr/extension.py` 상단 상수에 근거와 함께 있다.

## Isaac Sim 버전

만들고 확인한 버전은 6.2.0이다. 같은 버전을 권한다.

- extension과 스크립트가 `isaacsim.core.experimental`, `isaacsim.sensors.experimental.rtx` 같은 experimental API를 쓴다. experimental API는 마이너 버전 사이에도 바뀔 수 있다.
- `sim/waffle/` robot asset은 6.2.0의 URDF importer와 asset transformer로 만들었다.
- 6.1.x에서 돌아가는지는 확인하지 않았다. 6.1.x를 쓰면 `sim/checks/` 네 개를 먼저 돌려 보고, 에러나 결과 차이가 나면 6.2.0으로 맞춘다.
