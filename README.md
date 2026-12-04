# autobot-smrt-rycl
PA_1기 AUTOBOT 재활용쓰레기 분류 프로젝트

로봇은 waffle-rmx52(TurtleBot3 Waffle Pi + OpenMANIPULATOR-X / RMX52)다. ROS 2 Lyrical 기준이다.

## 처음 쓰는 사람

1. clone 후 ROS 2 Lyrical을 source하고 워크스페이스를 빌드한다. 모든 명령은 레포 루트에서 돌린다.

   ```bash
   source /opt/ros/lyrical/setup.bash
   ```

   ```bash
   rosdep install --from-paths ros_ws/src --ignore-src -y --skip-keys="libcamera image_view"
   ```

   Pi camera 드라이버 `camera_ros`(0.7.0)는 `ros_ws/src/camera_ros`에 소스로 들어 있고 시스템 libcamera로 빌드한다. 그래서 `libcamera`는 rosdep에서 빼고(ROS 쪽 `ros-lyrical-libcamera`를 깔면 Pi에서 IPA가 `FATAL`로 죽는다) 시스템 헤더를 apt로 깐다. apt의 `ros-lyrical-camera-ros`는 깔지 않는다.

   ```bash
   sudo apt install libcamera-dev
   ```

   ```bash
   (cd ros_ws && colcon build)
   ```

2. 하고 싶은 일에 맞는 문서로 간다.

   | 하려는 일 | 볼 문서 |
   | --- | --- |
   | 실물 OpenCR에 펌웨어 올리기 | [`firmware/README.md`](firmware/README.md) |
   | Isaac Sim 가상 봇 띄우기 | `simulation` 브랜치의 `sim/README.md` |
   | teleop, digital twin | `simulation` 브랜치의 `teleop/README.md`, `twin/README.md` |

3. 로봇 스택 실행. 인자 없이 띄우면 실물(`mode:=hardware`)이다.

   ```bash
   ros_ws/start.sh
   ```

   | 실행 | 뜻 |
   | --- | --- |
   | `ros_ws/start.sh` | 실물 로봇 (기본값). Pi에서 실행 |
   | `ros_ws/start.sh mode:=virtual` | Isaac 가상 봇. PC에서 실행 |
   | `ros_ws/start.sh mode:=mock` | 하드웨어 없이 controller만 |

   `start.sh`는 팀 공통 Fast DDS 설정(`ros_ws/fastdds.xml`)을 켜고 bringup을 띄운다. ROS domain과 static peer는 각자 셸 설정을 따른다. 끌 때는 `ros_ws/stop.sh`. 이 머신에서 지금 셸의 `ROS_DOMAIN_ID`로 떠 있는 ROS 프로세스를 모두 정리하고 Fast DDS 공유 메모리(`/dev/shm`)의 남은 파일을 지운다. 다른 domain은 `STOP_DOMAIN=<번호> ros_ws/stop.sh`.

   MoveIt은 `ros2 launch waffle_bringup move_group.launch.py`로 따로 띄운다.

## 기본 구조

```text
autobot-smrt-rycl/
├── docs/
├── firmware/
├── model/
├── ros_ws/
│   └── src/
│       ├── bringup/
│       ├── description/
│       ├── interfaces/
│       ├── hardware/
│       ├── perception/
│       ├── navigation/
│       ├── manipulation/
│       └── mission/
├── README.md
└── .gitignore
```

- `docs/`: 아키텍처 및 설계 문서
- `firmware/`: OpenCR 펌웨어(ROBOTIS 원본 + `waffle.patch`)와 업로드 스크립트
- `model/`: 로봇 모델 원본(URDF, SRDF, mesh). ROS와 Isaac asset이 같이 쓴다
- `bringup/` (`waffle_bringup`): ros2_control controller, LiDAR·D435 드라이버, MoveIt 실행 구성
- `description/` (`waffle_description`): `model/`을 감싼 URDF와 ros2_control 정의
- `hardware/` (`waffle_hardware`): OpenCR 보드와 통신하는 ros2_control system
- `interfaces/`: 공통 메시지·서비스·액션
- `perception/`: 물체 위치 추정 및 분류
- `navigation/`: 지도·위치 추정·주행
- `manipulation/`: 집기·그리퍼·배출
- `mission/`: 미션 상태머신 및 전체 작업 흐름

`interfaces/`, `perception/`, `navigation/`, `manipulation/`, `mission/`은 아직 빈 폴더다.
