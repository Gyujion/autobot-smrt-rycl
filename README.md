# autobot-smrt-rycl
PA_1기 AUTOBOT 재활용쓰레기 분류 프로젝트

로봇은 waffle-rmx52(TurtleBot3 Waffle Pi + OpenMANIPULATOR-X / RMX52)다. ROS 2 Lyrical 기준이다.

## 프로젝트 3 제출 · 결과 바로가기

**미션**: 경기장 바닥에 무작위로(세움 · 누움) 놓인 캔 · PET · 종이팩 3개를 찾아, AprilTag 로 확인한 같은 종류의 수거함 칸에 넣는다. VLM(SmolVLM2 + LoRA) 이 대상을 고르고, 손목 D435 로 3D 위치를 구하고, SLAM 지도 위 Nav2 로 이동하고, **접근은 VLA(SmolVLA)** 가, 집기 · 놓기는 기존 제어가 맡고, 놓은 뒤 새 영상으로 배치를 확인한다.

**시연 커밋**: `main` [`1165fc7`](https://github.com/Gyujion/autobot-smrt-rycl/commit/1165fc7) (2026-12-13 16:54). 이후 커밋은 문서 · 주석만 바뀜.

| 보고 싶은 것 | 가는 곳 |
| --- | --- |
| **시연 영상** | [팀 노션](https://app.notion.com/p/teamsparta/4342dc3ef5148032bddfebddf9136bd5) |
| **bag 원본(로그 · 모델 출력 · 영상 토픽)** | [Google Drive 공유 폴더](https://drive.google.com/drive/folders/13-qExwIWFuyUwP6GUD_cFA_KMZOjWZCG), 폴더 이름 = 회차 ID |
| **최종 리포트**(발제 평가표 1~10 순서, 지표 · 실패 분석) | [`docs/submission/report.md`](docs/submission/report.md) |
| 회차별 결과표(전체 공정 · VLM 단위 · 3D · SLAM · 장애물 · VLA · 배치) | [`docs/submission/results.md`](docs/submission/results.md) |
| 미션 명세서(v1 → v2 변경 이력) | [`docs/submission/mission_spec.md`](docs/submission/mission_spec.md) |
| 실행 · 정지 · 초기화 방법 | [`docs/submission/run.md`](docs/submission/run.md) |
| bag 재현(선택 · 보류, VLA 전송 · 거부, 배치 판정 재계산) | [`docs/submission/replay.md`](docs/submission/replay.md), 도구 `ros_ws/src/mission/scripts/replay_check.py` |
| 개인 기여 | [심규진](docs/contributions_심규진.md) · [김혜민](docs/contributions_김혜민.md) · [sjh](docs/contributions_sjh.md) · [정수용](docs/contributions_suyong.md) |
| 날짜별 작업 기록 · VLA 단독 시험(거부 근거) | [`docs/reports/`](docs/reports/) · [`docs/experiments.md`](docs/experiments.md) |
| 미션 상태머신 코드 | [`ros_ws/src/mission/scripts/mission_fsm.py`](ros_ws/src/mission/scripts/mission_fsm.py) (상태 설명은 파일 맨 위) |

결과 요약(명세 v2, 실물): 전체 공정 평가 3 회 자율 성공 0 (미확인 2 · 실패 1, 9개 물품 모두 지정 칸, 사람 개입 0), 사이클 타임 평균 408 s, 3D 위치 오차 평균 47 mm, 배치 오차 평균 113 mm, VLM 단위 시험 정상 3/3 · 모호 1/3 · 부재 3/3, 장애물 정지 · 재계획 · 우회 2/2, SLAM 지도 vs 실측 10 · 30 mm. 자세한 수치와 원인은 리포트.

실물 미션 한 회차 실행(자세히는 [`run.md`](docs/submission/run.md)):

```bash
ssh -t agumon.local 'bash -ic "cd ~/git/autobot-smrt-rycl/ros_ws && ./start.sh odom_tf:=false"'
```

```bash
cd ros_ws && source install/setup.bash && ros2 launch waffle_mission run.launch.py mode:=real
```

chat 창에 `clean all` 을 입력하면 시작, 멈출 때는 launch 터미널 Ctrl+C. bag 은 `~/autobot_data/bags/<시각>_real_nav` 에 남는다.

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

미션 전체 연결(통합 브랜치)과 남은 일: `docs/integration.md`.
