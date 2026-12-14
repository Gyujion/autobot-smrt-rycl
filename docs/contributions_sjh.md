autobot(VLA 분리수거 팀 프로젝트)에서 내가 맡은 일을 항목별로 모았다. 팀 레포 `autobot-smrt-rycl`에 커밋 135개(팀 최다), 머지된 PR 30개. 역할은 Isaac Sim, RL, IL이었고, 그 중심은 실물과 같은 코드로 도는 가상 봇과 digital twin이다. 실물 bringup·Nav2도 함께 손댔다. 상세는 autobot, index의 각 보고서에 있다.

## 1. 시뮬레이션과 digital twin

가상 봇은 개인 프로젝트 virtual-waffle-rmx52, index에서 만들어 팀 레포에 들여왔다. 목표는 "VLA 학습 데이터와 배포 전 평가를 믿고 맡길 수 있는 가상 봇"이다. 흐름은 가상 봇에서 digital twin까지의 흐름 한 장에 있다.

```mermaid
flowchart LR
  A["가상 보드화<br/>OpenCR 경계에서 실물과 가상을 가름"] --> B["가상 모델<br/>형상·물리·센서를 실측에 맞춤"]
  B --> C["Digital twin<br/>실물과 sim을 실시간으로 비교"]
  C -. "차이 발견 → 다시 측정·보정" .-> B
```

### 1.1 가상 보드화: 실물과 같은 코드

- **경계를 OpenCR 한 장에 그었다.** Pi 쪽 코드(bringup, ros2_control plugin, DynamixelSDK)는 실물과 한 줄도 다르지 않다. `mode:=virtual`일 때 USB 대신 PTY `/tmp/vopencr`에 붙을 뿐이다.
- OpenCR 펌웨어는 ROBOTIS 원본을 PC에서 컴파일하고, HAL만 Isaac에 연결했다(USB → PTY, 서보 버스 → control table, SPI → IMU register). 펌웨어를 다시 쓰지 않으니 부팅 8.3 s, heartbeat 500 ms 같은 타이밍이 저절로 같다.
- 펌웨어 수정은 `waffle.patch` 하나로 실물 `flash.sh`와 가상 `build.sh`에 같이 들어간다(100 Hz 제어 루프 패치, IMU offset).
- 센서는 Lyrical `rclpy`로 직접 publish한다. Isaac 기본 ROS bridge는 Humble/Jazzy라 distro ABI가 섞이기 때문이다.
- URDF·SRDF 하나를 ROS와 Isaac이 같이 쓰고, layered USD(형상·재질·물리·센서)로 빌드한다. 로봇 물리는 robot asset에만 두어 scene이 바뀌어도 로봇은 같다.

### 1.2 가상 모델: 실측으로 맞추기

**원칙: PhysX에는 강체와 PD drive만 맡기고, 서보 고유의 동작은 가상 OpenCR(Kit extension `waffle.vopencr`)이 torque로 계산해 넣는다.** PhysX 파라미터 이름(friction, maxForce)을 실물 의미로 믿지 않고 probe로 확인했다. 선택한 모델 전체는 virtual-waffle-rmx52, 모델 선정표.

| 영역 | 넣은 모델 | 실물 / sim |
| --- | --- | --- |
| 팔 강성·상한 | XM430 datasheet로 stiffness·damping·maxForce 유도 | 19.4 / 18.9 Nm/rad |
| 팔 응답 | damping·armature를 raw step에 fit | peak 0.224 / 0.225 s |
| 기어 마찰 | 방향별 마찰 $c + k\lvert\tau_g\rvert$ (back-drive·lift 분리) | stow 처짐 joint2 0.95 / 1.19° |
| 서보 전류 | $I = \tau / K_t$ | 1.79 / 1.78 Nm/A |
| 그리퍼 | 크랭크–손가락 이격 2.4 mm | 30 mm 블록 2.81 / 3.1 mm |
| 바퀴 | 서보 velocity PI(I는 조건부 적분), multi-turn 엔코더 누적, 2 mm 원판 collider | 실효 간격 0.287 / 0.288 m |
| 카메라 | calibration intrinsics, 고정 지연, depth noise $\sigma = k z^2$ | D435 지연 97 / 100 ms, Pi 50 / 50 ms, depth 0.6 mm 안 |

- **측정 도구를 먼저 만들었다.** `measure/run.py`가 같은 고정 구간(정지, step, sweep, 바퀴 step, 회전)을 실물과 sim에 똑같이 돌리고, `analyze.py`가 같은 지표(지연, overshoot, 처짐, 마찰)를 뽑는다. 이후 수정은 표의 한 칸 변화로 확인했다.
- **시간을 물리보다 먼저 봤다.** 10개 문제 중 4개가 시간 문제였다. sim이 실시간의 0.5배로 돌아 팔이 두 배 느려 보였고(로봇 쪽 전체를 `/clock`으로 묶어 해결), JTC 1점 궤적 재시작이 PhysX NaN 발산을 일으켰다(`interpolate_from_desired_state: true`, 고주파 rms 0.063 → 0.0012 rad). 실물 제어 루프도 40 Hz → 99.4 Hz로 올렸다.
- 문제·해결 전체는 virtual-waffle-rmx52, 가상 봇·digital twin 회고.

### 1.3 Digital twin: Shadow·Parallel mode

실물(Pi, domain 8)과 가상 봇(PC, 별도 domain)을 띄우고, `twin/parallel.py`가 rclpy context 두 개로 양쪽에 붙어 header stamp로 맞춰 비교한다. 개념은 Digital Twin과 Shadow·Parallel mode.

| 모드 | 방향 | 쓰임 |
| --- | --- | --- |
| Shadow | 실물 → sim (자세를 덮어씀) | sim 센서·환경 확인 (`/scan` 겹쳐 보기) |
| Parallel | 같은 명령 → 양쪽 (fan-out) | sim-to-real gap 실시간 측정, 이상 감지 |

- **fan-out:** 실물 JTC reference를 중계하던 경로는 40–60 ms 늦었다. 같은 명령을 두 로봇에 동시에 보내도록 바꿔 지연 0–20 ms, step rms 0.77 → 0.32°.
- **Parallel이 실물 버그를 찾았다.** 첫 시험에서 실물 바퀴가 1.80 rad/s 이상에서 멈추는 것(Velocity Limit)을 발견해 실물 속도 상한을 고쳤다.
- **바닥 Parallel:** sim은 빈 바닥 `sim/floor.usda`에서 달리고(벽 충돌이 모델 오차를 덮지 않게), 몸체 회전은 odom이 아니라 IMU yaw rate(`gyro_z`)로 비교한다. 여기서 sim이 회전을 5–7 % 덜 하는 것을 찾았다. Nav2 bag의 `/cmd_vel` 246 s를 sim에 replay해 I 0.1 / 0.3 / 0.5를 비교하고 바퀴 I항을 0.5로 고쳤다(회전/명령 0.912 → 0.970, 실물 0.983). 도구는 `twin/parallel_on_box.sh --floor`, `twin/foxglove_floor.json`.
- scene은 `SCENE`으로 고른다(`on_the_box` = 상자 위에 고정한 로봇, 바닥 등).
- twin의 역할은 **model 검증 도구**다. 학습에 쓰는 것은 실물과 연결되지 않은 model 하나이고, Shadow·Parallel은 그 model이 실물과 얼마나 같은지 재는 측정 도구다.

### 1.4 autobot 과제에 맞춘 sim

팀 레포에 들여온 뒤 분리수거 과제와 실물 VLA 데이터에 맞춰 더한 것.

- **hidden arm sag:** 실물 팔은 중력으로 링크가 서보 목표보다 처지는데, 엔코더는 그것을 못 본다. 가상 OpenCR에 같은 처짐을 넣고(`run_virtual --arm-sag 0.0548 0.0513`, 실물 pa09 값), bringup 쪽 보상(`sag_fit`)과 짝을 맞췄다. 손목 D435의 바닥면 fit 9자세로 검증: 실물 1.0 mm rms, sim 0.6–1.4 mm.
- **joint limit:** joint3 하한 −1.08 rad, joint3·joint4를 teleop 범위로 넓히고 robot physics를 다시 빌드했다.
- **에셋과 scene:** coke can 2개, 초코에몽·말차 carton, PET bottle(투명 재질, 라벨 없는 변형, convex 5조각 collision), 분리수거함 3종(tag36h11 ID 30/31/32)을 경기장 도면대로 배치했다.
- **물체 물리:** carton soft contact(실물 찌그러짐에 맞춤), 손가락 visual mesh에서 만든 collider와 손가락끼리 충돌 제거, 마찰 재질, 팔 마찰이 servo 쪽을 잡아 lift 미끄럼 0.
- **카메라를 실물 프레임에 맞춤:** Pi camera prim·intrinsics, 뒤집힌 장착, D435 mount 27.9°, 카메라별 지연, 실물처럼 compressed image publish(best effort, keep last 1). D435 컬러 색·화이트밸런스·chroma noise, 속도에 따른 motion blur 곡선, carpet texture, 물체 재질을 실물 사진과 비교해 맞췄다.
- **수집 속도:** 카메라를 자체 render rate로 돌리고, 수집 tick 하한이 GPU render라는 것과 이미지 라벨이 한 tick 밀리는 문제를 frame stamp 동기화로 정리했다.
- 근거: autobot, 시뮬 이미지·교사 실측 맞춤 비교 보고서 (2026-12-09), autobot, Isaac Sim 수집 속도·이미지 라벨 분석 (2026-12-10).

### 1.5 도달점과 남은 것

| 영역 | 실물 / sim 차이 |
| --- | --- |
| 팔 정지 (손목 D435 후) | joint3 0.04–0.26°, 그리퍼 끝 1–2 mm |
| 팔 명령 지연 (Parallel) | 0–20 ms, step rms 0.32° |
| 리더암 teleop | rms 0.28° |
| LiDAR 거리 | 1–2 mm |
| 카메라 투영 | 렌더 대 `camera_info` 0.7–1.4 px, extrinsic 약 6 mm·1° |
| 바닥 주행 (Nav2 replay) | 회전/명령 0.983 / 0.970, 전진 0.983 / 0.979 |

남은 것: 쥐는 힘(저울), 무른 물체 compliance, I 0.5로 실물 바닥 Parallel 재확인, 1 m/s² 이상 가감속.

## 2. VLA 데이터 파이프라인

- 실측: SO-101 leader teleop으로 SmolVLA용 pick episode 녹화, episode 자동 판정, wrist image 없으면 녹화 거부.
- 시뮬 자동 교사: carton → 다물체 teacher, 보이는 reach 전체 샘플링, 매끄러운 연속 pick 동작, 누운 물체 pitch·roll, 손가락 뿌리 기준 충돌 검사. closed-form arm IK로 planner 가속.
- 시뮬 데이터셋 planner·collector·converter, chunk 녹화와 부분 episode 정리. v4 1,500개 → v5 → v7 1,989개.
- 기록: autobot, 시뮬 데이터셋 계획, autobot, 실측·시뮬 접근 데이터셋 비교 보고서 (2026-12-07), autobot, 시뮬 데이터셋 v4 수집 복기 (2026-12-08).

## 3. 학습과 평가

- SmolVLA 시뮬 종이팩 v1 평가 → autobot, SmolVLA 시뮬 종이팩 v1 평가 보고서 (2026-12-05).
- mix v7(실측 857 + 시뮬 1,989, 30k update): 실측 hold-out 손끝 오차 중앙값 11.2 mm, 시뮬 closed-loop 성공률 54 %. 평가 코드의 관절 기준 버그를 찾아 처음 결과(16~22 %)를 버렸다 → autobot, mix v7 학습 평가 보고서 (2026-12-10).
- VLM 다중 물체 인식(SmolVLM2-500M LoRA): 사진 한 장에서 종류·자세·위치 정답률 v3 8 % → v7 94 %(dev), test 95.5 %. 로봇 확인은 아직 → autobot, VLM 다중 물체 LoRA 버전 비교 보고서 (2026-12-11).

## 4. 실물 bringup과 카메라

- 기반: waffle-rmx52 ROS 패키지, robot model, OpenCR firmware를 팀 레포에 올렸다. `ros_ws` start/stop 스크립트와 공용 Fast DDS profile, 루트 README의 getting-started 가이드.
- teleop 단일 launcher(Xbox gamepad, SO-101 leader), bag 녹화 `record.sh`.
- Pi camera: `camera_ros` vendor, rgb8 publish, calibration 적용, 전체 FOV, 뒤집힌 장착 보정, `picam:=true`일 때만 기동, libcamera 0.2 빌드 수정.
- D435: color JPEG 품질 60, 이미지 topic을 best effort·keep last 1로 바꿔 Wi-Fi 부하를 줄였다. mount pitch 27.9° 실측 반영.
- 바닥 wheel radius·yaw 보정, controller_manager 50 Hz, stow 조기 종료, bringup topic 점검을 한 창에서.
- 팔: hidden arm sag 보상(`sag_fit` flag, 기본 off), joint3·joint4 limit을 teleop 범위로 확장, gripper를 limit 바로 아래 0.0225로 연다.

## 5. Navigation

- Cartographer mapping 패키지와 lab map, 장애물 유지.
- 실물 Nav2 튜닝: bag을 회차마다 분석해 Wi-Fi stale `cmd_vel`·BT timeout, MPPI PathAngleCritic, 좁은 통로 차단을 고쳤다. 디버그 bag recorder 스크립트. 마지막으로 lattice planner + rotation shim RPP (PR #64). 기록은 autobot, Nav2 실물 주행 튜닝.

## 6. 통합

- mission: PICK을 그리퍼 연 ready pose에서 시작, SRDF look pose를 시뮬에서 맞춘 wrist view로.
- manipulation: gripper 전류로 잡음 판정, policy 대기 중 worker log 무시.
- 시뮬 board ready 신호, run마다 robot asset 선택, 최종 보고서 skeleton.
