# 통합 (feat/integration)

플로우차트(`recycling_robot_architecture.drawio`, 12-02)의 노드 · 토픽 · Mission FSM 을 전부 구현하고 연결한 브랜치.
develop 에서 땄다. **돌아가는 것과 실물에서 쓸 수 있는 것은 다르다**: 아래 "남은 일" 이 쓸 수 있게 만드는 목록이다.

<br>

## 돌려 보기

```bash
source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```
```bash
python3 ros_ws/src/mission/scripts/check_fsm.py
```
```bash
ros2 launch waffle_mission mission.launch.py fake:=all
```
```bash
ros2 run waffle_mission chat.py
```
```bash
ros2 run waffle_mission dashboard.py
```

| `fake:=` | 띄우는 것 | 필요한 것 |
|---|---|---|
| `all` | mission_fsm + fake_servers (Nav2 · spin · TF · /odom · /scan · 물체 3 개 · inspect · pick · 팔 전부 가짜) | 없음 |
| `ai` | mission_fsm + fake_servers `--no-nav` (후보 · recycling_pose · inspect · pick 만 가짜) | robot.launch.py + nav2.launch.py (실물 또는 Isaac) |
| `none` | mission_fsm + recycling_localizer + vlm_node + vla_node | 위 + VLM venv(`vlm_python:=`) + VLA venv · 체크포인트(`vla_python:=` `vla_policy:=`) |

<br>

## 플로우차트 대조 (검증 결과)

`check_fsm.py` 4 에피소드 통과, `fake:=none` 으로 띄워 `ros2 topic info -v` 로 QoS 확인.

### 노드 · 토픽 (ROS nodes and topics 페이지)

| 플로우차트 | 구현 | 결과 |
|---|---|---|
| recycling_localizer: depth + camera_info, TF → `/perception/recycling_pose`, `/perception/recycling_candidates` | `perception/scripts/recycling_localizer.py` | 일치. `/map` 도 구독(벽 근처 후보 제거) |
| vlm_node: server `/perception/inspect`, 손목 컬러 구독 | `perception/scripts/vlm_node.py` (+ `vlm_worker.py`, venv) | 일치. **전방 카메라 구독 없음** (D435 가 주 카메라라는 메모대로) |
| vla_node: server `/manipulation/pick`, 손목 컬러 · `/joint_states` → arm · gripper `joint_trajectory` | `manipulation/scripts/vla_node.py` (+ `vla_worker.py`, venv) | 일치. **전방 카메라 구독 없음** (학습 데이터가 손목 한 대) |
| mission_fsm: client navigate_to_pose · inspect · pick, pub `/initialpose` `/mission/state` `/mission/fault` `/cmd_vel`, sub candidates · recycling_pose · `/joint_states` | `mission/scripts/mission_fsm.py` | 일치. 팔 프리셋은 `joint_trajectory` 토픽 대신 **`follow_joint_trajectory` 액션** (도착을 알 수 있어서). `/joint_states` effort 구독 없음 (잡기 판정은 vla_node 가 그리퍼 위치로) |
| `/cmd_vel` 은 FSM 의 APPROACH 만 | APPROACH · DOCK · UNDOCK | 수거함 도킹 계획(12-04)으로 추가 |
| (없음) | `/mission/command` · `/mission/answer` 서비스, `/mission/ask` 토픽, Nav2 `spin` 액션 | CONFIRM 문구(`/mission/ask` · `/mission/answer`)대로 추가. SCAN 의 제자리 회전 = spin |

QoS: `docs/qos.md` 의 모든 토픽이 발행 · 구독 양쪽에서 표와 같다 (`/perception/*` RELIABLE last 1 VOLATILE, `/mission/state` · `/mission/ask`
TRANSIENT_LOCAL last 1, `/mission/fault` TRANSIENT_LOCAL last 10, `/cmd_vel` · `/initialpose` RELIABLE last 1, depth · `/scan` 구독 BEST_EFFORT).

### 상태 전이 (Mission FSM 페이지)

| 플로우차트 전이 | 구현 |
|---|---|
| INIT → PATROL (점검 통과, 지시 확정) | 지시는 됨 (키워드 파서, VLM 대신: 12-04 결정). 시작 점검: `/scan` · `/odom` · `/joint_states` · 후보 수신, TF(AMCL), Nav2 · 팔 · inspect 서버, 실패 시 START_CHECK 후 INIT (12-05). **배터리 없음** (전압 토픽 없음) |
| PATROL → SCAN (도착) · → GOTO_OBJECT (주행 중 후보, Nav2 취소) | 일치 |
| PATROL Nav 실패 → FAULT → 계속 탐색? (웨이포인트 건너뜀) | 일치 (이번에 SCAN → 다음 웨이포인트로 고침) |
| SCAN → GOTO_OBJECT · 계속 탐색? → PATROL(k+1) / RETURN_HOME, 3 개 확인이면 바로 종료 판정 | 일치. 종료 판정 = picked + skipped (12-06: PICK · APPROACH 실패는 blacklisted 로 안 셈) |
| GOTO_OBJECT → INSPECT · Nav 실패 → FAULT → 후보 blacklist → SCAN | 일치 (blacklist = `blacklisted`). 정지 거리 **0.30 m**(12-08, 시연 첫 프레임 구도), 이미 0.40 m 안이면 이동 없이 회전만 (도면 0.35: 12-08 부터 관측 자세 = x 자세, 범퍼 앞 0~0.54 m 를 봄) |
| INSPECT → CONFIRM / REINSPECT (확률 < 0.7) / SCAN (없음 → ignored, 지시 외 → skipped) | 12-08: VLM 은 "What is this object?" → "The object is a …" 뒤 종류(can · bottle · carton) 점수, 1·2 등 차 < 0.2 면 모름 → REINSPECT. **없음은 VLM 이 아니라 깊이(후보)로**(팀 규칙): VLM 으로 ignored 안 함. 실물 시연 첫 프레임 150 장 top1 0.91, margin 0.2 정확 0.80 · 모름 0.19 · 틀림 0.01 |
| REINSPECT (look 자세) → CONFIRM / SCAN / FAULT(UNKNOWN_OBJECT) → SCAN | 일치 |
| CONFIRM → APPROACH (yes) · SCAN (no → skipped) · GOTO_OBJECT (redirect) · 다시 질문 (파싱 실패) | **redirect = no 와 같음** (이 물체 skipped, 남은 순서 그대로, 12-06 결정). 답 해석은 키워드 (`parse_answer`), 대기 중 T_prog 정지, 자동 승인 옵션 있음 |
| APPROACH → PICK, 막힘 → 5 s 대기 후 재개, 계속 막힘 → FAULT | 일치. 감시는 **D435 depth 대신 LiDAR 앞 12 cm**. 12-08: 팔 x 자세, `PICK_X` 0.18 m(실물 시연 FK 중앙값) |
| PICK → NAV_TO_BIN · 실패 → APPROACH (재시도 < 2, 팔 home) · 2 회 → FAULT(PICK_FAILED) → SCAN | 일치. **12-08: VLA 는 접근만**(팀 시연 v3 `docs/data/teleop_v3.md`: x 자세 → 잡기 직전, joint1..4, 지시문 "approach the {standing|lying} {can|bottle|carton}", 변환기가 시연 원문 pick up the {standing|lying} … 을 바꿔 학습). 그리퍼 닫기 · 잡기 판정(위치 · 전류) · 들기(carry)는 FSM `grasp()`. 명령 검사는 관절 한계 clamp 만 |
| NAV_TO_BIN → PLACE · 1 회 재시도 후 → PUT_DOWN | 일치 + 중간에 DOCK (수거함 앞 거리까지 직진) |
| PLACE → VERIFY_PLACE → 3 개 다 확인? → PATROL(k) / RETURN_HOME | 일치 + 중간에 UNDOCK (0.3 m 후진). **VERIFY 는 판정 없이 picked** |
| PUT_DOWN → 3 개 다 확인? → PATROL(k) | 일치 (이번에 SCAN → PATROL 로 고침) |
| RETURN_HOME → DONE (도착 · 실패 모두) | 일치 (stow 자세) |
| FAULT 상태 (정지, 팔 home, blacklist) | 별도 상태 없이 `/mission/fault` 발행 + 바로 다음 상태. 명령마다 새 회차(기억 비움, 12-06) |
| ESTOP (`/mission/estop`, 다이나믹셀 HW 에러), 재개 없음 | **없음**. 도중 정지 명령도 없음(12-06 뺌). 정지는 mission 터미널 Ctrl+C |
| WATCHDOG | `/scan` · `/odom` · `/joint_states` 2 s 끊김 → SENSOR_STALE → INIT: 주행 중이면 즉시, 그 밖의 상태는 그 상태가 끝나는 즉시 (12-06). T_prog 240 s → RETURN_HOME. **카메라 끊김, 배터리, HW 에러 없음** |
| 모든 상태 타임아웃 → FAULT(TIMEOUT_<STATE>) | Nav2 · APPROACH · DOCK · UNDOCK · PICK · VLM 호출(TIMEOUT_INSPECT → blacklisted)에만 |
| 기록: 회차 ID · 전이 사유를 `/mission/state` 에, 회차마다 bag | `/mission/state` 는 상태 이름만, bag 없음 |
| 이미 처리한 후보 0.15 m 안은 건너뜀 | 0.25 m (`SAME`, localizer 오차) |

<br>

## 남은 일 (쓸 수 있게 하려면)

### 모델 · 환경
- [ ] VLA: lerobot 0.7 venv (`vla/setup_env.sh`) 를 PC 에 만들고, 우리 데이터로 fine-tune 한 SmolVLA 체크포인트 준비 → `vla_python:=` `vla_policy:=`. `vla_worker.py` 는 아직 한 번도 못 돌렸다
- [ ] VLM: `vla/setup_vlm_env.sh` 로 `vla/.venv_vlm` 생성 → `vlm_python:=`
- [ ] VLM 편향: 빈 바닥 crop 에 can 0.93. "nothing" 판정을 depth(후보 유무)로 먼저 거르거나 프롬프트 · 라벨 다시
- [ ] VLA 지시문이 학습 데이터(teleop2lerobot `TASK_RE`)와 같은지, 체크포인트가 state/action 4 인지, upright/lying 높이 0.10 m 가 찌그러진 물체에도 맞는지 확인

### 실물 튜닝 (로봇 필요)
- [ ] 팔 프리셋 look · carry · place · place_can 은 계산값. 실물에서 티칭 후 `model/waffle.srdf`
- [ ] 그리퍼 영점: 닫힘이 −0.0174 로 읽혀 하한을 −0.018 로 넓혀 둠. 영점 확인 후 `vla_node.py` `CLOSED` 와 맞추기
- [ ] `PICK_X` 0.18(실물 확인), `STANDOFF` 0.30, `DOCK_RANGE` 0.371, `UNDOCK_M` 0.30, `STOP_RANGE` 0.12, `HOLD` 0.7 실측
- [ ] localizer `gripper_mask` (손목 영상에서 그리퍼가 가리는 영역) 실측
- [ ] E1(can) 수거함은 경기장 벽 옆이라 도킹 방향 · 위치 다시 (offset dock)

### 구현 안 된 플로우차트 항목
- [x] INIT 시작 점검 (12-05, 배터리 제외: 전압 토픽 없음)
- [ ] ESTOP: `/mission/estop` 구독, 다이나믹셀 HW 에러, 재개 없음
- [ ] WATCHDOG: 카메라 · `/joint_states` 끊김, 배터리 < V_low → RETURN_HOME
- [ ] VERIFY_PLACE: look 자세로 수거함 안을 D435 로 보고 성공 / 실패 / 미확인
- [ ] APPROACH 장애물 감시를 D435 depth 로 (목표 물체 제외, 바닥 +2 cm)
- [ ] 잡기 판정을 그리퍼 전류(effort)로: 하드웨어 인터페이스에 effort export 부터
- [ ] VLA 명령 검사: 속도 · 작업공간 (지금은 관절 한계 clamp 만), 위반 시 거부 · 로그
- [ ] 회차 ID · 전이 사유를 `/mission/state` 에, 회차마다 bag 기록
- [ ] 모든 상태 타임아웃 → FAULT(TIMEOUT_<STATE>)
- [ ] 수거함 도킹을 AprilTag 로 (apriltag_ros 미설치. 지금은 LiDAR 앞 거리)
- [ ] INIT "1 개만" 같은 수량 지시 (지금은 종류만)

### 시뮬 (Isaac)
- [ ] `sim/scene.usda` 에 수거함 E1–E3 (24.5 × 19.5 × 16 cm, 앞 2.5 cm 턱) 과 물체(can · 페트 · 종이팩) 넣기 → `fake:=ai` 로 전체 시나리오
- [ ] 씬의 `box_01–05` 가 다른 PC 경로를 가리킴

### 통신 · 성능 (Pi)
- [ ] Pi 에 50 Hz `update_rate` 와 이번 bringup 변경 반영 (Pi 는 develop 0e45167 + 수정 파일 5 개 상태)
- [ ] localizer 가 PC 에서 raw depth 를 Wi‑Fi 로 받음: Pi 에서 돌리거나 compressedDepth
- [ ] Pi CPU · 토픽 대역폭 · overrun 측정, 카메라 끄는 bringup 인자
- [ ] Wi‑Fi 전용 AP
- [ ] Nav2 composition (프로세스 수 줄이기)

### 도구
- [ ] dashboard 에 받은 명령(종류) 표시
