# 인계: 12-12 실물 · 시뮬 미션 (`fix/real-run-1212`)

`develop`(`cce4abe`) 위 브랜치 `fix/real-run-1212`. PR 은 아직 안 열었다(이 PC 에 `gh` 없음):
<https://github.com/Gyujion/autobot-smrt-rycl/compare/develop...fix/real-run-1212?expand=1>.
주행 설정의 앞선 인계는 [`nav_handoff_rpp_lattice.md`](nav_handoff_rpp_lattice.md)(Smac Lattice + rotation shim RPP). 이 문서는 그 뒤 실물 bag 으로 고친 것이다.

<br>

## 결과

| bag (`~/autobot_data/bags/`) | 커밋 | 결과 |
|---|---|---|
| `20261212_181342_real_nav` | 작업 트리(`c856eee` 와 같은 내용) | 캔 · PET · carton 모두 수거 -> DONE, 506 s |
| `20261212_192742_real_nav` | `1f07a55` | 수거함을 섞어 둔 배치(태그로 읽음)에서 셋 다 수거 -> DONE, 532 s |
| `20261212_184959_sim_mission_seed1` | 작업 트리 | 시뮬: PET PICK_FAILED 에서 멈춤(아래 "시뮬"), 제출용 아님 |

두 실물 bag 모두 카메라 영상은 없음(`bagall` 기본). VLM 이 판정에 쓴 사진은 `/perception/inspect_image` 에 있다: `bag_report.py <bag> --frames <bag>/inspect`.

<br>

## 실행

처음 한 번(새 launch 파일): `cd ros_ws && colcon build --symlink-install --packages-select waffle_mission && source install/setup.bash`

| 어디 | 명령 |
|---|---|
| Pi (실물) | `ros_ws/start.sh odom_tf:=false` (초록 `BRINGUP READY`) |
| PC (실물) | `ros2 launch waffle_mission run.launch.py mode:=real` |
| PC (시뮬) | `ros2 launch waffle_mission run.launch.py mode:=sim seed:=1` |

- `run.launch.py`: 앞 단계가 준비 로그를 내면 다음 단계(sim: Isaac `SIM READY` -> bringup `BRINGUP READY` -> Nav2 `Managed nodes are active` -> mission `waiting for an order`), 그다음 bag · dashboard 창 · chat 창. chat 에 `clean all`. 끌 때는 launch 터미널 Ctrl+C 한 번.
- 실물 mission 은 VLA 인자가 들어가 있다. `mission.launch.py fake:=none` 만 주면 `vla_node` 가 안 떠 PICK 이 `NO_VLA` 로 끝난다(bag `20261212_164519`).
- 시뮬은 domain 30 · `LOCALHOST`, 인지 · 집기는 가짜(`fake:=ai`), `auto_confirm:=true`, bag 은 카메라 토픽 제외.
- **`run.launch.py` 는 빌드와 동작 목록 생성까지만 확인했고 끝까지 띄워 보지 않았다.** 특히 dashboard · chat 창(gnome-terminal)이 launch 의 domain 설정을 이어받는지 볼 것.

<br>

## 주행 (`nav2_params.yaml`, `navigate_to_pose_no_spin.xml`)

| 항목 | 전 | 지금 | 이유 |
|---|---|---|---|
| BT `GoalReached`(계획 건너뛰기) | 0.15 m 안이면 건너뜀 | 경로가 있을 때만(`IsGoalNearby`) | 새 목표는 빈 `{path}` 로 시작: 로봇 0.15 m 안 목표가 계획 없이 FollowPath 로 가 "Goal was rejected by the action server" 8/8, FSM 이 물체를 blacklisted · NAV_STUCK (`163021`) |
| BT `NearGoalStraightThenTurn` + planner `TurnInPlace`(Smac 2D) | - | 0.5 m 안 새 목표: 방향 없이(AnyHeading) 가서 끝에서 제자리 회전 | lattice 가 가까운 목표에 Dubins 고리를 그림(0.24 m 에 167° · 0.65 m, `164519`). 회전을 lattice 로 계획하면 뒤 모서리 sweep 이 막혀 AnyHeading 이 엉뚱한 방향으로 '성공'(`171537`) |
| PathHandler `inversion_xy_tolerance` | 0.025 | 0.10 | 회전 지점은 이 거리 안이어야 지나감. 제자리 회전 중 3-6 cm 밀려 30 s 왕복, "Failed to make progress"(`164519`). 0.025 는 후진 구간용이었고 지금 후진 없음 |
| shim `rotate_to_heading_once` | false | true | 0.27 m 짧은 고리 경로(점이 모두 0.3 m 안)에서 shim(0.3 m 표본, 서쪽)과 RPP(0.2 m carrot, 남쪽)가 46 s 서로 반대로 돌림(`174217`) |

<br>

## 미션 (`mission_fsm.py`, `mission.launch.py`)

| 항목 | 전 | 지금 | 이유 |
|---|---|---|---|
| `LYING_TOL` | 12° | 40° | 사용자: 캔 · PET · carton 모두 12-40° 어긋나도 잡힘. GOTO 회전만 · CONFIRM realign · reorient 판정이 다 이 값 |
| reorient `--min-deg` | 45 | 40 | FSM 기준과 맞춤(carton 만, 축 방향 자리가 막혀 옆에서 들어왔을 때) |
| `standoff` 자리 검사 | 아무 방향이나 들어가면 통과(`fits`) | 실제로 설 방향 h 로 검사(`free(x, y, h)`) | -73° 로는 뒤가 캔에 닿는 자리를 골라 GridBased 실패 -> AnyHeading 이 176° 로 세우고 '성공' -> carton 이 시야 밖(`171537`) |
| APPROACH 물체 놓침 | 0 속도로 기다림 | 기억한 자리가 정면 15° 밖이면 그쪽으로 회전(`turn_clear` 확인, 2 s 간격) | 위 경우 21 s 0 속도 -> APPROACH_TIMEOUT -> blacklisted |
| FSM 직접 주행 출력 | `/cmd_vel` | `/cmd_vel_smoothed`(collision_monitor 입력, `--cmd-vel`) | 옆 도킹 중 동적 장애물에 못 멈춤(정면 3 cm 만 봄). 이제 FootprintApproach(1 s 앞 footprint)로 감속 · 정지. 통로는 칸막이와 3 cm 라 피할 자리는 없음: 멈추고 기존 재시도 |
| 옆 도킹 막힘 감지 | 정면 3 cm 또는 timeout(약 21 s) | + 3 s 동안 odom 1 cm 미만이면 `blocked`(`stuck_for`) | collision_monitor 가 잡고 있을 때 바로 "3 s 기다림 -> 준비 위치로 빠짐 -> 재시도" |
| INSPECT 둘러보기 | 정면에서 못 보면 · VLM 기다리는 동안 joint1 ±60° | 없음(정면만) | 사용자: 필요 없고 시간만 듦. `look_around` 와 상수 3 개 삭제 |
| `--fake-grasp` | - | `fake:=ai` 면 잡기 판정 건너뜀 | 시뮬 가짜 PICK 은 팔을 물체로 안 가져가 Isaac 그리퍼가 허공에서 닫힘(-9.9 mm, 0.01 A) |
| `fake:=all` | - | `--cmd-vel /cmd_vel` | Nav2(collision_monitor) 없는 가짜 환경. `check_fsm.py` 도 `/cmd_vel` |

<br>

## 인지 (`vlm_node.py`)

- `LIST_NEAR` 60 -> 100 px: 목표를 화면에 투영한 점과 VLM 답의 거리 기준. 누운 투명 PET 은 depth 가 뚜껑에만 잡혀 투영점이 뚜껑, VLM 답은 몸통 가운데라 78 · 71 px 로 2 번 다 "모름" -> blacklisted(`180203`). 옆의 carton 은 원인 아님(200 px 넘게 떨어짐).

<br>

## 시뮬 (`sim/`)

- `sim/random_objects.py [--seed N]`: 씬의 캔(coke_0) · PET(bottle_01) · carton 을 경기장 빈 자리에(벽 0.25 m, 시작 마크 0.45 m, 물체끼리 0.45 m, x < 1.35 = 수거함 준비 위치 밖) 누운 채 방향 무작위로 놓은 `sim/random_objects.usda`(생성 파일, git 무시)를 쓰고 mission `fake_objects` 문자열을 출력.
- `run_virtual.py` 에 씬은 이름(`random_objects`)으로 넘긴다. `.usda` 경로는 Kit 에도 넘어가 씬이 안 열리고 가상 보드가 안 켜진다. 서브레이어 씬은 `endTimeCode` 등 시간 메타데이터를 직접 가져야 타임라인이 돈다(상속 안 됨).
- RTX LiDAR `minDistBetweenEchosM` 0.1(기본 0.4): 0.40 m 안이 안 보여 시뮬 DOCK · costmap · collision_monitor 가 눈이 멀었다. `nav_handoff` 가 "simulation 브랜치에 있다"던 수정이 원격 어디에도 없어서 여기 넣음(`build_robot.py` + `waffle/payloads/sensors.usda`, LFS).
- 속도: 이 노트북에서 GUI 는 실시간 배율 0.2-0.3(headless 는 README 기준 0.7-0.9). 로봇 쪽은 시뮬 시간이라 동작은 같고 느릴 뿐. 영상은 편집에서 3-4 배속.
- **시뮬 전체 미션은 아직 끝까지 통과 못 함.** 마지막 시도에서 PET 이 PICK_FAILED(잡기 판정) -> `--fake-grasp` 를 넣었고 그 뒤로는 안 돌려 봤다. 가짜 PICK 이라 Isaac 물체는 바닥에 남는다.

<br>

## 남은 문제

- **`COST_FREE` 69 는 벽 0.16 m**: 주석은 "벽에서 0.20 m" 인데 inflation 3.0 기준 값이다. 지금 5.0 / 0.28(내접 0.09)에서 0.20 m 는 약 56. GOTO 자리가 4 cm 쯤 벽에 붙는다.
- **수거함 근처 가짜 후보**: `192742` 245-369 s 동안 수거함 앞 후보 7 개를 차례로 확인(5 개 ignored, 2 개 REINSPECT 뒤 blacklisted), 2 분 남짓 씀. 수거함 구조물이 localizer 후보로 잡히는 것으로 보임.
- **옆 도킹 첫 시도 막힘**: 두 성공 bag 모두 `DOCK_BLOCKED (try 1)` 뒤 두 번째에 성공. collision_monitor 가 칸막이(3 cm 옆)에 반응하는지, 새 3 s 정지 감지가 너무 이른지 확인 필요.
- **lattice 고리 경로**: 짧은 이동에서 고리가 아직 나올 수 있다(제어는 shim 수정으로 견딤). 근본은 `rotation_penalty` 를 낮춰 "회전 -> 직진 -> 회전" 을 고르게 하는 것(전 경로에 영향, 따로 시험).
- **INSPECT 가 너무 가까울 때**: 물체가 화면 아래로 잘리면 `move_closer` 로 더 다가감. 아래로 잘렸으면 `back_off` 로 물러나야 함(논의만, 미구현).
- **`sim/start_virtual.sh`**: `set -u` 상태에서 `/opt/ros/lyrical/setup.bash` 를 source 하다 `AMENT_TRACE_SETUP_FILES: unbound variable` 로 멈춤. `run.launch.py mode:=sim` 은 이 스크립트를 안 쓴다.
