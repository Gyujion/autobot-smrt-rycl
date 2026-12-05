# mission (waffle_mission)

미션 상태머신 `mission_fsm.py`, 로봇 · 인지 · 팔 없이 돌려 보는 가짜 세계 `fake_servers.py`, 모든 미션 노드를 띄우는
`launch/mission.launch.py`. service · action 정의는 `ros_ws/src/interfaces`(`recycling_interfaces`).
플로우차트와의 대조 · 남은 일: `docs/integration.md`.

```mermaid
flowchart LR
    CHAT["chat.py"] -->|"/mission/command · /mission/answer"| FSM["mission_fsm.py"]
    FSM -->|"/mission/ask (CONFIRM)"| CHAT
    FSM -->|"navigate_to_pose · spin"| NAV["Nav2"]
    LOC["recycling_localizer"] -->|"/perception/recycling_candidates · recycling_pose"| FSM
    FSM -->|"/perception/inspect"| VLM["vlm_node (SmolVLM2)"]
    FSM -->|"/manipulation/pick"| VLA["vla_node (SmolVLA)"]
    FSM -->|"/cmd_vel (APPROACH · DOCK · UNDOCK)"| BR["diff_drive_controller"]
    FSM -->|"arm · gripper follow_joint_trajectory (프리셋)"| ARM["arm · gripper JTC"]
    FSM -->|"/mission/state · /mission/fault"| MON["dashboard.py"]
```

상태 (플로우차트 Mission FSM 페이지 + 수거함 도킹):

```
INIT → PATROL(k) ─도착→ SCAN ─후보→ GOTO_OBJECT → INSPECT (→ REINSPECT) → CONFIRM → APPROACH → PICK
          └─주행 중 후보→ GOTO_OBJECT          → NAV_TO_BIN → DOCK → PLACE → VERIFY_PLACE → UNDOCK → PATROL(k)
수거함 못 감(1회 재시도 후) · DOCK 실패 → PUT_DOWN → PATROL(k)      3 개 처리 · 웨이포인트 끝 · 막힘 → RETURN_HOME → DONE → INIT
```

- **INIT** 은 영어 명령을 기다린다(`chat.py "pick up the cans"`, 키워드 파서 `command.py`). 종류를 말하지 않으면 can · pet · carton 전부.
  `stop` 은 어느 상태에서든 Nav2 · spin 을 취소하고 바퀴를 세운 뒤 INIT. 잡담 · 부정문은 거절.
- **CONFIRM** 은 `/mission/ask`(latched)로 묻고 `/mission/answer` 를 기다린다. `chat.py` 는 질문이 걸려 있으면 다음 줄을 답으로 보낸다
  (`yes` · `no` · `bottles first`). `--auto-confirm` 이면 묻지 않는다.
- **바퀴를 모는 노드는 한 번에 하나.** APPROACH · DOCK · UNDOCK 은 FSM 이 `/cmd_vel` 을 직접 낸다(collision_monitor 안 거침).
  들어가기 전에 Nav2 목표를 취소하고 끝났다는 답, 그리고 Nav2 의 0 속도 꼬리가 그칠 때까지 기다린다.
- 물체 기억: `picked` · `skipped` · `ignored` · `place_failed` (+ 확인 전 `unknown`). picked + skipped 가 `--objects` 개면 끝.
- 팔 프리셋(`model/waffle.srdf`): observe(순찰 · 탐색) · look(REINSPECT · APPROACH) · carry(운반) · place / place_can · stow(끝).

| 파일 | 내용 |
|---|---|
| `scripts/mission_fsm.py` | 상태머신. 웨이포인트 `waffle_navigation/config/waypoints.yaml` (`bin_<종류>` = 수거함 앞, `home` · `patrol_*` = 순찰) |
| `scripts/fake_servers.py` | 가짜 세계: Nav2 · spin · TF · /odom · /scan(벽 레이캐스트) · 물체 3 개 · inspect · pick · 팔. `--no-nav` = 인지 · pick 만 |
| `scripts/check_fsm.py` | 자가 시험 4 에피소드 (전체 3 개 수거, can 만 + yes 답, 잡담 · 주행 중 stop, 수거함 실패 → PUT_DOWN) |
| `scripts/dashboard.py` · `check_dashboard.py` | 터미널 상태 대시보드와 그 자가 시험 |
| `scripts/chat.py` | 명령 · 답 프롬프트 |
| `scripts/command.py` | 키워드 파서 (`python3 command.py` = 자가 시험) |
| `launch/mission.launch.py` | `fake:=all` 가짜 세계 / `fake:=ai` 실제 로봇 · Nav2 + 가짜 인지 · pick / `fake:=none` localizer · vlm_node · vla_node |

<br>

## 상태 대시보드

```bash
ros2 run waffle_mission dashboard.py                                    # 시뮬이면 뒤에 --ros-args -p use_sim_time:=true
```

터미널에서 1 초에 5 번 다시 그린다(ssh 로도 된다, Ctrl+C 로 끝). 현재 상태와 머문 시간, 상태 흐름(이번 사이클에 지나온
상태 ✓, 지금 상태는 색 박스: Nav2 가 모는 상태 파랑 · APPROACH 주황), 바퀴를 모는 쪽(Nav2 / FSM / 정지, 둘 다면 빨간 경고),
속도 · AMCL 위치, Nav2 남은 거리 · recovery, `/mission/fault`, 전이 기록(머문 시간)을 보여준다. 아무것도 발행하지 않는다.

위치 품질 두 줄(0.5 초마다):

| 줄 | 뜻 | 기준 |
|---|---|---|
| 위치: 스캔-지도 일치 % | AMCL 위치(스캔 시각의 TF)에 LiDAR 점을 올렸을 때 지도 벽에서 5 cm 안에 떨어지는 점의 비율 + 그 점들의 중앙 거리, AMCL σ | 초록 ≥ 85 %, 주황 ≥ 60 %, 빨강 < 60 % (위치를 잃음: 2D Pose Estimate). 사람 · 상자처럼 지도에 없는 것이 보이면 그만큼 내려간다 |
| 오돔: 오차 % | 바퀴로 주행한 거리 대비 AMCL 이 map→odom 을 고친 양 (0.3 m 넘는 점프 = 재초기화는 뺌) | 초록 < 5 %, 주황 < 10 %, 빨강 ≥ 10 % (바퀴 반지름 · 간격 배율 `wheel_*_multiplier` 를 의심) |

자가 시험(`check_dashboard.py`)의 가상 방에서는 제자리 100 %, 10 cm 틀리면 49 %.

<br>

## 명령 해석 (INIT, 키워드)

`command.py` 가 원문에서 단어를 찾는다. 처음 걸리는 줄에서 끝난다.

| 순서 | 찾는 단어 | 결과 |
|---|---|---|
| 1 | stop · halt · pause · freeze · abort · cancel · quit · enough | stop |
| 2 | don't · do not · never · not yet · nothing | none (부정문) |
| 3 | 종류 + 시작 동사, 또는 시작 동사 + "전부"(all · everything · trash · recycl… · waste · junk) | start + 그 종류 (없으면 전부) |
| 4 | 혼자로 충분한 동사: start · begin · clean · tidy · clear | start + 말한 종류 (없으면 전부) |
| 5 | 그 밖 | none ("not an order for me") |

종류: can (cans · aluminum · soda · coke · beer), pet (pet · bottles · plastic), carton (cartons · paper · milk · juice box).
시작 동사 pick · collect · gather · grab · get · fetch · remove · sort · take · bring · go 는 종류나 "전부"가 같이 있어야 한다
(`Get me a coffee` 는 none). `can you` 의 can 은 조동사로 보고 뺀다.

명령 창구는 `chat.py` 하나다. FSM 이 켜져 있는 동안 어느 상태에서든 받는다: INIT 에서 start → PATROL, 동작 중 start →
대상 종류만 바꿈, stop → 어디서든 INIT. 12-04 에 SmolVLM2 로 명령을 해석해 봤지만(예시 7 개 few-shot) 키워드보다 나은 점이
거의 없어서 뺐다. 그 코드는 `~/waffle_mpx/handoff_tools/vlm_reference/` 에 INSPECT 용 참고로 두었다.

<br>

## 로봇 없이 (PC 만)

```bash
source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash
ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 ros_ws/src/mission/scripts/check_fsm.py
```

`check_fsm: OK (...)` 면 통과(약 1 분). **같은 domain 에 다른 FSM 이 돌고 있으면 섞여서 실패한다.** 남는 domain 을 쓴다.

손으로 (같은 `ROS_DOMAIN_ID` · `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 터미널 셋):

```bash
ros2 launch waffle_mission mission.launch.py fake:=all
```
```bash
ros2 run waffle_mission dashboard.py
```
```bash
ros2 run waffle_mission chat.py
```

<br>

## 실물 PATROL 시험 (순찰 웨이포인트만)

후보 검출이 아직 없으므로 가짜 서버는 띄우지 않는다. PATROL 에 들어가면 팔이 제자리에서 SRDF `observe`(G)로 가고(3 s),
그다음 `waypoints.yaml` 의 순찰점 home → patrol_1 → patrol_2 → patrol_3 → home … 을 돈다. 각 점에서 SCAN 이 후보를
`--scan-time` 초 기다렸다가(없으니) 다음 점으로 간다. 경로 그림: `~/waffle_mpx/handoff_tools/images/patrol_route.png`
(`patrol_route.py`), 한 바퀴 3.1 m, 가장 좁은 곳은 patrol_2 → patrol_3 의 벽 I2 끝 아래(벽까지 0.24 m).

| 어디 | 명령 |
|---|---|
| Pi | `ros_ws/start.sh` (팔 stow 로 시작, `BRINGUP READY` 까지) |
| PC 1 | `ros2 launch waffle_navigation nav2.launch.py map:=$HOME/git/autobot-smrt-rycl/ros_ws/src/navigation/maps/arena.yaml controller:=mppi rviz:=true` |
| PC 2 | `ros2 run waffle_mission mission_fsm.py ~/git/autobot-smrt-rycl/ros_ws/src/navigation/config/waypoints.yaml --scan-time 2` |
| PC 3 | `dash` (대시보드) |
| PC 4 | `ros2 run waffle_mission chat.py` → `clean all` 로 시작, `stop` 으로 정지 |

PC 터미널은 domain 9(bashrc) + `export FASTDDS_DEFAULT_PROFILES_FILE=~/git/autobot-smrt-rycl/ros_ws/fastdds.xml`.
로봇은 시작 마크(0.55, 0.55)에 +X 를 보게 놓는다(INIT 이 이 위치를 `/initialpose` 로 보낸다). 구간마다 FSM 로그에
`patrol leg k/4 (x, y): SUCCEEDED in N s` 가 찍힌다. FSM 을 꺼도 팔은 G 에 남는다(stow 로 돌리는 명령은 HANDOFF 12-04).

<br>

## Isaac Sim 에서 (실제 Nav2 + 가짜 인지 · 팔)

### 처음 한 번

모두 레포 루트(`~/git/autobot-smrt-rycl`)에서.

```bash
sim/exts/waffle.vopencr/native/build.sh                                  # 가상 OpenCR 보드 (펌웨어를 PC 에서 돌리는 라이브러리)
sudo apt install ros-lyrical-dynamixel-sdk ros-lyrical-coin-d4-driver    # waffle_hardware 빌드에 필요
source /opt/ros/lyrical/setup.bash
(cd ros_ws && colcon build --packages-select waffle_description waffle_hardware waffle_bringup waffle_navigation \
  recycling_interfaces waffle_mission)
echo 'export ISAAC_SIM_PYTHON=~/isaacsim6_venv/bin/python' >> ~/.bashrc  # 자기 Isaac Sim 의 python
# Isaac venv 에 ROS 메시지가 쓰는 empy · lark 가 없으면 센서 확장이 rclpy 를 못 불러 /clock · /scan 이 안 나온다
SP=$($ISAAC_SIM_PYTHON -c 'import site; print(site.getsitepackages()[0])')
ln -s /usr/lib/python3/dist-packages/em.py $SP/em.py && ln -s /usr/lib/python3/dist-packages/lark $SP/lark
```

`camera_ros` (Pi 카메라 드라이버) 는 libcamera 가 필요하고 시뮬에서 쓰지 않으므로 빌드에서 뺐다. `--packages-select`
없이 `colcon build` 하면 `camera_ros` 가 실패하면서 나머지(`waffle_bringup` 등) 도 멈춘다.
Isaac 로그에 `[waffle.sensors] no rclpy` 가 보이면 위 ln 두 줄을 안 한 것이다.

### 터미널마다 먼저

실물 로봇(domain 9)과 섞이지 않게 이 PC 안에서만 통신한다.

```bash
cd ~/git/autobot-smrt-rycl && source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset ROS_STATIC_PEERS
```

### 띄우기

| 터미널 | 명령 | 하는 일 · 기다릴 것 |
|---|---|---|
| 1 | `$ISAAC_SIM_PYTHON sim/run_virtual.py scene` | Isaac Sim, 바닥 + 경기장(미로) 씬 `sim/scene.usda`. 초록 `[vopencr] SIM READY` 까지 |
| 2 | `ros_ws/start.sh mode:=virtual` | 팀 Fast DDS 설정(`ros_ws/fastdds.xml`)으로 실물과 같은 bringup 을 가상 보드에 붙인다. 초록 `BRINGUP READY` 까지 |
| 3 | `ros2 launch waffle_navigation nav2.launch.py map:=$HOME/git/autobot-smrt-rycl/ros_ws/src/navigation/maps/arena.yaml controller:=mppi use_sim_time:=true rviz:=true` | map_server + AMCL + Nav2(RPP) + rviz. **Cartographer 는 띄우지 않는다** |
| 4 | `ros2 launch waffle_mission mission.launch.py fake:=ai use_sim_time:=true fake_objects:=isaac objects:=5` | FSM + 가짜 인지 · pick (Nav2 · 팔은 진짜). `fake_objects:=isaac` = 씬의 물체 5 개 위치(캔 2, 페트 2, 종이팩 1). 사람 없이 돌릴 때는 `auto_confirm:=true` |
| 6 | `ros2 run waffle_mission dashboard.py --ros-args -p use_sim_time:=true` | 터미널 상태 대시보드 |
| 7 | `ros2 run waffle_mission chat.py` | 명령 프롬프트. `clean all` 을 치면 PATROL 로 넘어간다. `stop` 은 언제든 |

다 끌 때는 각 터미널 Ctrl+C, 남은 게 있으면 `STOP_DOMAIN=30 ros_ws/stop.sh` (domain 30 의 ROS 프로세스와 Fast DDS 공유 메모리
정리. Isaac 은 따로 끈다).

씬 (`simulation` 브랜치, 12-04): 미로 중심 = 맵 (1.2, 1.0). 로봇은 시작 마크 (0.55, 0.55) 에서 +X 를 보고 시작해서 AMCL
기본 시작점과 같다(`--initial-pose` 필요 없음). 수거함 `bin_can` · `bin_pet` · `bin_paper` 는 x 2.2175 (앞면 2.12), y 0.5 · 1.0 · 1.5,
AprilTag tag36h11 30 · 31 · 32. 물체: coke_0 (1.10, 1.32), coke_5 (1.57, 1.16), bottle_01 (1.22, 0.65), bottle_nolabel
(1.33, 1.33), carton (1.31, 0.88). 수거함 · 물체는 질량이 있는 강체라 로봇이 밀면 움직인다. 꼬이면 Isaac 을 다시 띄운다.

### 시나리오와 확인할 것

**0. 주행만 (FSM 전에)** — 터미널 1–3 만. rviz 에서 스캔(빨간 점)이 벽에 붙는지 보고, **Nav2 Goal** 로 수거함 준비 위치
(1.80, 1.00, +X) 를 찍어 **+X 를 보고** 서는지 본다(12-04 까지는 `use_final_approach_orientation: true` 때문에 방향을 무시했다).

**1. 전체 (터미널 4–7)** — `chat.py` 에 `clean all`, 질문이 오면 `yes`. 물체마다 `/mission/state` 가
PATROL → SCAN(제자리 한 바퀴) → GOTO_OBJECT(물체 앞 0.45 m) → INSPECT → CONFIRM → APPROACH → PICK(가짜) → NAV_TO_BIN(carry 자세)
→ DOCK → PLACE → VERIFY_PLACE → UNDOCK → PATROL, 5 개가 끝나면 RETURN_HOME → DONE.

**통과 기준**

- `/mission/fault` 가 비어 있다.
- APPROACH 동안 로봇이 덜덜거리지 않는다 (Nav2 와 FSM 이 `/cmd_vel` 을 번갈아 내면 떨린다).
- 수거함 앞에서 DOCK 이 `/scan` 앞 거리로 멈춘다 (시뮬 씬에 수거함이 없으면 DOCK_FAILED → PUT_DOWN).

**12-04 domain 79 headless 시험 결과** (`fake:=ai fake_objects:=isaac objects:=5 auto_confirm:=true`)

- PATROL → SCAN → GOTO_OBJECT → INSPECT → CONFIRM → APPROACH → PICK → NAV_TO_BIN 는 물체 3 개 모두 통과했다.
- **DOCK 은 시뮬에서 늘 DOCK_FAILED (`inf`) → PUT_DOWN.** 원인은 시뮬 LiDAR 다. `nearRangeM` 이 0.1 인데도 0.40 m 보다
  가까운 것은 0(응답 없음)으로 나온다(모든 방향에서 최소 유효 거리 0.400). DOCK 은 뒷벽 0.371 m 에서 서야 하는데, 0.405 m
  다음 스캔에서 정면이 전부 0 이 된다. 같은 이유로 시뮬에서는 Nav2 코스트맵과 collision_monitor 가 0.4 m 안쪽을 못 본다.
  실물 LDS-03 은 0.1 m 까지 보이므로 시뮬 쪽 문제다.
- 고친 것: ① Nav2 가 목표 방향을 무시하고 SUCCEEDED (`nav2_params.yaml` `use_final_approach_orientation: false`) ② SCAN 의
  Nav2 spin 이 막혀서 결과가 오지 않으면 FSM 이 영원히 기다림 (spin `time_allowance` 30 s + 35 s 뒤 취소)
- 느림: 이 노트북에서 headless 실시간 배율 0.7–0.9, controller 6–9 Hz. 1 m 남짓 주행에 55–75 s 가 걸려 GOTO_OBJECT 60 s
  제한에 걸릴 때가 있다. `bin_can` 준비 위치 (1.80, 0.70) 에서 나가는 경로가 한 번 ABORTED (I1 끝 근처).
- 가짜 PICK 은 Isaac 물체를 치우지 않는다. 다음 순찰에서 로봇이 그 물체를 밀 수 있다(물체는 LiDAR 높이보다 낮다).

- 설치된 Isaac Sim 이 6.1.0 이고 레포는 6.2.0 에서 확인했다. 에러가 나면 `sim/README.md` 의 `sim/checks/` 를 먼저 돌린다.
