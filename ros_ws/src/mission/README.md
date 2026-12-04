# mission (waffle_mission)

미션 상태머신 `mission_fsm.py`와, 로봇 · 인지 · 팔 없이 FSM을 돌려 보는 가짜 서버 `fake_servers.py`.
service · action 정의는 `ros_ws/src/interfaces`(`recycling_interfaces`)에 있다.

```mermaid
flowchart LR
    FSM["mission_fsm.py"] -->|"navigate_to_pose"| NAV["Nav2<br/>(가짜: fake_servers)"]
    CHAT["chat.py<br/>영어 명령"] -->|"/mission/command<br/>(키워드 해석)"| FSM
    FSM -->|"/perception/inspect"| VLM["vlm_node<br/>(가짜: fake_servers)"]
    FSM -->|"/manipulation/pick"| VLA["vla_node<br/>(가짜: fake_servers)"]
    CAND["/perception/recycling_candidates"] --> FSM
    FSM -->|"/cmd_vel (APPROACH)"| BR["diff_drive_controller"]
    FSM -->|"/mission/state · /mission/fault"| MON["rviz · 모니터"]
```

상태: INIT → PATROL → SCAN → GOTO_OBJECT → INSPECT (→ REINSPECT) → APPROACH → PICK → BIN → PLACE → PATROL.

**INIT 은 영어 명령을 기다린다.** `chat.py "pick up the cans"` 가 `/mission/command` 로 보내면 FSM 이 키워드로 해석하고
(`command.py`), start 면 PATROL 로 넘어간다. VLM 은 명령 해석에 쓰지 않고 INSPECT(이미지 판별)에만 쓴다. 명령에 나온 종류만 집는다(INSPECT 에서 다른 종류는 그대로 두고
PATROL). 종류를 말하지 않으면(`clean all`, `start`) can · pet · carton 전부. `stop` 은 어느 상태에서든 Nav2 목표를 취소하고
INIT 으로 돌아가 다음 명령을 기다린다. 잡담이나 부정문(`Hello`, `Don't start yet`)은 거절한다.

**바퀴를 모는 노드는 한 번에 하나.** PATROL · GOTO_OBJECT · BIN 은 Nav2 가, APPROACH 는 FSM 이 `/cmd_vel` 을 직접 낸다
(collision_monitor 를 거치지 않음). 그래서 APPROACH 는 (1) 돌고 있는 Nav2 목표를 취소하고 끝났다는 답을 기다린 뒤
(2) Nav2 가 끝난 뒤에도 잠깐 내보내는 0 속도가 멈출 때까지(`/cmd_vel` 이 0.3 초 조용할 때까지) 기다렸다가 움직인다.

| 파일 | 내용 |
|---|---|
| `scripts/mission_fsm.py` | 상태머신. 웨이포인트는 `waffle_navigation` 의 `config/waypoints.yaml` (`bin_<종류>` = 분리수거함, 나머지 = 순찰) |
| `scripts/fake_servers.py` | 가짜 Nav2 · inspect · pick · 후보 위치. `/cmd_vel` 이 Nav2 와 겹치면 에러로 센다 |
| `scripts/check_fsm.py` | 로봇 없이 FSM + 가짜 서버 자가 시험 (3 사이클, handoff 거리, 실패 경로 6 개) |
| `scripts/dashboard.py` | 터미널 상태 대시보드 (아래) |
| `scripts/check_dashboard.py` | 대시보드 자가 시험 (latched 상태 · 오류를 받아 그리는지) |
| `scripts/chat.py` | 영어 명령을 FSM 에 보내고 답을 출력 (인자 없이 띄우면 한 줄씩 계속 입력) |
| `scripts/command.py` | 명령 키워드 파서 (start / stop / none + 종류). `python3 command.py` = 자가 시험 |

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
ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 ros_ws/src/mission/scripts/check_fsm.py
```

`check_fsm: OK (...)` 가 나오면 통과. 맨 앞의 `[ERROR] ... still drives` 한 줄은 감시가 잡히는지 일부러 낸 것이다.
명령도 시험한다: 잡담 거절, 대기 중 stop, `clean all` 로 3 사이클, 주행 중 stop, can 만 명령했을 때 PET 건너뛰기.
**다른 사람이 같은 domain 에서 FSM 을 돌리고 있으면 서로 섞여 실패한다**(가짜 서버 · FSM 이 둘씩 된다). 남는 domain 을 쓴다.

손으로 돌려 보기 (각각 다른 터미널, 모두 같은 `ROS_DOMAIN_ID` · `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`):

```bash
ros2 run waffle_mission fake_servers.py
ros2 run waffle_mission mission_fsm.py ~/git/autobot-smrt-rycl/ros_ws/src/navigation/config/waypoints.yaml --handoff 0.3
ros2 run waffle_mission chat.py
```
대시보드로 보려면 대시보드도 같은 domain 으로 띄운다: `ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run waffle_mission dashboard.py`.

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
| 4 | `ros2 run waffle_mission fake_servers.py --no-nav --candidate 0.45 1.11 --ros-args -p use_sim_time:=true` | 가짜 인지 · 팔. Nav2 는 진짜를 쓰므로 `--no-nav`. 후보 = 씬의 `grasp_block` 위치 |
| 5 | `ros2 run waffle_mission mission_fsm.py ~/git/autobot-smrt-rycl/ros_ws/src/navigation/config/waypoints.yaml --cycles 3 --handoff 0.3 --initial-pose 0.446 1.409 -1.53 --use-sim-time` | FSM. `--initial-pose` = 씬의 로봇 시작 자세(맵 좌표, 남쪽을 봄). INIT 에서 명령을 기다린다 |
| 6 | `ros2 run waffle_mission dashboard.py --ros-args -p use_sim_time:=true` | 터미널 상태 대시보드 |
| 7 | `ros2 run waffle_mission chat.py` | 명령 프롬프트. `clean all` 을 치면 PATROL 로 넘어간다. `stop` 은 언제든 |

다 끌 때는 각 터미널 Ctrl+C, 남은 게 있으면 `STOP_DOMAIN=30 ros_ws/stop.sh` (domain 30 의 ROS 프로세스와 Fast DDS 공유 메모리
정리. Isaac 은 따로 끈다).

씬 좌표: 미로의 왼쪽 아래 기둥 중심 = 맵 (0.075, 0.045). 로봇은 맵 (0.446, 1.409) 에서 남쪽(-Y)을 보고 시작하고,
AMCL 기본 시작점(0.55, 0.55, 시작 마크)과 다르다. 그래서 FSM INIT 이 `--initial-pose` 를 `/initialpose` 로 보낸다.

### 시나리오와 확인할 것

**0. 주행만 (FSM 전에)** — 터미널 1–3 만. rviz **2D Pose Estimate** 로 로봇 위치(맵 0.45, 1.41, 아래쪽 화살표)를 찍으면
스캔(빨간 점)이 벽에 붙어야 한다. **Nav2 Goal** 로 시작 마크(0.55, 0.55) 근처를 찍어 도착하는지 본다.

**1. 한 사이클 (터미널 4–6)** — `/mission/state` 가 아래 순서로 간다:

| 상태 | 시뮬에서 보이는 것 |
|---|---|
| INIT | rviz 에서 로봇이 시작 자세로 옮겨지고 스캔이 벽에 붙는다 |
| PATROL | Nav2 가 `home` (시작 마크) 로 간다 |
| SCAN | 가짜 후보(0.45, 1.11) 를 받는다 |
| GOTO_OBJECT | 큐브 쪽으로 가다가 **직선 0.3 m 남기고 Nav2 목표를 취소** 하고 선다 (출발하자마자 취소되면 버그) |
| INSPECT | 가짜 답 `can` |
| APPROACH | Nav2 의 0 속도가 그친 뒤 FSM 이 3 cm/s 로 1 초 직진 |
| PICK | 가짜 성공 (팔은 안 움직인다) |
| BIN | Nav2 가 `bin_can` (1.80, 0.50) 으로 간다 |
| PLACE | 그리퍼가 열린다 (가상 팔은 진짜로 움직인다) |

**2. 세 사이클** — 2 · 3 번째는 `pet` (1.80, 1.00), `carton` (1.80, 1.50) 함 앞으로 간다.

**통과 기준**

- `/mission/fault` 가 비어 있다.
- APPROACH 동안 로봇이 덜덜거리지 않는다 (Nav2 와 FSM 이 `/cmd_vel` 을 번갈아 내면 떨린다).
- 세 함 모두 도착한다.

**예상되는 문제**

- `bin_can` (1.80, 0.50): 벽 I1 끝과 가까워(약 23 cm) 몸체가 걸리거나 제자리 회전에서 충돌 예상. `bin can ABORTED` 같은
  fault 가 나면 이것. 웨이포인트를 옮겨야 한다.
- GOTO_OBJECT 는 지금 후보 위치 자체로 간다. 큐브는 3 cm 라 LiDAR(13.8 cm) 에 안 잡혀 경로가 나지만, 실물에서 높은
  물체는 Nav2 가 목표를 거부한다 (물체 앞 정지 위치 계산이 필요).
- 시뮬 미로는 2.24 × 1.89 m, 맵(도면) 은 2.25 × 1.91 m. 1 % 차이라 AMCL 에는 문제없다.
- `sim/scene.usda` 의 `box_01–05` 는 다른 PC 경로(`/home/pa2/...`)를 가리켜 이 PC 에선 안 뜬다(경고만).
- 설치된 Isaac Sim 이 6.1.0 이고 레포는 6.2.0 에서 확인했다. 에러가 나면 `sim/README.md` 의 `sim/checks/` 를 먼저 돌린다.
