# navigation (waffle_navigation)

지도 만들기(Cartographer)와 주행(Nav2). PC에서 돌리고, 로봇(실물 또는 Isaac)은 `waffle_bringup`으로 `/scan` · `/odom` · TF만 준다.

```mermaid
flowchart LR
    BR["waffle_bringup<br/>/scan · /odom · TF"] --> CA["cartographer.launch.py<br/>지도 만들기"]
    CA -->|"map_saver_cli"| MAP["maps/*.yaml · *.pgm"]
    MAP --> NAV["nav2.launch.py<br/>AMCL + Nav2"]
    BR --> NAV
    NAV -->|"/cmd_vel"| BR
```

## 파일

| 파일 | 내용 |
|---|---|
| `launch/cartographer.launch.py` | Cartographer 2D 매핑 (`rviz:=true`) |
| `launch/nav2.launch.py` | 지도 하나로 map_server + AMCL + planner · controller · behavior · velocity_smoother · collision_monitor · bt_navigator, lifecycle_manager 하나. 전부 component container 프로세스 하나에서 실행 (Pi가 Wi-Fi로 보내는 사본을 topic당 1개로) |
| `config/cartographer.lua` | 매핑 설정 (LiDAR 0.15–2.5 m, 2 cm 격자, odom 사용) |
| `config/nav2_params.yaml` | Nav2 설정 (아래 표) |
| `maps/` | 저장한 지도. `map_4` = 실험실 실측 |
| `scripts/nav_check.py` | Nav2 진단: lifecycle, 입력 토픽 주기 · 끊김 · 지연(Pi–PC 시계 차), TF 나이, 코스트맵. `--goal X Y YAW` 로 짧게 주행하며 경로 시간 · 속도 체인(cmd_vel_nav → smoothed → cmd_vel) · collision_monitor 개입 |
| `scripts/make_sim_map.py` | Isaac 씬(`sim/scene.usda`)을 LiDAR 높이(0.138 m)에서 잘라 `maps/sim_scene` 생성. `maps/arena`와 같은 격자 · frame, 시작 (0.55, 0.55) +X. Isaac Python으로 실행 |
| `scripts/clean_map.py` | Cartographer 지도를 얇고 닫힌 벽으로 정리 (`--align`: 벽을 x · y축에 맞춤) |
| `scripts/record_nav.sh` | 주행 디버그 bag 녹화 (센서 · AMCL · 경로 · 속도 체인 · `/rosout`, `costmap` · `camera` · `robot`(`/imu`, `/joint_states`) 선택). `~/nav_<시각>/`에 저장 |

## 지도 만들기

```bash
ros2 launch waffle_navigation cartographer.launch.py rviz:=true        # 시뮬이면 use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p speed:=0.15 -p turn:=0.5
```

천천히 돌고 출발점으로 돌아온 뒤 저장한다.

```bash
ros2 run nav2_map_server map_saver_cli -f ros_ws/src/navigation/maps/<이름>
python3 ros_ws/src/navigation/scripts/clean_map.py ros_ws/src/navigation/maps/<이름>.yaml --align
```

## 주행

```bash
ros2 launch waffle_navigation nav2.launch.py map:=<지도.yaml> rviz:=true   # 시뮬이면 use_sim_time:=true
```

rviz에서 **2D Pose Estimate로 시작 위치를 먼저 찍는다**(경기장이 180° 대칭이라 AMCL 자동 초기화를 껐다). 그다음 Nav2 Goal.

## 알고리즘 (`nav2_params.yaml`)

| 역할 | 사용 | 주요 값 |
|---|---|---|
| 위치 추정 | AMCL (파티클 필터, 스캔 ↔ 지도 매칭) | 파티클 300–1000, 5 cm · 0.1 rad마다 갱신 |
| 전역 경로 | Smac State Lattice (차동 구동 primitive: 직진, 반경 0.20 m 호, 제자리 회전, `config/lattice_diff_r020_h32_g002.json`) | footprint로 충돌 확인, 후진 경로 없음, 목표 허용 5 cm, unknown 칸 통과 안 함. 목표 방향으로 끝나는 경로가 없으면 `AnyHeading`이 방향 없이 다시 계획. primitive는 Nav2 `lattice_primitives` 생성기(lyrical)로 만듦: diff, 0.20 m, 0.02 m(전역 costmap 해상도 = 지도 해상도와 같아야 함), 32 방향 |
| 지역 제어 | rotation shim + Regulated Pure Pursuit (기본 `rpp_shim`) / `mppi` · `mppi_shim` · `rpp` | 전진 0.15 m/s. 경로의 제자리 회전 지점에서 멈춰 돌고(`enforce_path_rotation`), 목표 방향 회전은 shim이 맡음 |
| 코스트맵 | LiDAR 장애물 + 인플레이션, 2.5 cm 격자 | 로봇 0.29 × 0.32 m, 여유 지역 12 cm / 전역 20 cm |
| 안전 | collision_monitor + BT 재계획 | 1초 안 충돌 예상 시 감속 · 정지 |
| 속도 제한 | velocity_smoother | 최대 0.18 m/s · 1.0 rad/s |

로봇 크기(footprint)는 `waffle.urdf` 몸체 · 바퀴 + 1 cm다. URDF가 바뀌면 다시 맞춘다.

## 주행이 이상할 때 (진단)

bringup(Pi)과 Nav2(PC)를 띄운 채 PC 에서:

```bash
python3 ros_ws/src/navigation/scripts/nav_check.py --time 10                   # 서 있는 채로: 입력 · TF · lifecycle
python3 ros_ws/src/navigation/scripts/nav_check.py --goal 0.85 0.55 0 --time 30  # 30 cm 앞으로 한 번 주행하며
```

| 보이는 것 | 뜻 |
|---|---|
| `/scan` · `/odom` slow 또는 stall | Pi 과부하나 WiFi. 이 입력이 끊기면 AMCL · 코스트맵 · 컨트롤러가 다 늦어진다 |
| age 가 일정하게 크거나 음수 | Pi 와 PC 시계가 어긋남 (chrony 확인). 들쭉날쭉하면 전송 지연 |
| TF `map->base_footprint` 없음 | AMCL 이 시작 위치를 모름 · `/scan` 이 없음. 이때 planner · controller 가 켜지지 않는다 |
| `/plan` 없음 / 첫 경로가 늦음 | 플래너가 경로를 못 냄 (목표가 벽 · 인플레이션 안, TF 문제) |
| `cmd_vel_nav` 는 있는데 `cmd_vel` 이 0 | collision_monitor 가 막음 (state 줄에 STOP / APPROACH) |
| 명령 vx 는 있는데 `/odom` vx 가 작음 | 바퀴 · 펌웨어 쪽 (토크, 배율, 바닥) |

## 처음 실물에서 만질 값

1. 위치가 튀면 `amcl` `alpha1–5`를 올린다.
2. 통로를 못 지나가면 `inflation_radius`를 줄이고, 벽에 긁히면 늘린다.
3. 안정되면 `desired_linear_vel`(RPP) / `vx_max`(MPPI)와 `velocity_smoother` 최대 속도를 올린다.
4. 도착 판정이 안 끝나면 `xy_goal_tolerance`를 조금 늘린다.

## WiFi 지연 설정

Pi

```bash
sudo apt install iw
sudo iw dev wlan0 set power_save off
sudo tee /etc/systemd/system/wifi-powersave-off.service > /dev/null <<'UNIT'
[Unit]
Description=Wi-Fi power save off (ROS latency)
After=sys-subsystem-net-devices-wlan0.device
Wants=sys-subsystem-net-devices-wlan0.device

[Service]
Type=oneshot
ExecStart=/usr/sbin/iw dev wlan0 set power_save off

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload && sudo systemctl enable --now wifi-powersave-off.service
/usr/sbin/iw dev wlan0 link | head -1
```

PC

```bash
sudo nmcli connection modify KANT_15F 802-11-wireless.powersave 2
sudo nmcli connection modify KANT_15F 802-11-wireless.bssid <Pi 의 AP BSSID>
sudo nmcli connection up KANT_15F
ping -c 100 -i 0.1 agumon.local | tail -1
```

되돌리기 (PC)

```bash
sudo nmcli connection modify KANT_15F 802-11-wireless.bssid ""
sudo nmcli connection modify KANT_15F 802-11-wireless.powersave 0
```
