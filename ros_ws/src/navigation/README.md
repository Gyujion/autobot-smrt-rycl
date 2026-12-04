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
| 전역 경로 | Smac Planner 2D (코스트맵 위 A*) | 목표 허용 5 cm, unknown 칸 통과 안 함 |
| 지역 제어 | MPPI (기본) / rotation shim + MPPI / Regulated Pure Pursuit | 0.18 m/s. 경로와 0.5 rad 넘게 틀어지면 PathAngleCritic이 먼저 방향을 맞춤 (경로가 뒤면 후진도 허용). `controller:=mppi_shim` · `rpp` |
| 코스트맵 | LiDAR 장애물 + 인플레이션, 2.5 cm 격자 | 로봇 0.29 × 0.32 m, 여유 지역 12 cm / 전역 20 cm |
| 안전 | collision_monitor + BT 재계획 | 1초 안 충돌 예상 시 감속 · 정지 |
| 속도 제한 | velocity_smoother | 최대 0.18 m/s · 1.0 rad/s |

로봇 크기(footprint)는 `waffle.urdf` 몸체 · 바퀴 + 1 cm다. URDF가 바뀌면 다시 맞춘다.

## 처음 실물에서 만질 값

1. 위치가 튀면 `amcl` `alpha1–5`를 올린다.
2. 통로를 못 지나가면 `inflation_radius`를 줄이고, 벽에 긁히면 늘린다.
3. 안정되면 `desired_linear_vel`(RPP) / `vx_max`(MPPI)와 `velocity_smoother` 최대 속도를 올린다.
4. 도착 판정이 안 끝나면 `xy_goal_tolerance`를 조금 늘린다.
