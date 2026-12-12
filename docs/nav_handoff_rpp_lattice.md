# 주행 인계: Smac Lattice + rotation shim RPP (2026-12-12)

develop `aff8af4` 대비 `fix/nav-stall` 에서 바뀐 주행 설정을 정리한다. 근거는 모두 pa09 실물 bag(`~/autobot_data/bags/real_nav_1212_*`)과 그 bag 의 출발점 · 목표로 planner 만 따로 돌린 오프라인 비교다.

<br>

## 실행

| 어디 | 명령 |
|---|---|
| Pi | `ros_ws/start.sh odom_tf:=false` (EKF 를 쓸 때. 안 쓰면 `ros_ws/start.sh`) |
| PC | `ros2 launch waffle_navigation nav2.launch.py map:=$HOME/git/autobot-smrt-rycl/ros_ws/src/navigation/maps/map_6_arena.yaml rviz:=true ekf:=true` |

- `controller` 기본값이 `mppi` 에서 `rpp_shim` 으로 바뀌었다. `mppi` · `mppi_shim` · `rpp` 는 그대로 고를 수 있다.
- `ekf:=true` 와 Pi 의 `odom_tf:=false` 는 짝이다. 둘 중 하나만 바꾸면 `odom -> base_footprint` TF 가 두 곳에서 나오거나 아무 데서도 안 나온다.
- 미션 없이 주행만 볼 때는 `/mission/object_map` 이 없어 local/global costmap 의 `objects_layer` 가 기다리다 "Costmap timed out" 을 낸다. mission_fsm 을 같이 띄우거나 빈 object_map 을 publish 한다.

<br>

## 전역 경로: SmacPlanner2D -> SmacPlannerLattice

차동 구동은 제자리에서 돌 수 있는데, 2D A* 는 방향을 모르고 Hybrid-A* 는 최소 회전 반경으로만 돈다. Hybrid 로 시험했을 때 1.1 m 뒤의 목표에 1.98 m 를 돌아갔고, 코너마다 0.1 m 후진을 경로에 넣어 앞뒤로 흔들렸다(bag `1212_1501`).

| 항목 | develop | 지금 | 이유 |
|---|---|---|---|
| plugin | `SmacPlanner2D` | `SmacPlannerLattice` | 직진 · 호 · 제자리 회전 primitive 로 계획 |
| primitive | - | `config/lattice_diff_r020_h32_g002.json` | 반경 0.20 m, 32 방향, 격자 0.02 m |
| 후진 | - | `allow_reverse_expansion: false` | 후진 경로를 RPP 가 따라가다 LiDAR 사각으로 벽에 박음(bag `1212_1513`) |
| 목표 방향이 안 맞을 때 | - | `AnyHeading` (같은 lattice, `goal_heading_mode: ALL_DIRECTION`) | BT 가 `GridBased` 실패 뒤 방향 없이 다시 계획 |
| `cost_penalty` / `rotation_penalty` | - | 3.5 / 1.0 | 2.0 은 물체에 너무 붙어 RPP 추종 오차로 멈춤 |
| `analytic_expansion_max_length` | - | 0.3 | 1.0 은 0.2 m 뒤 목표에 0.79 m Dubins 고리를 그림 |

- primitive 의 `grid_resolution` 은 전역 costmap 해상도와 같아야 한다. 전역 costmap 은 yaml 의 `resolution: 0.025` 가 아니라 정적 지도의 해상도(map_6 = 0.02)를 따른다. 0.025 primitive 로 돌렸을 때 수거함 안으로 가는 경로가 "no valid path found" 였다(bag `1212_1511`).
- 반경을 고른 근거(bag 15 쌍, 오프라인): 0.15 m 는 호가 급해 RPP 가 커브마다 감속(커브 중앙 0.09 m/s, bag `1212_1548`)했고, 0.30 m 는 좁은 곳에서 돌아감(수거함 진입 직선 0.37 m 에 1.00 m · 243° 회전). 0.20 m 는 0.39 m.
- `nav2.launch.py` 가 `lattice_filepath` 의 `$(find-pkg-share waffle_navigation)` 를 실제 경로로 바꿔 넣는다(Nav2 가 이 치환을 하지 않음).
- primitive 다시 만들기: Nav2 `nav2_smac_planner/lattice_primitives/generate_motion_primitives.py` (lyrical 브랜치, numpy · matplotlib · rtree 필요). config 는 `{"motion_model": "diff", "turning_radius": 0.20, "grid_resolution": 0.02, "stopping_threshold": 5, "num_of_headings": 32, "trajectory_distinctness_ratio": 0.90}`. 지도 해상도가 바뀌면 다시 만들어야 한다.

<br>

## 지역 제어: MPPI -> rotation shim + RPP

| 항목 | develop | 지금 | 이유 |
|---|---|---|---|
| 기본 controller | `mppi` | `rpp_shim` | lattice 경로를 그대로 따라가고 제자리 회전은 shim 이 맡음 |
| shim `angular_dist_threshold` | 0.6 | 0.785 | 경로 시작이 45° 넘게 틀어지면 먼저 제자리 회전 |
| RPP `max_linear_vel` | (`desired_linear_vel` 0.15) | 0.15 | Lyrical 이름 |
| `lookahead_dist` / `min_lookahead_dist` | 0.25 / - | 0.20 / 0.15 | 0.12 는 경로의 작은 흔들림까지 따라가 좌우로 흔들림(bag `1212_1535`) |
| `regulated_linear_scaling_min_radius` | 0.5 | 0.20 | 0.5 는 모든 호를 0.30 rad/s 로 묶음(bag `1212_1432`). 0.20 = primitive 반경 |
| `approach_velocity_scaling_dist` | 0.3 | 0.15 | 목표 앞 감속 구간 축소 |
| `allow_reversing` | false | false (유지) | true 면 전진 경로에서도 후진함(bag `1212_1513`, 7.7 s 후진해 벽 충돌) |
| goal checker `xy_goal_tolerance` | 0.10 | 0.05 | 0.10 은 경로 끝 9 cm 앞에서 멈춤(bag `1212_1511`) |
| PathHandler `enforce_path_rotation` | false | true | lattice 가 계획한 제자리 회전 지점에서 멈춰 돎 |
| velocity_smoother `scale_velocities` | false | true | 후진 속도만 잘려 후진 호가 두 배로 급해짐 |

<br>

## costmap

| 항목 | develop | 지금 | 이유 |
|---|---|---|---|
| global footprint | `robot_radius: 0.17` | local 과 같은 사각형 | 회전 중심(바퀴 축 = `base_link`)이 차체 앞쪽이라 원으로는 뒤 모서리(0.264 m)를 놓침 |
| global inflation | 3.0 / 0.45 | 5.0 / 0.28 | 너무 넓다는 피드백. 0.28 은 외접 반경 0.278 m(기본 `footprint_padding` 0.01 포함) 이상이어야 Smac 의 빠른 footprint 검사가 켜짐 |
| local resolution | 0.025 | 0.01 | 2.5 cm 칸에서는 footprint 옆 1 cm 의 벽이 외곽선과 같은 칸에 들어가 충돌로 읽힘. RPP "collision ahead" 149 -> 17 회(bag `1212_1516` -> `1548`) |
| local inflation | 5.0 / 0.35 | 5.0 / 0.15 | 수거함 안 · 칸막이 사이에서 cost 가 RPP 를 막음 |
| `footprint_clearing_enabled` | - | true (local objects, global objects · static) | 로봇 밑의 지도 오차 칸이 "Start occupied" 를 내지 않게 |

<br>

## BT (`navigate_to_pose_no_spin.xml`)

- 경로 계획: `GridBased` 실패 시 전역 costmap 을 지우고 1 s 뒤 한 번 더, 그래도 실패하면 `AnyHeading`.
- 목표 `goal_reached_tol`(0.15 m) 안에서는 다시 계획하지 않는다. 도착 직전 재계획이 `AnyHeading` 으로 넘어가 다른 방향(−45°)으로 돌아 끝난 적이 있다(bag `1212_1546`).
- 위의 "다시 계획하지 않음" 은 경로가 있을 때만이다. 새 목표는 빈 `{path}` 로 시작해서, 로봇 0.15 m 안에 보낸 목표는 계획 없이 FollowPath 로 넘어가 "Requested path to follow is empty" -> "Goal was rejected by the action server" 로 끝났다(bag `20261212_163021_real_nav`, 8/8 회, FSM 이 물체를 blacklisted 로 버리고 NAV_STUCK). `GoalReached` 뒤에 `IsGoalNearby`(빈 경로면 실패)를 붙임.
- 목표가 로봇에서 0.5 m 안이면(새로 계획할 때만, `NearGoalStraightThenTurn`) 방향 없이(`AnyHeading`) 목표 위치까지 계획하고, 도착 자세 -> 목표를 `GridBased` 로 한 번 더 계획해 이어 붙인다. 두 자세가 같은 칸이라 Smac 은 목표 자세 하나만 돌려주고, 결과는 "목표 위치까지 간 뒤 제자리 회전"이다. Lattice 의 distance heuristic 이 전진만 하는 Dubins 거리(반경 0.20 m)라 제자리 회전을 모르고, 가까운데 방향이 다른 목표를 멀게 봐서 고리를 그렸다: 옆 0.24 m 재정렬이 167° 회전 + 0.65 m 아래로 내려갔다 올라오는 경로가 되고, 경로 전체가 shim `forward_sampling_distance` 0.3 m 안이라 shim 과 RPP 가 30 s 동안 좌우로 돌리기만 했다(bag `20261212_164519_real_nav`, CONFIRM 재정렬). 끝의 제자리 회전 sweep 은 planner 가 아니라 shim 이 검사하므로, FollowPath 실패 뒤 재계획(`ReplanAfterFailure`)은 원래대로 `GridBased` 를 쓴다.
- `FollowPath` 성공은 로봇이 현재 목표 0.15 m 안일 때만 인정한다. 새 목표의 계획이 실패하면 `{path}` 에 이전 경로가 남아, 그 끝에 닿자 0.75 m 떨어진 새 목표를 "성공" 으로 보고했다(bag `1212_1548`).
- FollowPath 실패 뒤 바로 다시 계획한다(이전 경로가 유효로 남아 같은 자리로 다시 가던 문제).
- Recovery: `RoundRobin wrap_around="true"`(Kilted 부터 기본 false 라 한 바퀴 뒤 포기), `NavigateRecovery` 12 회, BackUp 0.10 m 실패 시 DriveOnHeading 0.10 m, Wait 2 s.

<br>

## mission_fsm

- `COST_FREE` 90 -> 69: 전역 footprint 가 원(내접 0.17 m)에서 사각형(내접 0.08 m)으로 바뀌어 같은 거리(벽에서 0.20 m)를 유지.
- `free()` 가 footprint 외곽선이 lethal 에 안 닿는 방향(15° 간격)이 하나라도 있는지 본다. Smac 은 ALL_DIRECTION 에서도 외곽선이 lethal 이면 "Goal was in lethal cost".
- 탐색 목표 근처에 로봇이 설 자리가 없으면 그 view 를 건너뜀(60 s TIMEOUT 방지).
- 장애물 지도에서 footprint 에 닿는 물체 원을 뺌(`touches_footprint`, Isaac 미션에서 4 분 갇힘).
- `STANDOFF_COST_TOL` 10 -> 8.

<br>

## MPPI (`controller:=mppi` 일 때만)

- `PathAngleCritic.threshold_to_consider` 0.3 -> 0.15: GoalAngleCritic 이 0.15 m 부터 시작해 0.15~0.3 m 에서는 방향을 맞추는 critic 이 없었다(bag 12-11, 13 회 정지).

<br>

## EKF (`ekf:=true`, `config/ekf.yaml`)

- 이동은 바퀴(`/odom` vx · vy), 회전은 gyro(`/imu` yaw rate)만 쓴다. 바퀴 yaw rate 는 쓰지 않는다.
- 가중치는 메시지 covariance 로 정해진다. `/odom` twist 0.001(`bringup/config/controllers.yaml`), `/imu` 는 0 을 보내 robot_localization 이 1e-9 로 올려 써서 yaw 는 사실상 gyro 100 %.
- 제자리 회전에서 바퀴가 미끄러져 바퀴 yaw 가 gyro 와 최대 27° 어긋났던 것(bag 2026-12-10 1210_2) 때문에 만든 설정이다.

<br>

## 남은 문제

- **수거함 안에서 나가는 경로 없음**: 후진 primitive 를 막아서, 로봇이 수거함 안에서 안쪽을 보고 서 있으면 180° 돌 자리(뒤 모서리 원 0.278 m)가 없어 "no valid path found". BackUp 0.10 m 로는 못 빠져나옴(bag `1212_1554`, 80 s). 실제 미션은 수거함 안을 DOCK · UNDOCK 이 몰기 때문에 수동으로 수거함 안에 목표를 찍을 때만 생긴다. 후보: BackUp 0.25 m + DriveOnHeading 빼기, 또는 후진 primitive 를 큰 penalty 로 허용(그러면 RPP `allow_reversing` 과 `use_rotate_to_heading` 을 같이 못 씀).
- **벽에 붙은 목표**: 목표 방향에서 footprint 가 벽에 닿으면 `GridBased` 가 "Goal was in lethal cost", `AnyHeading` 은 재계획마다 다른 방향을 고른다(bag `1212_1548`). 수거함 안쪽 벽에서 0.21 m(뒤 모서리) 넘게 띄워 찍는다.
- **이웃 수거함으로 갈 때 돌아가는 경로**: (1.82, 0.47) -> (1.86, 0.99) 에서 왼쪽 x 1.50 까지 나갔다 돌아옴(bag `1212_1603`, 직선 0.52 m 에 0.98 m). 칸막이 앞의 inflation cost 를 피해 cost 0 인 곳에서 돌려는 것으로 보이며, `cost_penalty` 를 낮춰 보는 중.
- **AMCL yaw**: scan 과 지도는 중앙 2 cm(지도 한 칸)로 맞지만 +3~4° 돌렸을 때 더 잘 맞는 경우가 많았다(bag `1212_1554`, EKF 꺼짐).
- **Isaac LiDAR 0.40 m 사각**: RTX LiDAR 의 `omni:sensor:Core:minDistBetweenEchosM` 기본값 0.4 때문에 0.40 m 안이 안 보였다. 수정은 `simulation` 브랜치(`sim/build_robot.py`, `sim/waffle/payloads/sensors.usda`)에 있고 이 PR 에는 없다.
