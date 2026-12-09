# AUTOBOT 최종 보고서 (초안)

> 상태: 2026-12-09 기준 초안. 프로젝트 진행 중이라 결과 일부는 비어 있다. `TODO`는 채울 자리, `(이유 확인)`은 결정은 기록돼 있지만 이유가 남아 있지 않은 항목, `(추정)`은 기록에서 이유를 미루어 적은 항목이다. 둘 다 담당자 확인 후 지운다.

<br>

## 1. 개요

| 항목 | 내용 |
|---|---|
| 과제 | VLA로 재활용품을 분리수거하는 모바일 매니퓰레이터 |
| 기간 | 2026-11-27 ~ 2026-12-11 (최종 시연) |
| 로봇 | waffle-rmx52 = TurtleBot3 Waffle Pi + OpenMANIPULATOR-X(RMX52), LDS LiDAR, 손목 D435 |
| 연산 | 로봇 Raspberry Pi 4(ROS 2 bringup) + PC(Nav2, VLM, VLA 추론), Wi-Fi 연결 |
| 스택 | Ubuntu 24.04, ROS 2 Lyrical, Isaac Sim 6.2, LeRobot 0.7 |
| 모델 | VLA `lerobot/smolvla_base`, VLM `SmolVLM2-500M-Video-Instruct` |

<br>

## 2. 시스템 구성

```mermaid
flowchart LR
  subgraph Pi[Raspberry Pi]
    B[bringup<br/>OpenCR · LiDAR · D435]
  end
  subgraph PC
    N[Nav2<br/>AMCL + MPPI]
    L[recycling_localizer<br/>depth → 후보 3D 위치]
    V[vlm_node<br/>SmolVLM2 종류 판단]
    A[vla_node<br/>SmolVLA 접근]
    F[mission_fsm]
  end
  B -- scan · odom · TF --> N
  B -- 손목 depth --> L
  B -- 손목 color --> V
  B -- 손목 color · joint_states --> A
  L -- candidates · pose --> F
  F -- navigate_to_pose --> N
  F -- inspect --> V
  F -- pick --> A
  A -- arm trajectory --> B
  N -- cmd_vel --> B
```

| 패키지 | 하는 일 | 문서 |
|---|---|---|
| `bringup`, `hardware`, `description` | 실물/가상 로봇 기동, OpenCR hardware interface, URDF | [README](../README.md) |
| `navigation` | SLAM 지도, AMCL, Nav2, 순찰 | [nav_metrics.md](nav_metrics.md) |
| `perception` | 후보 위치(depth), 종류 판단(VLM) | [integration.md](integration.md) |
| `manipulation` | VLA 접근, 그리퍼 닫기 · 잡기 판정 | [integration.md](integration.md) |
| `mission` | 공정 FSM, 지시 · 확인 대화 | [integration.md](integration.md) |
| `sim/`, `twin/`, `teleop/` | Isaac 가상 로봇, digital twin, teleop | `simulation` 브랜치 |
| `vla/` | 데이터 변환, 학습, 드라이런 | [experiments.md](experiments.md), [data/teleop_v3.md](data/teleop_v3.md) |

<br>

## 3. 구성 요소별 결정과 결과

### 3.1 모델 선택

- **VLA = SmolVLA, VLM = SmolVLM2-500M을 따로 둔다.** SmolVLA 하나로 물체 판단까지 하려면 그만큼의 데이터셋을 만들 수 없다. 판단은 VLM에 나누고, VLM은 잘 안 되면 빼도 되는 보조로 둔다. 둘 다 작은 모델이라 노트북 GPU(8 GB)에서 추론된다 (VLA 추론 87 ms, VRAM 0.9 GB).

### 3.2 하드웨어와 통신

- **카메라는 손목 D435만 쓴다. 전방 Pi camera는 bringup 기본값으로 끈다 (`picam:=false`).** 발제가 손목 D435를 명시하고, VLA 학습 데이터도 손목 카메라 한 대다. VLM · VLA · localizer 모두 손목 영상만 구독해 전방 카메라를 쓰는 노드가 없다. (추정) 꺼 두면 Pi CPU와 Wi-Fi 대역폭이 남는다.
- **Pi는 bringup만, 무거운 계산은 PC.** (추정) Pi 4로는 Nav2 · VLM · VLA를 함께 돌릴 수 없다. 대신 센서와 명령이 Wi-Fi를 오가므로 아래 통신 결정이 따라온다.
- **영상은 JPEG 압축, depth는 뭉개지지 않는 형식.** raw 640×480 컬러가 Wi-Fi에서 `/joint_states`를 밀어내 teleop이 끊겼고, D435 compressed 영상도 39 % 유실됐다.
- **QoS: 센서 BEST_EFFORT, 명령 RELIABLE keep last 1, 상태 TRANSIENT_LOCAL.** Wi-Fi 재전송은 뒤 프레임까지 밀고, ros2_controllers는 명령 구독을 RELIABLE로 고정한다. 상세는 [qos.md](qos.md).
- **PC `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.** PC가 같은 Wi-Fi의 다른 domain 8 장비로 costmap · plan을 1–1.7 MB/s 보내, Nav2를 켜면 Pi ping이 수 초까지 늘었다.
- **Pi 제어 루프 50 Hz.** 100 Hz에서는 USB 왕복 때문에 매 주기 overrun이 났다.

### 3.3 주행 (Nav2)

- **위치 추정은 SLAM 지도 + AMCL.** (추정) 평면 경기장이고 LiDAR 지도가 있다.
- **지역 제어 MPPI, 전역 Smac 2D.** 실물 bag을 회차마다 분석해 튜닝했다. 처음에는 출발 방향을 맞추려고 rotation shim + MPPI를 썼다. 그런데 수거함 구석에서 둘이 번갈아 방향을 잡다 정지해서 MPPI 단독으로 바꿨다.
- **MPPI 후진 허용 (`vx_min` −0.08), `PreferForwardCritic`으로 전진 우선.** `vx_min` 0으로 막으면 샘플 절반이 0에서 잘리고 나머지는 validator가 거부했다. 그 결과 soft reset이 1028회 나고 순찰 구간이 전부 시간 초과됐다 (bag 12-09 `mission_1209_6`).

| 지표 (실물) | 수정 전 | 수정 후 | 바꾼 것 |
|---|---|---|---|
| `/cmd_vel` 0.5 s 초과 지연 | 발생 (최대 0.72 s) | 0건 | collision_monitor `base_shift_correction` 끔. Wi-Fi로 몰려 오는 odom을 기다리지 않는다 |
| controller 주기 경고 | 115 s에 115회 | 82 s에 1회 | local costmap 갱신 5 → 10 Hz, Nav2 composition |
| SLAM 지도 오차 · 도착 오차 | TODO | TODO | [nav_metrics.md](nav_metrics.md) 측정표로 채운다 |

### 3.4 대상 판단 (VLM)

- **"없음"은 depth 후보 유무로 판정한다.** VLM이 빈 바닥 crop에도 can 0.93을 낸다.
- **종류 점수 1·2등 차가 0.2 미만이면 모름 → REINSPECT.** 점수 차가 작을 때 오답이 몰린다. 틀리는 것보다 다시 보는 것이 낫다고 봤다.
- **지시 해석은 키워드 파서.** (이유 확인)

| 데이터 | 결과 |
|---|---|
| 실물 시연 첫 프레임 150장 | top1 0.91. 문턱 0.2 적용 시 정확 0.80 · 모름 0.19 · 틀림 0.01 |
| 평가 세트 (정상 · 모호 · 부재 각 3장면 이상) | TODO |

### 3.5 조작 (VLA)

- **VLA는 접근만 맡는다 (x 자세 → 잡기 직전, joint1–4).** 그리퍼 닫기 · 잡기 판정 · 들기는 FSM이 한다. 발제는 접근 · 집기 · 놓기 중 한 동작 이상을 VLA에 요구한다. 팀 teleop v3 데이터도 접근 구간만 담는다. 지시문은 `approach the {standing|lying} {can|bottle|carton}`.
- **명령 검사는 지금 관절 한계 clamp만 한다.** 속도 · 작업공간 검사와 거부 기록은 남은 일이다.
- **팔 처짐(sag) 보정은 bringup 기본값으로 끈다 (`sag_fit:=false`).** 보정을 끄면 관절값 = encoder 각도다. VLA 학습 데이터(보정 없는 리더-팔로워 teleop)와 같은 기준이어야 정책 입출력이 맞는다. 보정 게인도 우리 로봇에서 잰 값이라, 팀 팔(pa01) 데이터에 적용하면 누운 물체 끝 자세가 14–18 mm 낮게, 바닥 아래로 계산됐다.

| 버전 | 데이터 | 평가 | 결과 | 해석 |
|---|---|---|---|---|
| sim v1 (12-05) | sim 시범 313회, 종이팩 | sim, 학습에 없던 30곳 | 서 있음 87 %, 누움 7 %, 전체 47 % | 누움은 13/15가 쥐고 들었지만 기준 50 mm 미달. 교사의 들기 높이가 누움에서 62–64 mm로 낮았다 |
| sim v2 (12-07) | sim 1,000회, 6종 | sim | 낮음 (TODO 수치) | sim 시범만으로는 부족 → 실측 혼합으로 전환 |
| teleop_v3_2_s6k (12-08) | 실측 teleop 293회, 말차 4종 | 오프라인 드라이런 879 입력 | 통과 65.9 %, 끝점 오차 중앙 1.71 cm | 학습 회차라 일반화 성능은 아니다. 거부는 모두 한 스텝 0.20 rad 초과 |
| 실측 + sim v5 혼합 | 실측 + sim 1,474회 | 실물 | TODO | |

![sim v1 평가: 교사 시범과 정책의 들린 높이, 자세별 성공률](images/vla_sim_v1_eval.png)

*sim v1 평가. 왼쪽: 교사 시범(상자)과 정책(점)의 들린 높이. 누움은 정책이 50 mm 선 바로 아래에 몰린다. 오른쪽: 기준 v1 성공률과 참고 지표(30 mm 이상 유지).*

### 3.6 시뮬레이션과 데이터

- **가상 로봇은 실물과 같은 bringup(`mode:=virtual`)을 쓰고, OpenCR · 센서 · 물리만 sim으로 바꾼다.** 실물 ROS 스택을 그대로 검증할 수 있다. 펌웨어 로직을 손으로 다시 짜면 실물과 sim이 어긋난다.
- **B팀과 데이터 형식을 통일한다 (joint1–4, 10 fps, LeRobot v3).** (추정) 실물 teleop 수집이 병목이라 두 팀이 같은 형식으로 모아 양을 늘린다.
- **sim 데이터를 실측 teleop에 맞춰 섞는다.** sim 시범만으로 학습한 v2의 성공률이 낮았고, 실측만으로는 양이 부족하다. 섞으려면 sim 영상 · 궤적이 실측과 같은 분포여야 한다.

실측 383회와 sim 1,000회를 비교하니 길이 · 시작 자세는 같고, 끝 자세 높이 · 관절 속도 · 화질이 달랐다.

![실측·sim 데이터셋 비교: 길이, 끝 자세, 관절 속도, 지연, 밝기, 선명도](images/dataset_real_vs_sim.png)

*실측(주황) vs sim(초록). 누운 물체 끝 자세가 실측에서 더 낮고, 실측 궤적이 더 빠르며, sim 영상이 더 흐리다.*

그래서 sim v4 → v5에서 카메라 · 재질 · 교사를 실측 프레임에 맞췄다. 바닥 잔무늬 대비는 실측 대비 +54 % → −6 %, 캔 빨강 채도는 +72 % → +26 %가 됐다.

![실측·sim v4·v5 첫 프레임과 끝 프레임](images/frames_real_v4_v5.jpg)

*왼쪽부터 실측, v4, v5. 각 쌍은 첫 프레임과 끝 프레임.*

![이미지 지표: 실측 vs v4 vs v5](images/image_metrics_real_v4_v5.png)

*이미지 지표 중앙값(막대 = 사분위, 점선 = 실측). v5가 대부분 실측 점선에 붙는다.*

### 3.7 공정 (Mission FSM)

INIT(시작 점검) → PATROL → SCAN → GOTO_OBJECT → INSPECT → CONFIRM → APPROACH → PICK → NAV_TO_BIN → DOCK → PLACE → UNDOCK → (다음 물체 또는 RETURN_HOME) → DONE

- **CONFIRM에서 redirect는 no와 같이 처리한다 (이 물체는 건너뜀).** (이유 확인)
- **GOTO_OBJECT 정지 거리 0.30 m.** 시연 첫 프레임의 구도와 맞춘다.
- **수거함 도킹은 LiDAR 앞 거리로 한다.** (이유 확인)

상태별 구현과 플로우차트 대조는 [integration.md](integration.md)에 있다.

<br>

## 4. 전체 공정 지표

| 지표 | 실물 | sim |
|---|---|---|
| 자율 성공률 | TODO | TODO |
| 처리량 | TODO | TODO |
| 사이클 타임 | TODO | TODO |
| 배치 오차 (mm) | TODO | TODO |
| 개입 · 보류 회차 | TODO | TODO |

<br>

## 5. 남은 일

- [ ] 실물에서 물체 하나로 전체 공정 연결 (VLA 체크포인트 + VLM venv)
- [ ] 실측 + sim 혼합 VLA 학습과 실물 평가
- [ ] 공정 지표 측정과 bag 기록, 다른 팀원 재계산
- [ ] 안전 검사: VLA 명령 속도 · 작업공간 검사와 거부 기록
- [ ] VERIFY_PLACE, ESTOP, 장애물 우회
- [ ] 세부 목록은 [integration.md](integration.md) "남은 일"
