# 미션 명세서 v1 (초안)

> `TODO` 칸은 첫 평가 회차 **전에** 팀이 채우고 고정한다. 고정 뒤 기준을 바꾸면 아래 "변경 이력"에 새 버전 · 이유 · 적용 회차를 적고 영향받는 시험을 다시 한다.

| 항목 | 내용 |
|---|---|
| 버전 | **v2** · 고정 일시 2026-12-12 22:15 (v1: 21:20, 코드 `21a21f6`) · 시연 커밋 main `1165fc7`(12-13 16:54, 코드 = `ab65f93`) |
| 미션 한 문장 | 경기장 바닥에 무작위로(세움 · 누움) 놓인 **캔 · PET · 종이팩 3개**를 찾아, 각 물품을 AprilTag 로 확인한 **같은 종류의 수거함 칸**에 넣는다. |
| 문제 · 출처 | 재활용 선별장의 품목별 분리 투입(혼합 폐기물에서 품목을 골라 지정 용기로). 실제 사례 출처: 재활용 선별시설(MRF) 개요 https://en.wikipedia.org/wiki/Materials_recovery_facility . 이 미션은 그 일부를 줄인 실습 상황이다. |
| 장비 | TurtleBot3 Waffle Pi + RMX52 4축 팔 + 그리퍼, 손목 RealSense D435(RGB-D), 360° LiDAR, PC(GPU: VLM · VLA) |
| 공통 맵 | 선정 도면 map_6(추첨된 공통 맵), SLAM 지도 `ros_ws/src/navigation/maps/map_6_arena.yaml`(Cartographer, 0.02 m/칸) |
| 시작 상태 | 로봇: 시작 마크 (0.55, 0.55) m, +X 방향, 팔 stow. 물품: 회차마다 위치 · 세움/누움 무작위(벽에서 10 cm 이상, 서로 40 cm 이상), 시작 사진 · 좌표를 회차 기록에. 수거함: 칸 자리 고정(지도 좌표: can 칸 y 0.38~0.62, PET 칸 0.84~1.08, carton 칸 1.30~1.54, 입구 x 2.00, 뒷벽 2.23), **어느 칸이 어느 종류인지는 회차마다 바꿈**(칸 안 뒷벽 AprilTag tag36h11 47 mm: 30 can · 31 PET · 32 carton) |
| 작업 지시 | chat 에 `clean all`(세 종류 모두) 또는 `pick up the <can|pet|carton>`(한 종류). 회차 시작 = 지시 입력 시각 |
| 공정 순서 | 홈에서 수거함 태그 읽기(칸 → 종류) → 홈 둘러보기 · 안 본 바닥 탐색 → 후보 앞으로 이동(Nav2) → **VLM 판별**(INSPECT) → 누운 물체는 축 방향으로 정렬 → **3D 위치로 접근**(APPROACH, FSM 직접 주행) → **VLA 접근**(PICK) → 그리퍼 닫기 · 잡기 판정 → 수거함으로 이동(Nav2) → 도킹 → 놓기(IK) → **놓은 뒤 확인**(VERIFY_PLACE) → 다음 물품 → 다 넣으면 홈 |

## 기술 역할

| 단계 | 담당 | 입력 → 출력 |
|---|---|---|
| 대상 판단 | VLM: SmolVLM2 LoRA v9(`vlm_node.py`, 목록 모드) | 손목 컬러 + 지시 → 물체 목록(종류 · 자세 · 화면 점) → 투영한 후보와 100 px 안이면 그 종류, 아니면 '모름' |
| 3D 위치 | `recycling_localizer.py`: D435 aligned depth 포인트 클라우드 → 촬영 시각 TF 로 map | 후보 (x, y) m · 꼭대기 높이 · 긴 축 yaw, 정면 물체의 base_footprint 거리 |
| 이동 | SLAM 지도 + Nav2(Smac Lattice, rotation shim + RPP, collision_monitor), AMCL + EKF | 목표 자세 → 도착 / 실패 |
| 접근 | **VLA: SmolVLA 미세조정 `autobot_v1`**(`vla_node.py`, 10 Hz, 최대 150 스텝) | 손목 컬러 + 관절 + 지시문 "approach the {standing|lying} {can|bottle|carton}" → 관절 목표 |
| 집기 · 놓기 | 기존 제어: 그리퍼 닫기(전류 판정), 놓기 IK(`mission_fsm.py` PLACE) | - |
| 상태 연결 | `mission_fsm.py`(FSM) | `/mission/state` · `/mission/event` |

## 판정

| 항목 | 기준 |
|---|---|
| **정상** | 지시 종류의 물체 하나가 보이는 장면 → VLM 이 그 종류를 선택 → CONFIRM → APPROACH 로 진행 |
| **부재** | 후보 자리에 물체가 없음(빈 바닥 · 상자만) → VLM `nothing`/`box` → ignored / obstacle, 이동 · 집기 안 함 |
| **모호** | 후보 하나로 대상을 특정할 수 없는 장면(물체 둘이 겹치거나 붙어 VLM 답이 투영한 후보와 매칭되지 않음, VLM 확신 부족) → '모름' → REINSPECT(제자리 회전 후 다시 봄) 1회 → 그래도 모름이면 **보류(blacklisted)**, 그 자리 이동 · 집기 차단. |
| VLA 허용 범위 | 관절 목표를 URDF 한계(joint1 ±2.827, joint2 −2.1~1.571, joint3 −1.83~1.55, joint4 −1.53~2.18 rad)로 자름(잘린 스텝은 `/autobot/vla_log` clipped 로 기록). **범위 밖 후보 거부(미전송)는 단독 VLA 시험(`vla_pick_server.py` 어댑터 v1.2-4d: 범위 · 속도 · 손끝 높이 검사)으로 검증** |
| 물품 성공 | 그 물품이 지정 칸 안에 있고(새 관측 VERIFY_PLACE = placed, 또는 사람이 확인), 배치 오차가 허용 안 |
| 회차 성공 | 사람 개입 없이 지시한 물품을 모두 성공 |
| 놓은 뒤 확인(v2) | 그리퍼 분리(연 직후 위치 · 전류) + 손목 카메라를 투하점 쪽으로 숙인 새 영상에서 VLM 목록 답의 **지정 종류 물체 점이 그 칸 바닥 영역 안**(점 시선과 칸 바닥 높이 0.03 m 평면의 교점: x 1.97 ~ 2.35, y 칸 안쪽 ± 0.03 m)이면 placed (`mission_fsm.cell_hits` · `place_verdict`). v1 은 투하점 투영과 100 px 안 매칭 |
| 미확인 | 놓은 뒤 영상으로 확인 못 함(VERIFY_PLACE = unverified) 또는 최종 위치 관측 불가 |
| 실패 | 다른 칸에 넣음 · 바닥에 내려놓음(PUT_DOWN) · 못 찾음 · 집기 실패 blacklisted · 중단 |

## 측정

| 항목 | 방법 |
|---|---|
| 배치 오차 | 칸 안 목표점(투하점 `drop` 좌표, `/mission/verify`) 과 놓인 물체 중심의 거리, 줄자 mm. 허용: 칸 안(옆벽 · 뒷벽 안쪽)이고 투하점에서 100 mm 이내. 실측: 물체 중심의 뒷벽(동쪽) 거리 · 남쪽 벽 거리(줄자, mm) → map 좌표(x = 2.25 − 뒷벽 거리, y = 남쪽 벽 거리 − 0.01) |
| 3D 위치 오차 | localizer 후보 (x, y)(map, m) 과 줄자로 잰 물체 중심 실측의 차이(mm) |
| 사이클 타임 | `clean all` 입력(`/mission/state` INIT → PATROL) 부터 DONE 또는 중단까지(s) |
| 자율 성공률 | 개입 없이 완료가 확인된 회차 ÷ 평가용 전체 공정 회차 |
| 처리량 | 자율 완료한 지시 수 ÷ 전체 공정 평가 회차 사이클 타임 합(시간) |

## 재시도 · 개입

| 항목 | 한도(자동) |
|---|---|
| VLM REINSPECT | 1회 |
| PICK(VLA 접근 + 잡기) | 2회(재시도 1회, 사이에 자세 다시 확인 · 축 재정렬) |
| APPROACH | 20 s, 진로 막힘이면 옆 진입 1회 |
| 수거함 이동 | 2회, 그다음 PUT_DOWN |
| 도킹 | 팔이 안 닿으면 다시 도킹 1회 · 옆 도킹 2회 |
| 수동 개입 | 시작 뒤 사람이 지시 · 대상 · 물체 · 로봇 위치를 바꾸면 시각 · 이유를 기록하고 그 회차는 자율 성공에서 뺌. 수동 복구 뒤 처음부터 다시 하면 새 회차 ID |
| 안전 정지 | 충돌 · 낙하 위험이면 launch 터미널 Ctrl+C(Nav2 취소 · 바퀴 0), 중단 단계와 원인 기록 |

## 회차 ID · 기록

- 회차 ID = bag 폴더 이름 `~/autobot_data/bags/<YYYYmmdd_HHMMSS>_real_nav`(bag `meta.txt` 에 레포 커밋). VLA 회차 ID 는 `/autobot/vla_log` 의 `mission_MMDD_HHMMSS`.
- bag 에 남는 것: 상태 전이 · 판단(`/mission/*`), VLM 판정 영상 · 답(`/perception/inspect_image` · `inspect_result`), VLA 입력 영상 · 원출력 · 전송값(`/autobot/vla_image` · `/autobot/vla_log`), 보낸 관절 명령, 놓은 뒤 확인(`/mission/verify`), TF · 지도 · LiDAR.

## 변경 이력

| 버전 | 일시 | 바뀐 것 | 이유 | 적용 회차 |
|---|---|---|---|---|
| v1 | 2026-12-12 21:20 | 최초 고정 | - | 평가 1 · 2회차 |
| v2 | 2026-12-12 22:15 | 놓은 뒤 확인: 투하점 100 px 매칭 → 칸 영역 판정(`cell_hits`). 다른 기준(허용 오차 · 재시도 · 성공 조건)은 그대로 | 평가 1 · 2회차 놓기 5건 중 3건 unverified: 물체가 굴러 투하점보다 5~7 cm 안쪽(실측 x 2.15~2.17)에 멈추고 20~30 cm 에서 내려다보면 100 px 넘게 벌어짐. v1 회차의 판정은 바꾸지 않음(결과표 그대로), 기록 bag 으로 v2 규칙을 돌리면 5건 모두 placed(참고) | 평가 3회차부터(전체 공정 평가를 v2 로 다시 수행) |
