# 기여 기록 — Gyujion (미션 FSM · 인지 연결 · 주행 통합)

> 발제 개인 평가용 초안. `TODO` 는 본인이 채움. 저장소: https://github.com/Gyujion/autobot-smrt-rycl · 날짜별 기록: [`docs/reports/`](reports/)

## 역할
- 미션 FSM(`ros_ws/src/mission/scripts/mission_fsm.py`): 탐색 → VLM 판별 → 접근 → VLA PICK → 수거함 이동 · 도킹 · 놓기 → 놓은 뒤 확인의 상태 연결
- 인지 연결: localizer(D435 depth → map 3D 위치 · 높이 · 긴 축) 와 VLM(종류 · 자세) 역할 분리, 수거함 AprilTag 칸 인식
- 주행: Nav2 · costmap 조정, FSM 직접 주행(APPROACH, DOCK, 캔 칸 옆 도킹), 막힘 복구
- 실물 bag 분석과 원인 추적(12-09 ~ 12-12 실물 미션 60 회 넘게), 기록 재현 도구

## Pull Request
| PR | 날짜 | 내용 |
|---|---|---|
| [#46](https://github.com/Gyujion/autobot-smrt-rycl/pull/46) | 12-09 | feat/integration → develop: 실물 미션 통합(12-09 디버깅 8건, `docs/reports/2026-12-09_mission_debug.md`) |
| `TODO` | 12-12 | fix/real-run-1212 → develop: Lattice 주행 수정, 미션 정렬 · 충돌 감시, VLA 기록(`/autobot/vla_log`), VERIFY_PLACE, `replay_check.py` |

12-10 ~ 12-12 작업 대부분은 PR 없이 develop 에 직접 병합했다(아래 커밋). 남은 작업은 PR 로 올리고 리뷰를 받는다.

## 주요 커밋 (`git log --author=Gyujion`)
| 날짜 | 커밋 | 내용 |
|---|---|---|
| 12-09 | `318c53d` `91d6c32` `de640bf` | LoRA VLM 객관식 판별 기본, localizer = 위치 · VLM = 종류 분리, 잃어버린 물체 다시 찾기 |
| 12-10 | `05de3c9` `17b06b4` | 안 본 바닥 탐색(explore.py), 상자 가림 · 부분 수거 질문 |
| 12-10 | `460d9f3` `740e17e` `42a6daa` | 수거함 벽 위로 IK 놓기 · LiDAR 도킹 · EKF, 누운 물체 축 정렬, 가까운 물체 장애물 유지 |
| 12-11 | `63cfd4c` `4407e22` | v8 VLM 라벨 · 캔 칸 진입, 캔 칸 옆 도킹 · 높이 자세 · v9 VLM |
| 12-11 | `75116ad` `235b55b` `aff8af4` | AprilTag 수거함(PnP), carton reorient 연결, 진입로 검사 · 몸통 진로 감시, 수거함 지도 고정 · 태그는 종류만 |
| 12-12 | `bb6529b` `c856eee` `1f07a55` | 가까운 목표 · 빈 경로 · shim/RPP 충돌 수정, realign · 충돌 감시 · VLM 매칭, run.launch.py |
| 12-12 | `TODO` | VLA 회차 기록 · VERIFY_PLACE · replay_check.py |

## 직접 시험한 회차
| 회차(bag) | 용도 | 조건 · 기대 | 결과 |
|---|---|---|---|
| `20261211_192258_mission_1211_14` | 연습 | 3종 무작위 | 3종 모두 수거, 676 s |
| `20261212_181342_real_nav` | 연습 | 3종 | 3종 모두 수거, 506 s |
| `20261212_192742_real_nav` | 연습 | 수거함 섞은 배치, 태그로 칸 인식 | 3종 모두 수거, 532 s |
| `TODO` | 평가 단위 / 평가 전체 | | |

## 다른 팀원 PR 리뷰
| PR | 검토한 코드 · 목적 | 의견 · 검증 |
|---|---|---|
| [#62](https://github.com/Gyujion/autobot-smrt-rycl/pull/62) | `vla_pick_server.py` 회차 요약을 `/autobot/vla_log` 로 | 병합하며 `docs/experiments.md` 의 R-C1 ~ R-C6d 기록이 지워지는 것을 발견해 보존(develop `a9e3457`). `TODO`: PR 에 코멘트로 남기기 |
| `TODO` | | |

## 시스템 설명 (회차 `20261212_192742_real_nav`)
- 입력: localizer 후보(map x, y · 꼭대기 높이 · 긴 축), VLM 판별(종류 · 자세), 수거함 태그(칸 ↔ 종류), Nav2 결과, VLA PICK 결과, 그리퍼 전류
- 출력: Nav2 목표 · FSM 직접 주행 속도(`/cmd_vel_smoothed`), VLA 목표(`/manipulation/pick`: 종류 · 꼭대기 높이), 그리퍼 · 팔 궤적, `/mission/state` · `/mission/event`
- 예: `TODO`(한 물품을 골라 INSPECT 의 VLM 답 → APPROACH 정지 거리 → PICK → 칸 → 놓기 까지 bag 시각과 함께)
