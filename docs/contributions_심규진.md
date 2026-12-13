# 기여 기록 — 심규진 (GitHub: Gyujion) · 미션 FSM · 인지 연결 · 주행 통합 · 평가 · 기록 재현

> 발제 개인 평가(구현 · 직접 시험 · 타인 코드 리뷰 · 시스템 설명)용. 저장소: https://github.com/Gyujion/autobot-smrt-rycl · 날짜별 기록: [`docs/reports/`](reports/) · 결과 원본: [`docs/submission/results.md`](submission/results.md) · 리포트: [`docs/submission/report.md`](submission/report.md)

## 역할
- 미션 FSM(`ros_ws/src/mission/scripts/mission_fsm.py`): 탐색 → VLM 판별 → 접근 → VLA PICK → 수거함 이동 · 도킹 · 놓기 → 놓은 뒤 확인의 상태 연결
- 인지 연결: localizer(D435 depth → map 3D 위치 · 높이 · 긴 축) 와 VLM(종류 · 자세) 역할 분리, 수거함 AprilTag 칸 인식
- 주행: Nav2 · costmap 조정, FSM 직접 주행(APPROACH, DOCK, 캔 칸 옆 도킹), 막힘 복구
- 평가 · 기록: 미션 명세서 v1 · v2, VLA 회차 기록(`/autobot/vla_log`), 놓은 뒤 확인(VERIFY_PLACE), bag 재현 도구(`replay_check.py`), VLM 단위 시험 도구(`vlm_unit.py`), 결과표 · 최종 리포트

## 1. 구현 (Pull Request · 커밋)

| PR | 날짜 | 내용 |
|---|---|---|
| [#46](https://github.com/Gyujion/autobot-smrt-rycl/pull/46) | 12-09 | feat/integration → develop: 실물 미션 통합(12-09 디버깅 8건, `docs/reports/2026-12-09_mission_debug.md`) |
| [#65](https://github.com/Gyujion/autobot-smrt-rycl/pull/65) | 12-12 | fix/real-run-1212 → develop: Lattice 주행 수정, 미션 정렬 · 충돌 감시, run.launch.py, VLA 회차 기록, VERIFY_PLACE, `replay_check.py` |

12-10 ~ 12-11 작업 대부분과 12-13 제출 작업은 PR 없이 develop · main 에 직접 병합했다(아래 커밋, 12-13 은 `gh` 가 없어 git 으로 병합).

| 날짜 | 커밋 | 내용 | 동작 확인 |
|---|---|---|---|
| 12-09 | `318c53d` `91d6c32` `de640bf` | LoRA VLM 객관식 판별 기본, localizer = 위치 · VLM = 종류 분리, 잃어버린 물체 다시 찾기 | 12-09 실물 미션 |
| 12-10 | `05de3c9` `17b06b4` | 안 본 바닥 탐색(explore.py), 상자 가림 · 부분 수거 질문 | 12-10 실물 |
| 12-10 | `460d9f3` `740e17e` `42a6daa` | 수거함 벽 위로 IK 놓기 · LiDAR 도킹 · EKF, 누운 물체 축 정렬, 가까운 물체 장애물 유지 | 12-10 실물 |
| 12-11 | `63cfd4c` `4407e22` | v8 VLM 라벨 · 캔 칸 진입, 캔 칸 옆 도킹 · 높이 자세 · v9 VLM | 12-11 실물 |
| 12-11 | `75116ad` `235b55b` `aff8af4` | AprilTag 수거함(PnP), carton reorient 연결, 진입로 검사 · 몸통 진로 감시, 수거함 지도 고정 · 태그는 종류만 | 12-11 실물 |
| 12-12 | `bb6529b` `c856eee` `1f07a55` | 가까운 목표 · 빈 경로 · shim/RPP 충돌 수정, realign · 충돌 감시 · VLM 매칭, run.launch.py | 12-12 실물 3 회 |
| 12-12 | `4820443` | VLA 회차 기록(`/autobot/vla_log` · `/autobot/vla_image`), VERIFY_PLACE(그리퍼 분리 + VLM), `replay_check.py`, 제출 문서 틀 | bag `20261212_203658_real_nav`: 3 회차 245 스텝 재계산 일치 |
| 12-12 | `21a21f6` | 놓은 뒤 확인 때 카메라를 투하점 쪽으로 숙임(`aim_camera`), 실물 실행 자동 yes(`auto_confirm`) | 12-12 실물: placed 처음 나옴 |
| 12-12 | `66030fc` | 미션 명세서 v1 고정(허용 오차 100 mm 등) | - |
| 12-13 | `ab65f93` | 명세 v2: 놓은 뒤 확인을 칸 영역 판정(`cell_hits`)으로, `replay_check` 도 같은 규칙으로 재계산 | 기록 bag 5 건 v2 재판정 5/5 placed, v2 평가 3 회 placed 7/9 |
| 12-13 | `d7ad500` `632e0ac` | v2 평가 결과 · VLM 단위 시험 · 최종 리포트, `vlm_unit.py`, 시연 커밋 기록 | v2 평가 3 회 · VLM 9 장면 |
| 12-13 | `1165fc7` | develop → main 병합(시연 커밋, 12-13 16:54) | main 의 `ros_ws` · `docs` = 작업 브랜치 |

12-12 ~ 12-13 커밋 일부는 AI 코딩 도구(Claude Code)와 함께 작성했다(커밋 메시지의 `Co-Authored-By`). 시험 조건 설계, 실물 배치 · 실측, 판정 기준 결정과 결과 확인은 본인이 했다.

## 2. 직접 시험한 회차

시험 전에 결과표에 용도 · 시작 배치(물품 · map 좌표 · 세움/누움 · 칸 ↔ 종류) · 기대값을 먼저 적고 실행했다. 원본 = bag `~/autobot_data/bags/<회차 ID>`.

| 회차(bag) | 용도 | 조건 · 기대 | 결과 |
|---|---|---|---|
| `20261211_192258_mission_1211_14` | 연습 | 3종 무작위 | 3종 모두 수거, 676 s |
| `20261212_181342_real_nav` | 연습 | 3종 | 3종 모두 수거, 506 s |
| `20261212_192742_real_nav` | 연습 | 수거함 섞은 배치, 태그로 칸 인식 | 3종 모두 수거, 532 s |
| `20261212_212242_real_nav` | 평가 전체(v1) | 캔 세움 · PET 누움 · 종이팩 누움, 기대 3종 placed | 중단(SENSOR_STALE, Pi 전원), 263 s |
| `20261212_215355_real_nav` | 평가 전체(v1) | 캔 누움 · PET 세움 · 종이팩 누움 | 미확인(놓기 2건 unverified → v2 로 판정 규칙 수정), 392 s |
| `20261213_154810_real_nav` | 평가 전체(v2-1) | 캔 세움 (0.39, 1.47) · PET 세움 · 종이팩 누움 | 미확인(PET 오분류), 390 s, 3D 8~65 mm |
| `20261213_160108_real_nav` | 평가 전체(v2-2) | 캔 누움 (1.17, 0.14) · PET 세움 · 종이팩 누움, 칸 바꿈 | 미확인(PET 오분류), 412 s |
| `20261213_161425_real_nav` | 평가 전체(v2-3) | 캔 세움 · PET 누움 · 종이팩 누움, 칸 바꿈 | 실패(PET 배치 135 mm > 100), 421 s, 놓기 3/3 placed |
| `20261213_163636_vlm_unit2` | 평가 단위(VLM) | 정상 · 모호 · 부재 각 3 장면, 장면별 정답을 실행 전에 정함 | 정상 3/3 · 모호 1/3 · 부재 3/3 |

- 세움 / 눕힘 VLA 비교: 같은 캔을 `20261213_154810`(세움, VLA `mission_1213_155058`) · `20261213_160108`(누움, `mission_1213_160355`) 에서 시험 — 리포트 6절.
- 실패 · 중단 · 미확인 회차도 모두 결과표에 남겼다. VLM 1차 시험은 bag 녹화 명령 오류로 영상이 없어, 2차를 공식으로 하기로 2차 전에 결과표에 적었다.

## 3. 다른 팀원 PR 리뷰

| PR | 검토한 코드 · 목적 | 의견 · 검증 |
|---|---|---|
| [#62](https://github.com/Gyujion/autobot-smrt-rycl/pull/62) (feat/vla-log-bag) | `vla/robot/vla_pick_server.py` 의 VLA 회차 요약(run_summary)을 `/autobot/vla_log` 로 발행 — 명령문 · 시작 자세 거부처럼 chunk 전에 끝난 회차도 bag 에 남기려는 변경 | 병합하며 `docs/experiments.md` 의 R-C1 ~ R-C6d 시험 기록이 지워지는 것을 발견해 보존(develop `a9e3457`). 이 run_summary 형식을 미션 `vla_node.py` 의 회차 기록에도 맞춰 `replay_check.py` ③ 이 두 경로를 같은 방식으로 읽게 함. **`TODO`(본인): 위 내용을 PR #62 에 리뷰 코멘트로 남기기** |
| `TODO`(본인) | 다른 팀원 PR 하나 더 | |

## 4. 시스템 설명 — 회차 `20261213_161425_real_nav`(v2-평가 3), 종이팩

담당 기능: 미션 FSM. 받는 입력 = localizer 후보(map x, y · 높이 · 긴 축), VLM 판정(종류 · 자세 · 화면 점), 수거함 태그(칸 ↔ 종류), Nav2 결과, VLA PICK 결과, 그리퍼 위치 · 전류. 내보내는 출력 = Nav2 목표, FSM 직접 주행 속도, VLA 목표(`/manipulation/pick`: 종류 · 자세), 그리퍼 · 팔 궤적, `/mission/state` · `/mission/event` · `/mission/verify`.

| bag 시각 (s) | 단계 | 앞 단계에서 받은 것 → 다음 동작 |
|---|---|---|
| 시작 | INIT | `clean all`(16:16:10) → 홈에서 태그 읽음: 종이팩 = 남쪽 칸(원래 캔 칸 자리) |
| 137.4 | GOTO_OBJECT | localizer 후보 (0.379, 1.450) → Nav2 로 그 앞 0.30 m |
| 146.7 → 148.6 | INSPECT | VLM 원답 "carton lying 63 21" → 후보 투영점과 100 px 안 → carton · lying 선택 |
| 148.6 | CONFIRM → APPROACH | auto_confirm yes → 같은 후보의 3D 위치를 따라 정지 거리까지 직접 주행 |
| 154.2 → 172.0 | PICK | VLA `mission_1213_161702` "approach the lying carton", 84 스텝 · 잘린 스텝 0 → 그리퍼 닫기 · 전류 판정 잡음 |
| 172.0 → 183.9 | NAV_TO_BIN | 태그로 읽은 종이팩 칸 준비 위치로 Nav2 |
| 183.9 → 200.4 | DOCK → PLACE | LiDAR 로 칸 앞에 붙음 → 투하점 (2.10, 0.499) 위에서 IK 로 놓음 |
| 217.7 | VERIFY_PLACE | 그리퍼 전류 0 A(분리) + 새 영상 VLM "carton lying 59 75" 가 그 칸 바닥 안(`cell_hits`) → placed → 다음 물체(PATROL) |

- 결과: 3D 위치 오차 28 mm(줄자 (0.36, 1.47)), 배치 오차 71 mm(허용 100 mm 안). 같은 회차의 PET 는 놓은 뒤 뒷벽까지 굴러 135 mm 로 허용 밖 → 회차는 실패.
- 한계: 모호 장면(같은 종류 2개)을 보류하는 규칙이 없고(VLM 단위 시험 모호 1/3), 장애물 정지 · 우회 단위 시험과 SLAM 벽 실측은 하지 못했다.
