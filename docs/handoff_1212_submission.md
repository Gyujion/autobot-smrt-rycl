# 인계: 12-12 밤 — 제출 준비 상태 (`fix/real-run-1212`)

브랜치 `fix/real-run-1212`(`21a21f6`), develop 보다 1 커밋 앞(develop 은 PR #65 까지). 앞선 인계: [`handoff_1212_real_run.md`](handoff_1212_real_run.md)(주행 · 미션 · 시뮬), 날짜별 기록: [`reports/2026-12-09.md`](reports/2026-12-09.md) ~ [`2026-12-12.md`](reports/2026-12-12.md).

## 마감

- **12/13(일) 23:59**: 시연 커밋을 `main` 에 병합하고 커밋 번호 기록(지금 main 은 12/03, develop 보다 300 커밋 넘게 뒤). 평가 회차는 이 커밋으로 찍어야 함(마감 뒤 코드로 만든 결과는 채점 제외).
- **12/14**: 최종 산출물 제출(프로젝트명 · GitHub · 팀 노션 링크, 영상 · bag 링크).

## 이번에 넣은 것 (제출 기록용)

| 무엇 | 어디 | 상태 |
|---|---|---|
| VLA 회차 기록: `/autobot/vla_log`(run_start · step: 원출력 raw · 전송값 cmd · clipped · sent · run_summary), `/autobot/vla_image`(모델이 본 영상) | `ros_ws/src/manipulation/scripts/vla_node.py` | 실물 확인(bag `20261212_203658_real_nav`: 3 회차 245 스텝 재계산 전부 일치) |
| VERIFY_PLACE: 연 직후 그리퍼 위치 · 전류(분리) + 투하점 VLM 확인 -> `place_verdict()` placed / unverified / not_released, `/mission/verify` | `mission_fsm.py` | 실물 1 회: 분리는 정상, 3/3 unverified(카메라가 수평이라 투하점 off-image) |
| 위 문제 수정: 확인 때 joint4 를 숙여 투하점을 카메라 가운데로(`aim_camera`, 최대 1.0 rad) | `mission_fsm.py` (`21a21f6`) | **실물 미확인** |
| 실물 실행 자동 yes(`auto_confirm:=true`): 대상마다 사람 yes = 수동 개입이 되지 않게 | `run.launch.py` (`21a21f6`) | **실물 미확인** |
| bag 재현: ② 선택 · 보류(vlm_node.nearest) ③ VLA 전송값(vla_node.LIMITS + 실제 궤적) ④ 배치(place_verdict) 재계산 · 대조 | `ros_ws/src/mission/scripts/replay_check.py` | 동작 확인 |
| PR #62(VLA run_summary, 단독 시험 서버) | develop `a9e3457` | 병합(experiments.md 기록 보존) |
| 제출 문서 틀 | `docs/submission/`: `mission_spec.md`(명세서 v1 초안) · `results.md`(결과표) · `replay.md`(재현 절차 · 표) · `run.md`(실행 · 정지 · 초기화) | `TODO` 남음 |
| 개인 기여 초안 | `docs/contributions_심규진.md` | 12-13 작성(리뷰 코멘트 TODO) |

결정: 미션 VLA 에 **범위 밖 거부 규칙은 넣지 않음**(실물 동작 바뀔 수 있음). 거부 근거는 팀원 단독 시험(`vla/robot/vla_pick_server.py`, 어댑터 v1.2-4d, `docs/experiments.md` R-C1 · R-C2)으로.

## 실행 (자세히는 `docs/submission/run.md`)

```bash
# Pi
cd ~/git/autobot-smrt-rycl/ros_ws && ./start.sh odom_tf:=false
# PC
cd ~/git/autobot-smrt-rycl/ros_ws && source install/setup.bash
ros2 launch waffle_mission run.launch.py mode:=real        # Nav2 -> 미션 -> bag(~/autobot_data/bags/<시각>_real_nav) · dashboard · chat
# chat: clean all
ros2 topic echo /mission/verify --field data              # 놓을 때마다 verdict
python3 src/mission/scripts/replay_check.py ~/autobot_data/bags/<bag>   # 끝난 뒤 재현 판정
```

- 회차 = 시작 상태에서 `clean all` 부터 DONE · 실패 · 중단까지 한 판. 회차 ID = bag 폴더 이름. 새 회차 = 새 launch(새 bag).
- 회차마다 **수거함 칸을 비움**(남은 물건이 있으면 놓은 뒤 확인이 틀림), 시작 배치 사진.

## 남은 일 (순서대로)

1. **실물 1 회 확인**(연습): 놓은 뒤 팔이 칸 쪽으로 숙여 보는지 · 손끝이 벽에 안 닿는지, `/mission/verify` 에 `placed` 가 나오는지, CONFIRM 이 안 묻는지. 계속 unverified 면 bag 의 `/perception/inspect_image` 로 무엇을 봤는지 확인.
2. **명세서 v1 고정**(`docs/submission/mission_spec.md`): 허용 오차 mm, 문제 출처, 모호 정의(초안: VLM 답이 후보 하나로 특정 안 됨 -> REINSPECT 1 회 -> 그래도 모르면 보류), 고정 커밋.
3. **촬영 · 측정**(모두 bag, 회차 ID · 시작 사진, 시작 전에 용도 · 기대값 기록):
   - VLM 단위: 정상 · 모호 · 부재 각 서로 다른 장면 3 개 이상(최초 판단 · 후속 차단)
   - 장애물: 길에 상자 -> 정지 · 재계획 · 우회 · 재개 2~3 회(전체 공정과 따로)
   - 3D 위치: 물체 3~5 개 localizer 좌표 vs 줄자 실측(mm)
   - SLAM: 벽 사이 거리 2~3 곳 실측 vs 지도(서 −0.01 · 동 2.25 · 남 −0.01 · 북 1.89, I1 끝 y 0.39)
   - VLA: 같은 물품 다른 위치에 세움 1 회 · 누움 1 회
   - **전체 공정 평가 3~5 회**: 시작 전에 '평가' 지정, 실패 · 중단 · 개입도 기록, 배치 오차 mm
4. `fix/real-run-1212` -> develop(PR) -> **main 병합, 커밋 번호 기록(12/13 23:59 전)**.
5. 결과표(`results.md`) 채우기: 자율 성공률 · 사이클 타임 · 처리량 · 배치 오차.
6. **다른 팀원**이 bag 으로 `replay_check.py` -> 재현표(`replay.md`).
7. 팀원 각자 `contributions.md`(본인 PR · 직접 시험 회차 · 타인 PR 리뷰 · 시스템 설명). Gyujion 은 PR 이 #46 · #65 뿐: 이후 작업은 PR 로.
8. 노션: 날짜별 md(`docs/reports/`) · 명세서 · 결과표 · 영상/bag 링크, 제출 정보.

## 참고: 지금까지 실물 회차 (모두 연습 — 평가로 바꿀 수 없음)

| bag | 결과 | 비고 |
|---|---|---|
| `20261212_181342_real_nav` | 3종 수거 DONE 506 s | VLA 기록 · VERIFY 없음, 사람 yes |
| `20261212_192742_real_nav` | 수거함 섞은 배치 3종 DONE 532 s | 같음 |
| `20261212_203658_real_nav` | 3종 DONE 420 s | 새 기록 전부 들어감, VERIFY 3/3 unverified, 사람 yes(최대 74 s) |

## 무작위 시뮬에서 본 남은 문제 (12-11, 미수정)

`sightings` 가 회차마다 안 비워짐(같은 프로세스에서 두 번째 `clean all` 이면 옛 자리 방문, check_fsm 6 번 실패) · 태그 1 개만 읽으면 기본 배치 · 구석 캔/PET 는 옆 진입해도 돌릴 수단 없음 · 진로 감시가 옆구리 점에 반응 · FACE_BLOCKED 뒤 반대쪽 보고 INSPECT · BIN_ENTRY_BLOCKED 면 바로 PUT_DOWN. 실물 한 회차 = 한 프로세스라 첫 항목은 평가 회차에는 영향 없음.
