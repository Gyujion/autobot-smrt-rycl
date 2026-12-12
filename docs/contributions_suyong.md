# 기여 기록 — 정수용 (SmolVLA 파인튜닝, GitHub `affluentmind12`)

> 발제 개인 평가용. Issue·PR·리뷰·직접 시험 회차를 작업할 때마다 추가한다.
> 저장소: https://github.com/Gyujion/autobot-smrt-rycl · 실험 상세: [`docs/experiments.md`](experiments.md) · 회차 원본(커밋 안 함): 노트북 `~/autobot_data/vla_runs/runs.jsonl`
> 12/11 처음 작성: 12/2~12/10 기록은 develop 병합 커밋과 `runs.jsonl`에서 거슬러 정리했다.

## 역할
- SmolVLA(`lerobot/smolvla_base`) 파인튜닝: 시범 수집 → LeRobot 변환 → 학습 → 실물 실행
- VLA = 팔 **접근** 동작(발제 "접근·집기·놓기 중 한 동작 이상 VLA"), `/manipulation/pick` 액션 서버로 팀 FSM에 연결
- 실물 잡기 판정·놓기 자세·그리퍼 닫기 값 측정과 팀 FSM 반영

## Pull Request (모두 develop 대상, #58까지 병합 완료)
| PR | 날짜 | 브랜치 | 커밋 | 내용 |
|---|---|---|---|---|
| [#2](https://github.com/Gyujion/autobot-smrt-rycl/pull/2) | 12/2~12/3 | feat/vla-finetune | 11 | 학습·VLM 환경, 시범 수집 도구(demo_pick), bag→LeRobot v3 변환기(품질 검사), 그리퍼 위치 쥠 판정 |
| [#28](https://github.com/Gyujion/autobot-smrt-rycl/pull/28) | 12/4 | feat/vla-finetune | 5 | SmolVLA 실물 실행 스크립트·어댑터 v0.1~v0.3(관절·속도·높이 거부), 오프라인 드라이런, VLM 라벨 도구 |
| [#38](https://github.com/Gyujion/autobot-smrt-rycl/pull/38) | 12/6~12/8 | feat/vla-finetune | 5 | 리더-팔로워 녹화 v3 절차 문서, 에피소드 검토 도구, 변환 10 fps 통일(두 조) |
| [#42](https://github.com/Gyujion/autobot-smrt-rycl/pull/42) | 12/8 | feat/vla-finetune | 6 | 4차원 어댑터 v1.0-4d, 4차원 드라이런, 공동 데이터 변환(명령문 v1.2), 모터 Homing Offset 복구 도구(pa24 90° 어긋남) |
| [#49](https://github.com/Gyujion/autobot-smrt-rycl/pull/49) | 12/9 | feat/vla-finetune | 10 | 어댑터 v1.2-4d(이동평균·URDF 한계·보정), `vla_run_v4` 세션형 실물 실행, 잡기 판정 held v3, 12/9 실물 연습·평가 설정 v1 |
| [#51](https://github.com/Gyujion/autobot-smrt-rycl/pull/51) | 12/10 | feat/vla-finetune | 9 | `/manipulation/pick` 서버(`vla_pick_server.py`), PICK 확인 스크립트(팀 FSM 상수), 평가 단위 v1·v2 결과, README(팀원용 실행) |
| [#52](https://github.com/Gyujion/autobot-smrt-rycl/pull/52) | 12/10 | feat/held-effort | 3 | 팀 FSM: 잡기 판정 전류 2단계, SRDF carry·place 수정(파이캠 접촉), 선 페트병 무게 판정 |
| [#53](https://github.com/Gyujion/autobot-smrt-rycl/pull/53) | 12/10 | feat/vla-finetune | 2 | PICK 확인에 `--scan`(carry 라이다 가림)·놓기 후보, 캔 놓기 실측 |
| [#54](https://github.com/Gyujion/autobot-smrt-rycl/pull/54) | 12/10 | feat/held-effort | 2 | 팀 FSM: 캔 놓기 = 수거함 위 → 10 cm 내려 놓기(place_can·place_can_low), 문서 |
| [#55](https://github.com/Gyujion/autobot-smrt-rycl/pull/55) | 12/10 | feat/held-effort | 1 | 팀 FSM: 그리퍼 닫기 목표 −0.0063 → −0.010(선 병 매달림·낙하 해결) |
| [#56](https://github.com/Gyujion/autobot-smrt-rycl/pull/56) | 12/10 | feat/vla-finetune | 2 | `--close-pos`, −0.010 실측(선 병·캔·팩 3/3), 빈손 거부 확인 |
| [#58](https://github.com/Gyujion/autobot-smrt-rycl/pull/58) | 12/11 | feat/reorient-push | 3 | 가로 누운 물체 reorient: 깊이 인식(object_pose v0.9)·바깥 밀기·몸체 다가가기(reorient_auto v1.0), 팩 90° 첫 연결 성공, 평가 단위 v1·v2 중단 분석, **평가 단위 v3 5/5** |
| [#59](https://github.com/Gyujion/autobot-smrt-rycl/pull/59) | 12/11 | feat/reorient-can | 4 | 캔 reorient: 벽 덩어리 빼기(object_pose v0.11), 몸체 ㄱ자 정렬·벽 앞 캔 당겨 지지하며 후진(reorient_auto v1.8), footprint·손목 카메라 충돌 검사, 연습 R-C1~C6d 기록, 벽에 붙은 캔 제외 결정 (병합 대기) |
| [#61](https://github.com/Gyujion/autobot-smrt-rycl/pull/61) | 12/11 | fix/#60-fake-side-dock-drop | 2 | develop 5a50454 check_fsm 실패 2건 수정: 가상 환경이 캔 옆 도킹 놓기를 바닥 놓기로 처리, 7·9번 기대값을 "종류 다 처리하면 집으로"(4407e22)에 맞춤. Closes #60 (병합 대기) |
| [#62](https://github.com/Gyujion/autobot-smrt-rycl/pull/62) | 12/11 | feat/vla-log-bag | 2 | VLA 회차 요약을 `/autobot/vla_log`(kind=run_summary)로 발행 — 발제 기록 규칙(회차별 결과·거부 사유·모델 버전을 bag에), 실물 확인 P-LOG2 (병합 대기) |

- develop에 병합된 내 커밋(병합 커밋 제외): 56개(12/10 기준)
- Issue: 12/10 팀 결정(사용자)으로 Issue·검토자 지정 생략, PR 본문에 목적·파일·환경·결과·정상/거부 입력 확인을 적음
- [#60](https://github.com/Gyujion/autobot-smrt-rycl/issues/60)(12/11): develop 5a50454 check_fsm 1번 실패(캔 2회 picked) — 재현 조건·기대·실제·원인 기록, PR #61로 수정

## 리뷰
- (기록 없음 — 앞으로 팀원 PR 리뷰 시 PR 링크·파일:줄·확인 결과를 여기에 추가)

## 직접 시험 회차 (pa24 실물, 원본 `runs.jsonl`)
| 날짜 | 용도 | 회차 ID | 내용 · 결과 |
|---|---|---|---|
| 12/3~12/4 | 시범 수집·실행 | `vla_1204_*`, demo 회차 | 캔 시범 수집(can_v3 30회), 첫 SmolVLA 실물 실행 |
| 12/9 | 연습 | `p_1209_01`~`49`, `dry_1209_01`~`05` | 명령문 6개 실물 연습, 잡기 판정 측정(held v3), 실패·중단 포함 기록 |
| 12/10 | **평가 단위 v1** | `e_1210_01`~`18` | 집기 14/18, 놓기 14/14(집기 성공 기준) |
| 12/10 | **평가 단위 v2** | `g_1210_142854`·`143043`·`143210`·`143556` | 선 병 3/3, 빈 바닥 거부 1/1 |
| 12/10 | 연습 | `g_1210_120113`~`164517` | FSM PICK 재현, 캔 놓기 후보(place_can_high~v4_low), carry 라이다 가림 |
| 12/10 | 연습 | `g_1210_174326`~`184634` | 그리퍼 −0.010(선 병·캔·팩 3/3), 빈손 거부 |
| 12/11 | 연습 | `g_1211_104358`~`104825` | 누운 물체 각도별 잡기: 45° 팩·캔 성공, 90° 팩·캔 실패/거부 |
| 12/11 | 연습 | `auto_1211_110046`~`114401`, `g_1211_111413`~`114446` | reorient → VLA 연결: 압축 깊이·카메라 27.9°·몸체 다가가기·짧은 밀기, 팩 90° 첫 성공(114401·114446) |
| 12/11 | 평가 단위 v2(중단)·**v3 5/5** | `auto_1211_142756`·`143509`~`144644`, `g_1211_142850`·`143607`~`144805` | reorient v1.1 + VLA 잡기·놓기: 90° 가운데·좌우 3 cm, 70°, 뒤집기 5/5 |
| 12/11 | 평가 단위 v1(중단) | `auto_1211_114916`·`115142`·`120010`, `g_1211_115210`·`120143` | 0/3 중단: 손가락 가림 오인식·파이캠 선 → object_pose v0.9·reorient_auto v1.0 |
| 12/11 | 연습 | `auto_1211_154248`~`164320`, `g_1211_154457`~`164530` | 캔 reorient: 밀면 구름(R-C1·C2 실패) → 몸체 ㄱ자 정렬 v1.2(R-C3 성공), 벽 앞 캔 당겨 지지하며 후진 v1.8 + ㄱ자 + VLA 잡기·놓기 2/2 성공(R-C6c·R-C6d `auto_1211_165046`·`g_1211_165213`) |
| 12/11 | 가상 시험 | check_fsm(도메인 79) | develop 5a50454: 수정 전 1번·7번 실패 → #61 수정 뒤 **11/11 OK**(노트북 `~/autobot_data/check_fsm_1211_1740.log`) |
| 12/11 | 설치 확인 | VLM v9_epoch1 | 노트북 `runs/v9_epoch1` 설치, `vlm_list.py --check` **8/8 OK**(누운 투명 PET 포함, `~/autobot_data/vlm_v9_check_1211.log`) |
| 12/11 | 연습 | `g_1211_182414`·`g_1211_183038` | `/autobot/vla_log` run_summary 발행 확인(P-LOG2: 선 캔 `--z 0.12`, still 16.9 s, 잡기·놓기 y). P-LOG1은 `--z 0.07` 조건 오류(lying 명령문) |

## 팀 공유·문서
- 12/10 팀 공유 메시지: 명령문 v1.2, 잡기 판정, carry·place 자세, 캔 놓기, 물체 존재 확인 후 VLA 호출
- `vla/README.md` 팀원용 실행 절(#51), `docs/experiments.md` 실험 기록(#38~#56)
