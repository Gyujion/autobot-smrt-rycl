# VLA 실험 기록 (SmolVLA, 담당 정수용)

한 실험 = 한 줄. 체크포인트·데이터는 커밋하지 않고 노트북 경로만 남긴다(`~/autobot_data/...`).
이전 실험(12/3~12/4 자동 시범 v1: smoke_can_v0 등)은 PR #38 본문과 핸드오프 문서를 따른다.

## 학습
| ID | 베이스 | 데이터 | 하이퍼파라미터 | 시드 | 결과 | 체크포인트 |
|---|---|---|---|---|---|---|
| smoke_teleop_v3_0 | lerobot/smolvla_base | teleop_v3_0 (말차 세움 73ep) | bs4, 300 step | 1000 | loss 0.197, 33 s, 1.81 GB. 파이프라인 확인용 | `train/smoke_teleop_v3_0/checkpoints/000300` |
| teleop_v3_2_s6k | lerobot/smolvla_base | teleop_v3_2 (말차 4종 293ep, 14,826 frames, 10 fps) | bs16, 6k step, lr 1e-4 cosine(warmup 200, decay 6k), image_transforms, freeze_vision_encoder, train_expert_only | 1000 | loss 0.114 / 0.079 / 0.075 (2k/4k/6k), 28 min, 3.43 GB, RTX 5060 Laptop. 드라이런 dry4_1208_110907 → **6k 선택** | `train/teleop_v3_2_s6k/checkpoints/{002000,004000,006000}` |

## 오프라인 드라이런 (전송 없음, 학습 회차 24개 × 프레임 0·10·20 = 72 입력)
❗ 학습에 쓴 회차라서 맞춤 정도와 파이프라인 확인용이다. 일반화 성능이 아님.

| run_id | 체크포인트 | 어댑터 | 출력 | 통과 | MAE 1 s / 3 s / 5 s (rad) | 끝점 (rad / cm 중앙) | 지연 | VRAM |
|---|---|---|---|---|---|---|---|---|
| dry4_1208_110907 | s6k/002000 | v1.0-4d | (50,4) 72/72 | 36/72 | 0.077 / 0.118 / 0.128 | 0.123 / 3.01 | 89 ms | 0.9 GB |
| dry4_1208_110907 | s6k/004000 | v1.0-4d | (50,4) 72/72 | 45/72 | 0.073 / 0.114 / 0.108 | 0.088 / 1.77 | 91 ms | 0.9 GB |
| dry4_1208_110907 | s6k/006000 | v1.0-4d | (50,4) 72/72 | 48/72 | 0.072 / 0.110 / 0.102 | 0.082 / 1.48 | 90 ms | 0.9 GB |
| dry4_1208_113135 | s6k/006000 (전체 293회차 × 3) | v1.0-4d | 879 | 579/879 (65.9%) | 0.074 / 0.110 / 0.104 | 0.094 / 1.71 | 87 ms | 0.9 GB |

- 6k의 거부 24건은 모두 한 스텝 이동 > 0.20 rad 위반이다(joint3 15건, joint4 9건, 대부분 t1~t9, 프레임 0·10의 내려가는 구간). 범위 밖이나 높이 위반은 없다.
- config의 input_features는 베이스 그대로(state [6], camera1~3)지만, state 4 + camera1만 넣어도 72/72 오류 없이 동작했다. output_features는 [4]다.
- 원본: `~/autobot_data/dryrun/dry4_1208_110907.jsonl`, `_summary.json`, `dry4_s6k.log`

# VLM 라벨 점수 평가 (SmolVLM2, 담당 김혜민)

`vla/vlm_label_score.py`, 모델 `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` bf16, RTX 5060 Laptop. 한 실험 = 한 줄.

## 평가 세트 eval_v1 (2026-12-08, pa06)
- 손목 D435 `/camera/wrist/color/image_raw/compressed`(JPEG 60), 팔 SRDF `observe`, 물체는 로봇 앞 끝에서 약 30 cm(FSM `STANDOFF` 0.45 m)
- can 31(세움 16 · 누움 15, 코카콜라) · plastic bottle 30(15 · 15, 라벨 유무 섞음) · milk carton 30(15 · 15, 초코에몽만) · none 27(빈 바닥, 그중 5장은 장애물 상자)
- 실습실 카펫 · 흰 벽 · 파란 칸막이. 경기장 배경이 아님
- 사진 전체를 채점함(`vlm_node.py`는 대상 주변 320 × 320 px만 잘라서 봄 → 실제와 다를 수 있음)
- 학습에 쓰지 않는다. 원본 `~/autobot_data/vlm_images/eval_v1/`

## 결과 (학습 없음, margin 0.2)
| run_id | 라벨 | norm | split | can | plastic bottle | carton | 보류 | 상자 5장 | 지연 |
|---|---|---|---|---|---|---|---|---|---|
| 20261208_190744 | can · plastic bottle · milk carton · none | sum | O | 0.903 | 0.667 | 0.200 | 26/118 | bottle 2 · can 1 · 보류 2 | 1267 ms |
| 20261208_191036 | 같음 | mean | O | 0.903 | 0.867 | 0.200 | 42/118 | 보류 4 · bottle 1 | 1246 ms |
| 20261208_191309 | can · plastic bottle · paper carton · none | sum | O | 0.903 | 0.933 | 0.733 | 22/118 | **paper carton 5** | 1243 ms |
| 20261208_191542 | 같음 | mean | O | 0.806 | 0.867 | 0.600 | 39/118 | paper carton 5 | 1244 ms |
| 20261208_191815 | can · plastic bottle · milk carton · none | sum | X | 1.000 | 0.000 | 0.000 | 0/118 | can 5 (전부 can) | 310 ms |
| 20261208_191916 | can · plastic bottle · paper carton · cardboard box · none | sum | O | 0.871 | 0.967 | 0.533 | 28/118 | cardboard box 4 · 보류 1 | 1548 ms |
| 20261208_194328 | can · plastic bottle · carton · nothing (`vlm_node.py`와 같음) | sum | O | 0.871 | 0.967 | 0.500 | 34/118 | 보류 4 · carton 1 | 1252 ms |

- none(빈 바닥)은 모든 설정에서 0: `none` 확률이 최대 0.05라 VLM은 '없음'으로 답하지 않는다. 설계대로 유무는 깊이로 판정한다.
- 상자(205 × 205 × 70 mm)는 세우면(높이 205 mm) `is_obstacle()`(top > 0.15 m 이고 size > 0.12 m)로 후보에서 빠지지만, 눕히면(높이 70 mm) 빠지지 않아 VLM까지 온다. paper carton 라벨은 누운 상자를 전부 종이팩으로 본다.
- 확신 기준 비교(물품 91장, 맞음 · 틀림 · 보류): 20261208_191309 margin 0.2 = 78 · 3 · 10 / 확률 0.7 = 58 · 2 · 31. 20261208_191916 margin 0.2 = 72 · 6 · 13 / 확률 0.7 = 51 · 1 · 39. 20261208_194328 margin 0.2 = 71 · 5 · 15 / 확률 0.7 = 53 · 0 · 38.
- 종류별 0.9 기준을 넘는 설정이 없어 v1 고정 전. 라벨 표현·cardboard box 후보·확신 기준은 팀 합의 필요
- 원본: `~/autobot_data/vlm_results/<run_id>/` (`trials.jsonl`, `summary.json`)

## 평가 세트 eval_v2 (2026-12-08, pa06)
- eval_v1에서 누운 상자 5장(none)을 빼고, 세운 상자(경기장과 같게 세워 둠)가 배경에 있는 빈 바닥 15장을 넣었다: can 31 · plastic bottle 30 · milk carton 30 · none 37. 원본 `~/autobot_data/vlm_images/eval_v2/`
- 세운 상자는 `is_obstacle()`로 후보에서 빠지므로, 상자만 있는 장면은 실제로는 VLM에 가지 않는다(참고용).

| run_id | 라벨 | norm | split | can | plastic bottle | carton | 보류 | 세운 상자 15장 | 지연 |
|---|---|---|---|---|---|---|---|---|---|
| 20261208_201037 | can · plastic bottle · carton · nothing | sum | O | 0.871 | 0.967 | 0.500 | 37/128 | carton 8 · 보류 7 | 1196 ms |

- 물품 91장은 eval_v1과 같아 결과도 같다(margin 0.2 = 71 · 5 · 15 / 확률 0.7 = 53 · 0 · 38).
