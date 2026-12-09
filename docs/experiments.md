# VLA 실험 기록 (SmolVLA, 담당 정수용)

한 실험 = 한 줄. 체크포인트·데이터는 커밋하지 않고 노트북 경로만 남긴다(`~/autobot_data/...`).
이전 실험(12/3~12/4 자동 시범 v1: smoke_can_v0 등)은 PR #38 본문과 핸드오프 문서를 따른다.

## 학습
| ID | 베이스 | 데이터 | 하이퍼파라미터 | 시드 | 결과 | 체크포인트 |
|---|---|---|---|---|---|---|
| smoke_teleop_v3_0 | lerobot/smolvla_base | teleop_v3_0 (말차 세움 73ep) | bs4, 300 step | 1000 | loss 0.197, 33 s, 1.81 GB. 파이프라인 확인용 | `train/smoke_teleop_v3_0/checkpoints/000300` |
| teleop_v4_0_s20k | lerobot/smolvla_base | teleop_v4_0 (4개 조 공동 1054ep, 68,567 frames, 10 fps, 명령문 v1.2 `pick up the {standing\|lying} {can\|bottle\|carton}`) | bs16, 20k step, lr 1e-4 cosine(warmup 200), image_transforms, freeze_vision_encoder, train_expert_only | 1000 | loss 0.081(20k), 93 min, 3.43 GB, RTX 5060 Laptop. 드라이런 dry4_1208_172309 → **20k 선택** | `train/teleop_v4_0_s20k/checkpoints/{005000,010000,015000,020000}` |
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

### v4 드라이런 (teleop_v4_0 60회차 × 프레임 0·10·20 = 180 입력, 학습 회차)
| run_id | 체크포인트 | 어댑터 | 출력 | 통과 | MAE 1 s / 3 s / 5 s (rad) | 끝점 (rad / cm 중앙) | 지연 | VRAM |
|---|---|---|---|---|---|---|---|---|
| dry4_1208_172309 | v4 s20k/005000 (v4 60회차 × 3) | v1.0-4d | (50,4) 180/180 | 53/180 | 0.092 / 0.157 / 0.163 | 0.165 / 2.27 | 88 ms | 0.9 GB |
| dry4_1208_172309 | v4 s20k/010000 | v1.0-4d | 180/180 | 103/180 | 0.081 / 0.137 / 0.135 | 0.154 / 2.53 | 88 ms | 0.9 GB |
| dry4_1208_172309 | v4 s20k/015000 | v1.0-4d | 180/180 | 117/180 | 0.071 / 0.117 / 0.117 | 0.135 / 2.08 | 88 ms | 0.9 GB |
| dry4_1208_172309 | v4 s20k/020000 | v1.0-4d | 180/180 | 121/180 (67%) | 0.070 / 0.118 / 0.116 | 0.131 / 1.68 | 88 ms | 0.9 GB |

- v4 20k 명령문별 통과(끝점 cm 중앙): lying carton 49/51 (1.8), lying can 10/12 (1.5), lying bottle 11/15 (4.8), standing can 18/24 (1.5), standing bottle 14/24 (1.7), standing carton 19/54 (1.7). 거부 59건 중 55건이 한 스텝 이동 > 0.20 rad(v3 기준 어댑터). 실물용 어댑터 v1.1에서 rad/s 기준으로 다시 정함.
- lying bottle 끝점 오차가 큼(4.8 cm, 데이터 77회로 가장 적음) → 실물 시험에서 먼저 확인할 약점.
