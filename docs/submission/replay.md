# bag 기록 재현 (다른 팀원이 수행)

시험한 사람이 아닌 팀원이 bag 을 받아 **저장된 모델 출력 · 관측**을 미션과 같은 검사 코드에 다시 넣어 판정을 다시 계산하고, 원 회차와 대조한다. 모델 재추론은 하지 않는다.

bag 받기: [공유 폴더](https://drive.google.com/drive/folders/13-qExwIWFuyUwP6GUD_cFA_KMZOjWZCG) 에서 회차 ID 폴더를 `~/autobot_data/bags/` 로 내려받음.

## 준비 · 재생

```bash
cd ~/git/autobot-smrt-rycl/ros_ws && source install/setup.bash
ros2 bag info ~/autobot_data/bags/<bag>            # 토픽 · 시간 · 메시지 수 (bag 폴더 meta.txt 에도 있음, 레포 커밋 포함)
ros2 bag play ~/autobot_data/bags/<bag> --clock    # 필요하면 RViz 와 함께, 노드는 use_sim_time:=true
```

## 재계산

```bash
python3 src/mission/scripts/replay_check.py ~/autobot_data/bags/<bag> --out ~/replay_<bag>.md
```

| 재현 항목 | bag 의 입력 | 같은 검사 코드 | 원 회차 기록 |
|---|---|---|---|
| ② 대상 선택 · 보류 | `/perception/inspect_result`(VLM 원답 · 물체 목록 · 투영점) | `vlm_node.VlmNode.nearest`(LIST_NEAR 100 px) | 같은 메시지의 `category`(빈 값 = 보류) |
| ③ 명령 전송 · 거부 | `/autobot/vla_log` kind=step(원출력 `raw`) | `vla_node.LIMITS` 로 자름 | `cmd` · `clipped`, 실제 `/arm_controller/joint_trajectory` |
| ④ 배치 · 그리퍼 분리 | `/mission/verify`(그리퍼 위치 · 전류, VLM 답) | `mission_fsm.place_verdict` | `verdict` |
| 상태 전이 | `/mission/state` | (단순 재생) | - |

- 단순 재생: 상태 전이, 3D 후보 좌표(기록된 localizer 결과 = "3D 결과 재생"), VLM · VLA 원출력.
- 다시 계산: 위 표의 ② · ③ · ④.
- 한계: 모델(VLM · VLA)은 다시 돌리지 않음. 12-12 이전 bag 에는 `/autobot/vla_log`(미션) · `/mission/verify` 가 없음.

## 재현 결과표

| 원 회차(bag) | 시험자 | 재현자 | ② 일치 | ③ 일치(전송값 · clipped · 실제 전송) | ④ 일치 | 다른 점 · 한계 | 보고서 |
|---|---|---|---|---|---|---|---|

예: `20261212_192742_real_nav`(VLA · 놓기 기록 추가 전) → ② 7/7 일치(정상 선택 4, 보류 3: 두 물체 답 · `none`).
