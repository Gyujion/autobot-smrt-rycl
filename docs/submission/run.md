# 실행 · 정지 · 초기화

## 처음 한 번 (PC)

```bash
cd ~/git/autobot-smrt-rycl/ros_ws
colcon build --symlink-install --packages-select waffle_mission recycling_manipulation recycling_perception waffle_navigation
source install/setup.bash
```

## 실물 미션 한 회차

| 순서 | 어디 | 명령 |
|---|---|---|
| 1 | Pi (`ssh agumon.local`) | `cd ~/git/autobot-smrt-rycl/ros_ws && ./start.sh odom_tf:=false` → 초록 `BRINGUP READY` |
| 2 | PC | `ros2 launch waffle_mission run.launch.py mode:=real` → Nav2 → 미션(VLM + VLA) → bag · dashboard · chat 창 |
| 3 | RViz | 로봇이 시작 마크와 다르면 2D Pose Estimate (0.55, 0.55, +X) |
| 4 | chat 창 | `clean all` (회차 시작 시각) |

- bag: `~/autobot_data/bags/<시각>_real_nav`(모든 토픽, 카메라 원본 영상 제외. VLM · VLA 가 본 영상은 `/perception/inspect_image` · `/autobot/vla_image` 로 들어감), 폴더의 `meta.txt` = 레포 커밋 · `ros2 bag info`.
- 시뮬: `ros2 launch waffle_mission run.launch.py mode:=sim seed:=1` (Isaac, 가짜 인지 · 집기, domain 30).

## 정지

- 위험하면 **launch 터미널 Ctrl+C 한 번**: Nav2 목표 취소, 바퀴 0, bag 닫힘. 팔은 마지막 자세에서 멈춤(토크 유지).
- 중단 시각 · 단계 · 원인을 결과표에 적음.

## 초기화 (다음 회차)

1. launch 를 끝냄(Ctrl+C) — 새 회차는 새 bag.
2. 로봇을 시작 마크 (0.55, 0.55), +X 로. 팔이 이상한 자세면 Pi bringup 을 다시 띄움(stow).
3. 물품을 회차 배치대로 놓고 사진, 수거함 칸 ↔ 종류(태그) 배치 기록.
4. 다시 `run.launch.py mode:=real`.

## 회차 뒤

```bash
python3 src/mission/scripts/bag_report.py ~/autobot_data/bags/<bag>        # 타임라인 · 상태 · 판단
python3 src/mission/scripts/replay_check.py ~/autobot_data/bags/<bag>      # 재현 판정(② ③ ④)
```
