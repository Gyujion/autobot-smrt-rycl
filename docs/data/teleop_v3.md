# 리더-팔로워 시범 수집 v3 (logicat-teleop) — 재현 절차

작성: 정수용 · 2026-12-07 수집 · 대상: SmolVLA 접근 전용(관절 4, 그리퍼 없음)

## 1. 구성
| 역할 | 기기 | 실행 |
|---|---|---|
| 팔로워 + 카메라 + 녹화 | pa24 Pi (OpenCR = usb_to_dxl 펌웨어, 모터 Drive Mode 4 = 시간 기준) | RealSense + `armcam` (tmux 0), `armdash` (tmux 1), `armcheck` (tmux 2) |
| 리더 | 상대 조 로봇 Pi | `armleader` |
| 변환·학습 | 노트북 | `vla/robot/teleop2lerobot.py`, `teleop_review.py`, `lerobot-train` |

- 같은 Pi에서 `tb3-bringup`/`start.sh`(ROS 팔 드라이버)와 armdash를 동시에 켜지 않는다(OpenCR 포트 충돌).
- logicat-teleop은 상대 조(준명님) 비공개 저장소. 노트북에서 pull → Pi로 rsync(Pi에 토큰을 두지 않음).
- pa24는 `vla/teleop/logicat_pa24_v4.patch`를 적용해서 쓴다(아래 3절).

## 2. 설치 (팔로워 pa24)
```bash
# 노트북
cd ~/git/logicat-teleop && git pull
rsync -av --exclude leader_follower_pi24.py ~/git/logicat-teleop/ pa24@pa24.local:~/logicat-teleop/
# pa24 Pi
cd ~/logicat-teleop && patch -p1 < ~/autobot-smrt-rycl/vla/teleop/logicat_pa24_v4.patch
sh install.sh --robot team --leader-robot team --port /dev/ttyACM0 --camera-url http://127.0.0.1:8080/stream
hash -r
```
- 리더 Pi: `sh install.sh --robot team --follower-ip pa24.local` → `armleader`
- `--robot team`: joint1 모터 90° 회전, joint4 혼 한 칸(-0.733 rad) 보정. 틀리면 팔이 90° 돌고 손목이 한계에 눌려 과부하(12/7 실제 발생)

## 3. pa24 패치 v4 (`logicat_pa24_v4.patch`)
| 항목 | 원래 | 패치 | 이유 |
|---|---|---|---|
| `x`/`b` 자세 이동 | 모터 profile(GOTO_VEL 40) 한 번에 | 소프트웨어 램프(50 Hz, 코사인 곡선), 평균 `LOGICAT_RAMP` rad/s(기본 2.0), 손목은 마지막 | 시간 기준 모드에서 VEL 40 = 40 ms 안에 도착 → 급동작·과부하. TB3 펌웨어는 profile 무시 |
| `z` 따라가기 | 제한 없음 | 목표 변화율 `LOGICAT_FOLLOW` rad/s(기본 3.0) 제한 | 급동작 방지. action에도 반영됨 |

## 4. 녹화 (v3 조건 — 학습·실행 조건과 같게 유지)
```bash
# pa24 Pi tmux 0: 카메라 (중복 실행 금지: 먼저 끄고 켬)
pkill -f wrist_cam_mjpeg; pkill -f "rs_launch.py"; pkill -f realsense2_camera_node; sleep 3
source /opt/ros/lyrical/setup.bash && ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=camera rgb_camera.color_profile:=640,480,30 enable_depth:=false &
armcam
# pa24 Pi tmux 1: 녹화 (예: 종이팩 세움)
python3 ~/autobot-smrt-rycl/vla/robot/dxl_clear.py
LOGICAT_RAMP=0.8 LOGICAT_FOLLOW=1.5 armdash --vel 150 --acc 50 --fps 10 --no-limits --start-pose 0 -0.446 -1.072 1.985 --out ~/teleop_data/v3_paper_upright --task "pick up the upright paper pack"
```
| 항목 | 값 |
|---|---|
| fps | 10 (두 조 통일, 12/7) |
| 시작 자세 | `0 -0.446 -1.072 1.985` |
| 명령문 | 녹화 원문 `pick up the {standing|lying} {can|bottle|carton}`(12-08 grid · combo, 옛 v3 는 `{upright|lying} {can|plastic bottle|paper pack}`). 학습 지시문은 변환기가 **`approach the {standing|lying} {can|bottle|carton}`** 으로 바꿔 저장(상대 조의 `approach the` 형식 + 자세 단어, 12-08 결정) |
| 따라가기 | `LOGICAT_FOLLOW=1.5`, `--vel 150 --acc 50` (시간 기준 ms) — 녹화 중 바꾸지 않음 |
| 복귀 속도 | `LOGICAT_RAMP=0.8` (녹화 구간 밖, 데이터 영향 없음) |
| 종료 지점 | 손가락이 물체 양옆, 바로 닫으면 잡히는 높이에서 0.5초 정지 → `s` |
| 물체 위치 | 5×5 격자 중 19칸 × 칸당 4회, 시작 화면에서 물체가 그리퍼에 가리지 않는 곳 |
| 화면 | 파이캠 리본 케이블 화면 밖으로 고정 |

키 순서: `x` → 멈출 때까지 대기 → `z` → 손 움직이지 말고 `r` → 천천히 접근 → 0.5초 정지 → `s` (실패 `f`, 버림 `d`). 5회마다 `b`로 휴식.

## 5. 검사·옮기기·변환 (10회마다)
```bash
# pa24 Pi tmux 2
armcheck ~/teleop_data/v3_paper_upright && df -h ~
# 노트북 (vla 폴더, .venv)
rsync -av pa24@pa24.local:~/teleop_data/ ~/autobot_data/teleop_data/
python robot/teleop2lerobot.py --runs ~/autobot_data/teleop_data/v3_paper_upright --check-only | grep -E "제외|사용"
python robot/teleop_review.py --runs ~/autobot_data/teleop_data/v3_paper_upright --no-lag-check   # sheet.jpg, joints.png
python robot/teleop2lerobot.py --runs ~/autobot_data/teleop_data/v3_paper_* --out ~/autobot_data/lerobot/teleop_v3_2 --repo-id local/autobot_teleop_v3_2 --overwrite
```
- 제외 기준(녹화 전에 고정, 결과 보고 바꾸지 않음): 실패 / fps ≠ 10 / 간격 > 1.5T 비율 > 5% / 간격 < 0.2T 비율 > 5% / 영상 나이 중앙값 > 1T / 영상-관절 지연 |lag| ≥ 1 이고 상관 > 0.6 / 시작 자세 0.15 rad 이상 벗어남 / jpg 누락
- Pi 저장 공간(15 GB): 폴더 하나를 끝내면 노트북으로 옮기고 확인(`rsync -avn ... | grep -c` = 0)한 뒤 Pi에서 지운다. 12/7 공간 0으로 jpg 누락 3회 발생

## 6. 12/7 수집 결과 (말차에몽)
| 폴더 | 전체 | 사용 |
|---|---|---|
| `v3_paper_upright` | 79 | 73 |
| `v3_paper_lying_matcha` | 76 | 69 |
| `v3_paper_upright_matcha_crushed` | 79 | 75 |
| `v3_paper_lying_matcha_crushed` | 76 | 76 |
| 합계 | 310 | 293 |
- 제외 보관: `_excluded/v3_paper_upright_matcha_crushed_overload_1207`(7회, 과부하), `_excluded/lying_matcha_crushed_diskfull_1207`(3회, 공간 부족)
- 데이터셋: `teleop_v3_0`(세움 73), `teleop_v3_1`(세움+누움 142), `teleop_v3_2`(말차 4종 293). 원본·데이터셋은 커밋하지 않고 Drive 링크로 공유
- 시험 학습: `smoke_teleop_v3_0 | smolvla_base | teleop_v3_0 | bs4, 300 step | seed 1000 | loss 0.197, 1.81 GB, 33 s | 파이프라인 확인용`

## 7. 알려진 문제
| 증상 | 원인 | 조치 |
|---|---|---|
| `RuntimeError: ID 14 error 0x80` | 모터 과부하(손목이 한계·바닥에 눌림) | `dxl_clear.py`, 손목 끝까지 꺾지 않기 |
| `leader STALE` | armleader가 다른 IP로 보냄 | `armleader --follower pa24.local` |
| RealSense `Device or resource busy` | 드라이버 중복 실행 | 4절 끄고 켜기 |
| `x` 복귀 때 차체 흔들림 | 램프 속도 | `LOGICAT_RAMP=0.8` 이하 |
| 영상 지연 1프레임 회차(약 5%) | 카메라 경로 고정 지연(추정) | 기준대로 제외, 다음 버전에서 보정 검토 |
