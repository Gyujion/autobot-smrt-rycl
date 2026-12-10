# vla/ — SmolVLM2 · SmolVLA 파인튜닝과 로봇 시범 도구

AUTOBOT 재활용품 분리수거 프로젝트에서 **물품 종류 판별(VLM)** 과 **집기 동작(VLA)** 을 맡는 폴더입니다.

| 역할 | 모델 | 실행 위치 |
|---|---|---|
| 종류 판별 (can / plastic bottle / paper / nothing) | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` | 노트북 |
| 집기 행동 생성 | `lerobot/smolvla_base` → 우리 시범으로 파인튜닝 | 학습: 노트북(짧은 시험)·Colab(본 학습) |
| 시범 수집·주차 | `robot/` 스크립트 (ROS 2) | 로봇(라즈베리파이) |

담당: 정수용 (Fine-tuning) · 작업 브랜치 `feat/vla-finetune` → `develop`

## 폴더 구조

```text
vla/
├── setup_env.sh               # SmolVLA 학습·추론 venv(.venv) 설치
├── requirements.lock.txt      # 위 venv 버전 고정
├── setup_vlm_env.sh           # SmolVLM2 전용 venv(.venv_vlm) 설치
├── requirements_vlm.lock.txt  # 위 venv 버전 고정
├── vlm_check_d435.py          # D435 실시간 영상으로 SmolVLM2 종류 판별 정확도 측정
└── robot/                     # 로봇(파이)에서 실행
    ├── env_dev.bash           # develop 스택 환경 변수
    ├── start_robot_dev.sh     # develop 스택 bringup 실행, Ctrl+C 시 주차 후 종료
    ├── park.py                # 팔을 주차 자세로 천천히 이동
    ├── park_pose_dev.yaml     # 주차 자세 = SRDF stow
    ├── jog_arm.py             # 키보드 관절 조그 + 자세 저장
    ├── demo_pick.py           # waypoint 자동 시범 1회 = 에피소드 1개 (+ ros2 bag 녹화)
    │   ── 아래는 노트북에서 실행(VLA 실물 실행·FSM 연결) ──
    ├── adapter_v4.py          # 어댑터 v1.2-4d: 원출력 → ROS 명령, 범위·속도·손끝 높이 검사, 범위 밖이면 거부
    ├── vla_run_v4.py          # VLA 실물 실행(단독·세션형, 평가 단위 시험에 사용)
    ├── vla_pick_server.py     # /manipulation/pick 액션 서버(FSM PICK이 부름, 평가 설정 v1과 같은 접근)
    ├── pick_grasp_check.py    # 팀 FSM 잡기 판정·놓기 순서를 그대로 재현하는 실물 확인
    └── weigh_probe.py         # 선 페트병 무게 판정 측정(joint4 전류)
```

## 1. 노트북 환경 (학습·추론)

검증 환경: Ubuntu 24.04, RTX 5060 Laptop 8 GB(sm_120), Python 3.12, `uv`

| venv | 주요 버전 | 설치 |
|---|---|---|
| `.venv` (SmolVLA) | lerobot 0.7.0 [smolvla, training, peft], torch 2.11.0+cu128, transformers 5.22.2, peft 0.22.0 | `bash setup_env.sh` |
| `.venv_vlm` (SmolVLM2) | torch 2.11.0+cu128, transformers 5.24.1, accelerate 1.16.0, peft 0.22.0 | `bash setup_vlm_env.sh` |

- 두 모델의 transformers 버전이 달라 **venv를 분리**합니다.
- ROS 2 `setup.bash`를 source하지 않은 셸에서 설치·실행합니다(ROS Python과 섞임 방지).
- 설치 스크립트가 sm_120 지원과 CUDA 동작을 확인하고, 모델 가중치를 미리 받습니다.
- 버전을 똑같이 맞추려면 lock 파일을 사용합니다: `uv pip install -r requirements.lock.txt`
- HF 로그인이 필요하면 `hf auth login`을 직접 실행합니다. **토큰은 코드·로그에 넣지 않습니다.**
- `.venv`, `.venv_vlm`, `results/`, 가중치 파일(`*.pt`, `*.safetensors` 등)은 커밋하지 않습니다.

### SmolVLM2 판별 시험 (`vlm_check_d435.py`)

D435를 노트북 USB에 연결하고 실행합니다. 추가 필요: `pyrealsense2`, `opencv-python`. VRAM 약 1.0~1.3 GiB(bf16).

```bash
source .venv_vlm/bin/activate
python vlm_check_d435.py --note "desk, room light, ~30cm"
```

- `--interval` 초마다 전체 화면을 보고 4개 중 하나로 답합니다(박스 검출 없음).
- 키: `1` can · `2` plastic bottle · `3` paper · `4` nothing · `0` 정답 없음(표시만) · `space` 일시정지 · `q` 종료
- 정답 키를 누르면 `--settle`초 기다린 뒤 채점하고, 클래스당 `--per-class`회가 차면 자동으로 멈춥니다.
- 결과: `results/vlm_check/<시각>/` (`trials.jsonl`, `frames/`, `summary.json` = 정확도·혼동행렬)

## 1-1. 학습된 VLA 가중치 받기·실물 실행 (팀원용)

### 가중치
| 항목 | 값 |
|---|---|
| 베이스 | `lerobot/smolvla_base` |
| 체크포인트 | `teleop_v4_0_s20k/checkpoints/020000` (데이터 teleop_v4_0: 1054 에피소드, 68,567 프레임, 20k 스텝) |
| 파일 | `smolvla_teleop_v4_0_s20k_020000.zip` (`pretrained_model` 폴더, 약 907 MB) — **팀 드라이브**에 있음, 저장소에는 올리지 않음 |
| sha256 | `5584056b526a88c8c5f02fe2a3d80ee389730dad6be7b65b224f8889bd3dbf53` |
| 기본 경로 | `~/autobot_data/train/teleop_v4_0_s20k/checkpoints/020000/pretrained_model` (여기 두면 `--ckpt` 없이 실행) |

받은 뒤(노트북, 일반 터미널. zip을 `~/Downloads`에 받았다고 가정):
```bash
sha256sum ~/Downloads/smolvla_teleop_v4_0_s20k_020000.zip      # 위 sha256과 같아야 함. 다르면 다시 받기
unzip -l ~/Downloads/smolvla_teleop_v4_0_s20k_020000.zip | head  # 맨 위 폴더가 pretrained_model/ 인지 확인
mkdir -p ~/autobot_data/train/teleop_v4_0_s20k/checkpoints/020000
unzip ~/Downloads/smolvla_teleop_v4_0_s20k_020000.zip -d ~/autobot_data/train/teleop_v4_0_s20k/checkpoints/020000
ls ~/autobot_data/train/teleop_v4_0_s20k/checkpoints/020000/pretrained_model   # config.json, model.safetensors 등이 보이면 정상
```
압축 안의 폴더 구조가 다르거나 다른 곳에 풀었다면, 실행할 때 `--ckpt <pretrained_model 폴더 경로>`를 붙입니다.

### 준비 (노트북)
1. `bash setup_env.sh`로 `.venv` 설치(위 1절). 실행 환경: Ubuntu 24.04, **ROS 2 Lyrical**, Python 3.12, torch 2.11.0+cu128, lerobot 0.7.0. 추론 VRAM 약 1 GB, chunk 1개 추론 90~420 ms
2. 팀 인터페이스 빌드(`recycling_interfaces`, 서버가 씀). **venv를 끈 창**에서:
   ```bash
   source /opt/ros/lyrical/setup.bash
   cd ~/git/team_project/autobot-smrt-rycl/ros_ws
   colcon build --packages-select recycling_interfaces waffle_bringup --packages-ignore camera_ros waffle_description waffle_hardware
   ```
3. 통신: 노트북도 로봇 브링업(`ros_ws/start.sh`)과 같은 팀 Fast DDS 프로필(`ros_ws/fastdds.xml`)·같은 `ROS_DOMAIN_ID`를 쓰고, `ROS_STATIC_PEERS`에 로봇 IP를 넣습니다(`~/.bashrc`에 두면 편함). 손목 영상이 오는지 먼저 확인:
   ```bash
   echo "도메인=$ROS_DOMAIN_ID 프로필=$FASTDDS_DEFAULT_PROFILES_FILE 피어=$ROS_STATIC_PEERS"   # 로봇과 같은 도메인인지
   timeout 12 ros2 topic hz /camera/wrist/color/image_raw/compressed   # 약 15 Hz면 정상
   ```
   로봇 IP가 바뀌면(DHCP) 노트북 `ROS_STATIC_PEERS`를 새 IP로 고치고, 관절은 오는데 영상만 안 오면 로봇에서 `sudo systemctl restart tb3-bringup`

### 실행 순서 (안전하게 한 단계씩)
모두 노트북, VLA venv를 켠 창:
```bash
source /opt/ros/lyrical/setup.bash && source ~/git/team_project/autobot-smrt-rycl/ros_ws/install/setup.bash
cd ~/git/team_project/autobot-smrt-rycl/vla && source .venv/bin/activate && cd robot
```
| 단계 | 명령 | 팔 움직임 | 보는 것 |
|---|---|---|---|
| ① 드라이런 | `python vla_run_v4.py --session` | 없음 | 추론이 돌고 `[한계 ROS 기준]`·chunk 기록이 나오는지, 거부 사유가 없는지 |
| ② 시작 자세만 | `python vla_run_v4.py --session --goto-start` | 시작 자세 `[0, −0.46, −1.05, 2.04]`로만 이동 | 시작 자세 도달(차이 ≤ 0.05 rad) |
| ③ 실제 접근 | `python vla_run_v4.py --session --send` | VLA 접근(0.5배속) | 손가락이 물체 양옆에 오는지 |
| FSM 연결 | `python vla_pick_server.py` | FSM이 Pick을 부를 때만 | 아래 주의 참고 |

- 명령문(명세 v1.2): `pick up the {standing|lying} {can|bottle|carton}`. 학습과 같은 문장만 씁니다.
- 기록: `~/autobot_data/vla_runs/<회차 ID>/`(chunk마다 원출력·변환값·거부 사유·전송 여부·입력 영상) + `runs.jsonl` 한 줄. 실패·중단 회차도 남습니다.
- **다른 로봇**: team→ROS 각도 보정(OFFSET)과 시작 자세는 pa24 실측값입니다. 다른 로봇은 ①에서 `--no-offset`과 비교해 확인하고, 기록용으로 `--robot <로봇 이름>`을 붙입니다.

### FSM(PICK)과 연결할 때 주의
- `vla_pick_server.py`가 `/manipulation/pick`을 맡습니다. **팀 `vla_node.py`와 동시에 띄우지 않습니다**(같은 액션 이름). `mission.launch.py`는 `vla_policy` 인자와 환경변수 `VLA_POLICY`가 **둘 다 비어 있어야** vla_node를 띄우지 않습니다.
- FSM은 Pick 서버를 10 s 기다리고 없으면 `NO_VLA`로 멈춥니다 → **서버를 먼저** 띄웁니다.
- 서버는 팔 접근만 합니다. 닫기·잡기 판정·carry 들기는 FSM `grasp()`가 합니다. 빈 바닥에서도 끝까지(약 25 s) 접근하므로 **물체가 있는지 확인한 뒤** 부릅니다.
- 접근만 하는 단독 시험은 `--return-start`(끝나면 시작 자세로 복귀). 접근 자세에 오래 두면 joint2·3 부하가 커집니다.
- 결과: 평가 단위 v1 집기 14/18, 선 병 판정 v2 3/3 → `docs/experiments.md`

## 2. 로봇(파이) 실행

develop 스택(`waffle_bringup`)을 `~/autobot_ws`에 빌드한 상태를 기준으로 합니다. LiDAR 드라이버(`coin_d4_driver`)가 기존 `~/waffle_mpx`에 있어서 `env_dev.bash`가 두 워크스페이스를 차례로 source합니다(`ROS_DOMAIN_ID=24`, `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`).

`robot/` 파일은 파이 홈(`~/`)에 복사해서 씁니다. 파이에는 GitHub 토큰을 두지 않으므로 노트북에서 전달합니다.

```bash
# 노트북
git archive HEAD vla/robot | ssh <파이> "tar -x --strip-components=2 -C ~"
```

### 켜기·끄기

```bash
sudo systemctl stop tb3-bringup    # 부팅 시 자동 실행되는 기존 스택이 있으면 끄기
tmux new -s robot
~/start_robot_dev.sh               # 켜면 팔이 stow 자세로 이동
# Ctrl+C → stow로 주차 후 종료 (주차 중 Ctrl+C 한 번 더 = 즉시 종료)
```

다른 창에서는 먼저 `source ~/env_dev.bash`.

**끌 때는 반드시 주차 후 종료합니다.** 토크가 꺼지면 팔이 떨어집니다. 따로 주차만 하려면:

```bash
python3 ~/park.py --file ~/park_pose_dev.yaml --sec 5
```

### 자세 저장 (`jog_arm.py`)

```bash
python3 ~/jog_arm.py
```

| 키 | 동작 |
|---|---|
| `q`/`a` `w`/`s` `e`/`d` `r`/`f` | joint1~4 +/− |
| `t`/`g` | 그리퍼 열기/닫기 |
| `z`/`x` | 이동 폭 작게/크게 (0.01 / 0.03 / 0.08 rad) |
| `o` | 현재 목표 자세를 이름 붙여 `~/autobot_poses.yaml`에 저장 |
| `p` | 현재 목표 출력 |

- 측정값이 아니라 **내부 목표값에 더한 절대 목표**를 보내므로 joint3 처짐이 쌓이지 않습니다.
- `demo_pick.py`에 필요한 자세 이름: `ready`, `p<N>_pre_grasp`, `p<N>_grasp`, `p<N>_lift` (N = 위치 번호)

### 시범 수집 (`demo_pick.py`)

순서: 열기 → ready → pre_grasp → grasp → 닫기 → lift → 2초 유지 **[녹화 끝]** → 내려놓기 → 열기 → ready

```bash
python3 ~/demo_pick.py --pos 1 --item can --dry                          # 동작만 확인
python3 ~/demo_pick.py --pos 1 --item can --cond normal --record         # 녹화
python3 ~/demo_pick.py --pos 1 --item can --dry --speed 0.5              # 반 속도
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--pos` | (필수) | 위치 번호 |
| `--item` | `can` | `can` / `pet` / `paper` → 명령문 `pick up the can` / `pick up the plastic bottle` / `pick up the paper` |
| `--cond` | `normal` | `normal` / `crushed` |
| `--mode` | `train` | `practice` / `train` / `eval_unit` / `eval_full` (녹화하지 않으면 `practice`로 기록) |
| `--record` / `--dry` | – | 녹화 / 녹화 없이 동작만 (같이 쓸 수 없음) |
| `--speed` | 1.0 | 0.5 = 두 배 느리게 |
| `--jitter` | 0.03 | ready·pre_grasp의 joint1·2를 ±rad 무작위로 흔들어 다양성 추가 |
| `--grip-open` / `--grip-close` | 0.0189 / −0.001 | 그리퍼 목표(m). 완전 닫힘(−0.0063)은 모터에 힘이 계속 걸려 쓰지 않음 |
| `--t-grasp` | 2.5 | pre_grasp → grasp 내려가는 시간(초) |
| `--topics` | 아래 참고 | 녹화 토픽 |

기본 녹화 토픽(`ros2 bag record -s mcap`, 파이에서 녹화):

```text
/camera/wrist/color/image_raw/compressed            /camera/wrist/color/camera_info
/camera/wrist/aligned_depth_to_color/image_raw/compressedDepth
/camera/wrist/aligned_depth_to_color/camera_info
/joint_states  /tf  /tf_static
/autobot/cmd       # 보낸 절대 목표값(JointState)
/autobot/episode   # 에피소드 메타(JSON, latched)
```

출력: `~/demos/<에피소드 ID>/` (bag), `~/demos/meta.jsonl` (모든 회차 한 줄씩)

- 에피소드 ID: `<MMDD>_<item>_<cond>_p<N>_<번호>`
- meta에는 모드·물품·명령문·속도·jitter·보낸 명령·잡은 뒤 측정값·결과(`success`/`fail`/`unknown`/`aborted`)·중단 단계·경고를 남깁니다.
- **실패·중단 회차도 기록합니다**(성공률 분모 포함).

## 3. 안전 장치

모든 로봇 스크립트는 전송 전에 관절 범위를 검사하고, 범위 밖이면 **보내지 않고 사유를 출력**합니다.

| 관절 | 허용 범위 | 비고 |
|---|---|---|
| joint1 | −2.797 ~ 2.797 rad | 기존 URDF ∩ develop URDF, 안쪽 여유 0.03 rad |
| joint2 | −1.761 ~ 1.541 rad | 〃 |
| joint3 | −0.912 ~ 1.352 rad | 〃 |
| joint4 | −1.470 ~ 2.012 rad | develop에서 하한 −1.5로 변경 |
| gripper_left_joint | −0.0063 ~ 0.019 m | −0.0063 = 완전 닫힘 |

`park.py`는 현재 자세와 목표가 2.5 rad 넘게 차이 나면 거부합니다(잘못된 자세 파일 방지).

## 4. SmolVLA 입출력 명세 v1.2 (현재 체크포인트 기준)

- 영상: pa24 손목 D435 컬러 `/camera/wrist/color/image_raw/compressed` 640×480 → `observation.images.camera1`
- state(4) / action(4) = joint1~4 (team 각도 기준, 실행 때 어댑터가 ROS 각도로 변환). 그리퍼는 VLA가 아니라 FSM이 닫음 → **VLA는 팔 접근 전용**
- fps 10, chunk 50 중 앞 20스텝을 0.5배속으로 실행, 시작 자세 `[0, −0.46, −1.05, 2.04]`
- 명령문 6개: `pick up the {standing|lying} {can|bottle|carton}`
- 학습과 실행의 카메라 위치·해상도·fps·시작 자세·명령문을 같게 유지합니다.
- 옛 명세 v0(state 5, 명령문 3개)는 `demo_pick.py` 시범 수집 때 기준입니다.

## 다음 작업

- [x] bag → LeRobot 데이터셋 변환 스크립트 (`teleop2lerobot.py`)
- [x] 로컬 짧은 학습 → Colab 본 학습 (`teleop_v4_0_s20k/020000`)
- [x] 추론 + 어댑터(범위·속도 검사, 거부 사유 기록) (`vla_run_v4.py`, `adapter_v4.py`, `vla_pick_server.py`)
- [ ] 전체 공정 평가(Nav2·VLM·FSM 통합)와 bag 재현 패키지
